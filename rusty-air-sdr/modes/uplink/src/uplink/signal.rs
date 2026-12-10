// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode S uplink test signal (C++ `uplink_gen.cpp`). Nothing is transmitted: the samples only exist in memory.
//!
//! [`UplinkGenerator`] renders the interrogations it is given: Mode A/C (P1, P2 at its own level, P3 8 or 21 us,
//! optional P4 for the intermode all-calls) and Mode S (P1, P2, P6 with the sync and data phase reversals, optional
//! P5 over the sync reversal). Pulses have 50 ns edges; each transmission has its own carrier phase and offset; the
//! sum goes through a [1/4 1/2 1/4] filter, then white noise.
//!
//! The scene ([`uplink_scene`]): a Mode S radar II 3 (4.8 s rotation: UF11 all-calls, intermode all-calls, Mode A/C,
//! roll-calls UF4/5/20/21 with Comm-B requests BDS 2,0 / 4,0 / 5,0 / 6,0, two roll-calls through a sidelobe), a Mode S
//! radar SI 17 (10 s, DI 3 roll-calls, 15 kHz off), a Mode A/C SSR (6 s, sidelobe interrogations with P2 6 dB above
//! P1 between its main-beam bursts), and an ACAS aircraft 4CA2B1 (40 kHz off) sending UF0 to 3C6586 every second and
//! a UF16 RA coordination every 5 s.

use super::msg::{self, Frame};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// One interrogation to render.
#[derive(Debug, Clone, PartialEq)]
pub struct UplinkTx {
    /// P1 leading edge, s.
    pub sec: f64,
    /// 0 Mode A/C, 1 Mode S.
    pub kind: i32,
    pub ac_mode: char,
    /// 0 none, 1 0.8 us (A/C-only all-call), 2 1.6 us (A/C/S all-call).
    pub p4: i32,
    /// dBFS of P1 (P3, P4, P6 the same).
    pub level_db: f32,
    /// P2 against P1 (Mode S: 0); -99 none.
    pub p2_db: f32,
    /// Mode S: P5 over the sync reversal.
    pub p5: bool,
    pub p5_db: f32,
    pub frame: Frame,
    /// On top of the generator's offset.
    pub cfo_hz: f64,
    pub phase: f32,
}

impl Default for UplinkTx {
    fn default() -> Self {
        UplinkTx {
            sec: 0.0,
            kind: 0,
            ac_mode: 'A',
            p4: 0,
            level_db: -12.0,
            p2_db: -99.0,
            p5: false,
            p5_db: 3.0,
            frame: Frame::default(),
            cfo_hz: 0.0,
            phase: 0.0,
        }
    }
}

/// The deterministic noise source of the tests and the generator (xorshift64*, Box-Muller).
#[derive(Debug, Clone)]
pub struct Rng {
    s: u64,
    spare: Option<f64>,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng {
            s: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            spare: None,
        }
    }
    pub fn next_u64(&mut self) -> u64 {
        self.s ^= self.s >> 12;
        self.s ^= self.s << 25;
        self.s ^= self.s >> 27;
        self.s.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// (0, 1]
    pub fn uni(&mut self) -> f64 {
        ((self.next_u64() >> 11) + 1) as f64 * (1.0 / 9_007_199_254_740_992.0)
    }
    pub fn gauss(&mut self) -> f64 {
        if let Some(s) = self.spare.take() {
            return s;
        }
        let (u, v) = (self.uni(), self.uni());
        let r = (-2.0 * u.ln()).sqrt();
        self.spare = Some(r * (2.0 * PI * v).sin());
        r * (2.0 * PI * v).cos()
    }
}

/// A pulse with half amplitude at s and s + w (us), 50 ns raised-cosine edges.
fn pe(t: f64, s: f64, w: f64) -> f32 {
    let e = 0.025;
    if t <= s - e || t >= s + w + e {
        0.0
    } else if t < s + e {
        (0.5 - 0.5 * (PI * (t - s + e) / (2.0 * e)).cos()) as f32
    } else if t > s + w - e {
        (0.5 - 0.5 * (PI * (s + w + e - t) / (2.0 * e)).cos()) as f32
    } else {
        1.0
    }
}

#[derive(Debug, Clone)]
struct Ev {
    tx: UplinkTx,
    t0: f64,
    t1: f64,
    a: f32,
    a2: f32,
    a5: f32,
    flips: Vec<f64>,
}

/// Renders interrogations at `rate` with complex white noise of `noise_rms`.
#[derive(Debug, Clone)]
pub struct UplinkGenerator {
    rate: f64,
    noise: f64,
    cfo: f64,
    pos: u64,
    ev: Vec<Ev>,
    h1: Complex32,
    h2: Complex32,
    rng: Rng,
}

impl UplinkGenerator {
    pub fn new(rate: f64, noise_rms: f64, cfo_hz: f64, seed: u64) -> Self {
        UplinkGenerator {
            rate: if rate.is_finite() && rate > 0.0 {
                rate
            } else {
                1e7
            },
            noise: noise_rms,
            cfo: cfo_hz,
            pos: 0,
            ev: Vec::new(),
            h1: Complex32::default(),
            h2: Complex32::default(),
            rng: Rng::new(seed),
        }
    }

    pub fn rate(&self) -> f64 {
        self.rate
    }

    pub fn time_sec(&self) -> f64 {
        self.pos as f64 / self.rate
    }

    /// Add one interrogation (in any order).
    pub fn add(&mut self, t: UplinkTx) {
        let a = 10f32.powf(t.level_db / 20.0);
        let a2 = if t.p2_db > -90.0 {
            10f32.powf(t.p2_db / 20.0)
        } else {
            0.0
        };
        let a5 = 10f32.powf(t.p5_db / 20.0);
        let mut flips = Vec::new();
        let t1 = if t.kind == 0 {
            t.sec + ((if t.ac_mode == 'C' { 21.0 } else { 8.0 }) + 2.0 + 1.6 + 0.2) * 1e-6
        } else {
            flips.push(3.5 + 1.25);
            for k in 1..=t.frame.nbits {
                if t.frame.b[(k - 1) / 8] & (0x80 >> ((k - 1) % 8)) != 0 {
                    flips.push(3.5 + 1.25 + 0.25 * (k + 1) as f64);
                }
            }
            t.sec + (3.5 + if t.frame.nbits == 56 { 16.25 } else { 30.25 } + 0.2) * 1e-6
        };
        self.ev.push(Ev {
            t0: t.sec - 1e-6,
            t1,
            a,
            a2,
            a5,
            flips,
            tx: t,
        });
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let n = out.len();
        let ta = self.pos as f64 / self.rate;
        let tb = (self.pos + n as u64) as f64 / self.rate;
        let act: Vec<usize> = (0..self.ev.len())
            .filter(|&i| self.ev[i].t1 > ta && self.ev[i].t0 < tb)
            .collect();
        for (i, o) in out.iter_mut().enumerate() {
            let t = (self.pos + i as u64) as f64 / self.rate;
            let mut s = Complex32::default();
            for &ei in &act {
                let e = &self.ev[ei];
                if t < e.t0 || t > e.t1 {
                    continue;
                }
                let x = &e.tx;
                let tau = (t - x.sec) * 1e6;
                let ph = x.phase as f64 + 2.0 * PI * (self.cfo + x.cfo_hz) * t;
                if x.kind == 0 {
                    let d3 = if x.ac_mode == 'C' { 21.0 } else { 8.0 };
                    let mut v = pe(tau, 0.0, 0.8) + pe(tau, d3, 0.8);
                    if x.p4 != 0 {
                        v += pe(tau, d3 + 2.0, if x.p4 == 2 { 1.6 } else { 0.8 });
                    }
                    if e.a2 > 0.0 {
                        v += pe(tau, 2.0, 0.8) * e.a2;
                    }
                    s += Complex32::from_polar(e.a * v, ph as f32);
                } else {
                    let v = pe(tau, 0.0, 0.8) + pe(tau, 2.0, 0.8);
                    let w6 = if x.frame.nbits == 56 { 16.25 } else { 30.25 };
                    let v6 = pe(tau, 3.5, w6);
                    // a reversal on a sample instant: always the same side, whatever the rounding
                    let f = e.flips.iter().take_while(|&&ft| tau >= ft - 1e-6).count();
                    let ph6 = ph + PI * (f & 1) as f64;
                    s += Complex32::from_polar(e.a * v, ph as f32)
                        + Complex32::from_polar(e.a * v6, ph6 as f32);
                    if x.p5 {
                        s += Complex32::from_polar(
                            e.a * e.a5 * pe(tau, 3.5 + 1.25 - 0.4, 0.8),
                            (ph + 1.7) as f32,
                        );
                    }
                }
            }
            let y = self.h2 * 0.25 + self.h1 * 0.5 + s * 0.25;
            self.h2 = self.h1;
            self.h1 = s;
            *o = if self.noise < 1e-8 {
                y
            } else {
                let k = self.noise * std::f64::consts::FRAC_1_SQRT_2;
                y + Complex32::new((self.rng.gauss() * k) as f32, (self.rng.gauss() * k) as f32)
            };
        }
        self.pos += n as u64;
        self.ev.retain(|e| e.t1 >= tb);
    }
}

fn periodic(t0: f64, t1: f64, period: f64, offset: f64, out: &mut Vec<f64>) {
    let mut k = ((t0 - offset) / period).ceil();
    while k * period + offset < t1 {
        out.push(k * period + offset);
        k += 1.0;
    }
}

/// The aircraft near radar 1.
pub const NEAR: [u32; 3] = [0x4CA2B1, 0x3C6586, 0x471F02];
/// The aircraft radar 1 interrogates through a sidelobe.
pub const FAR: [u32; 2] = [0x40621D, 0x506C3F];

/// The interrogations of the test scene that start in [t0, t1) seconds.
#[allow(clippy::approx_constant)]
pub fn uplink_scene(t0: f64, t1: f64, out: &mut Vec<UplinkTx>, main_db: f32) {
    let mut ph: u32 = 7;
    let mut phase = |t: f64| -> f32 {
        ph = ph.wrapping_add(13);
        ((t * 1e5 + ph as f64) % 6.283) as f32 // the C++ constant, kept for the same scene
    };
    let ma = [0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE];
    // radar 1: II 3, 4.8 s, 40 ms dwell at 150 Hz
    let mut scan = (t0 / 4.8).floor() - 1.0;
    while scan * 4.8 < t1 + 1.0 {
        let c = scan * 4.8 + 0.5;
        for k in -3i32..=3 {
            let t = c + k as f64 / 150.0;
            if t < t0 || t >= t1 {
                continue;
            }
            let mut x = UplinkTx {
                sec: t,
                level_db: main_db - 1.5 * k.abs() as f32,
                phase: phase(t),
                ..UplinkTx::default()
            };
            let slot = (k + 3) % 3;
            if slot == 0 {
                x.kind = 1;
                x.p2_db = 0.0;
                x.frame = msg::uf11(0, 3, 0);
            } else if slot == 1 {
                x.kind = 0;
                x.ac_mode = if k & 2 != 0 { 'C' } else { 'A' };
                x.p4 = 2;
                x.p2_db = -12.0;
            } else {
                x.kind = 1;
                x.p2_db = 0.0;
                let a = NEAR[((scan as i64 + k as i64 + 3).rem_euclid(3)) as usize];
                let sel = ((scan as i64 * 7 + k as i64 + 3).rem_euclid(4)) as i32;
                let bds1 = [2, 4, 5, 6][sel as usize];
                x.frame = match sel {
                    0 => msg::uf45(4, a, 0, 16 + bds1, 7, msg::sd_iis(3, 0)),
                    1 => msg::uf45(5, a, 0, 16 + bds1, 7, msg::sd_iis(3, 0)),
                    2 => msg::uf2021(20, a, 0, 16 + bds1, 7, msg::sd_iis(3, 0), &ma),
                    _ => msg::uf2021(21, a, 0, 16 + bds1, 7, msg::sd_iis(3, 0), &ma),
                };
            }
            out.push(x);
        }
        // roll-calls to aircraft elsewhere, through a sidelobe
        for (j, &addr) in FAR.iter().enumerate() {
            let t = c + 4.8 * (if j == 1 { 250.0 } else { 120.0 }) / 360.0;
            if t < t0 || t >= t1 {
                continue;
            }
            out.push(UplinkTx {
                sec: t,
                kind: 1,
                p2_db: 0.0,
                level_db: main_db - 18.0,
                phase: phase(t),
                frame: msg::uf45(4, addr, 0, 0, 0, msg::sd_iis(3, 0)),
                ..UplinkTx::default()
            });
        }
        scan += 1.0;
    }
    // radar 2: SI 17, 10 s, 60 ms dwell at 100 Hz, DI 3 roll-calls, its own 15 kHz offset
    let mut scan = (t0 / 10.0).floor() - 1.0;
    while scan * 10.0 < t1 + 1.0 {
        let c = scan * 10.0 + 2.3;
        for k in -3i32..=3 {
            let t = c + k as f64 / 100.0;
            if t < t0 || t >= t1 {
                continue;
            }
            let frame = if k % 2 == 0 {
                msg::uf11(1, 1, 2)
            } else if k == -1 {
                msg::uf45(5, NEAR[0], 0, 16 + 6, 3, msg::sd_sis(17, 0, 0))
            } else {
                msg::uf2021(20, NEAR[1], 0, 16 + 5, 3, msg::sd_sis(17, 0, 0), &[0; 7])
            };
            out.push(UplinkTx {
                sec: t,
                kind: 1,
                p2_db: 0.0,
                level_db: main_db - 4.0 - 1.5 * k.abs() as f32,
                cfo_hz: 15e3,
                phase: phase(t),
                frame,
                ..UplinkTx::default()
            });
        }
        scan += 1.0;
    }
    // Mode A/C SSR: 6 s, 50 ms dwell at 300 Hz, sidelobe interrogations around it
    let mut scan = (t0 / 6.0).floor() - 1.0;
    while scan * 6.0 < t1 + 1.0 {
        let c = scan * 6.0 + 1.1;
        for k in -7i32..=7 {
            let t = c + k as f64 / 300.0;
            if t < t0 || t >= t1 {
                continue;
            }
            out.push(UplinkTx {
                sec: t,
                kind: 0,
                ac_mode: if k & 1 != 0 { 'C' } else { 'A' },
                p2_db: -12.0,
                level_db: main_db - 2.0,
                phase: phase(t),
                ..UplinkTx::default()
            });
        }
        for k in -20i32..=20 {
            if k.abs() < 3 {
                continue;
            }
            let t = c + k as f64 * 0.02 + 0.001;
            if t < t0 || t >= t1 {
                continue;
            }
            out.push(UplinkTx {
                sec: t,
                kind: 0,
                ac_mode: 'A',
                p2_db: 6.0,
                level_db: main_db - 16.0,
                phase: phase(t),
                ..UplinkTx::default()
            });
        }
        scan += 1.0;
    }
    // ACAS aircraft 4CA2B1
    let mut ts = Vec::new();
    periodic(t0, t1, 1.0, 0.37, &mut ts);
    for &t in &ts {
        out.push(UplinkTx {
            sec: t,
            kind: 1,
            p2_db: 0.0,
            level_db: main_db - 8.0,
            cfo_hz: -40e3,
            phase: phase(t),
            frame: msg::uf0(NEAR[1], 0, 1, 0),
            ..UplinkTx::default()
        });
    }
    ts.clear();
    periodic(t0, t1, 5.0, 2.71, &mut ts);
    for &t in &ts {
        let vrc = if (t / 5.0) as i64 & 1 != 0 { 1 } else { 2 };
        let mu = msg::ra_mu(NEAR[0], 0, 0, vrc, 0, 0, 0, 0);
        out.push(UplinkTx {
            sec: t,
            kind: 1,
            p2_db: 0.0,
            level_db: main_db - 8.0,
            cfo_hz: -40e3,
            phase: phase(t),
            frame: msg::uf16(NEAR[1], 0, 0, &mu),
            ..UplinkTx::default()
        });
    }
}

/// The main-beam level of the scene, dBFS.
pub const MAIN_DB: f64 = -12.0;

/// The test scene as a [`Generator`]: `snr_db` is the main-beam level over the noise, `cfo_hz` the radio's error.
pub struct UplinkGen {
    g: UplinkGenerator,
    done: f64,
}

impl UplinkGen {
    pub fn new(rate: f64, snr_db: f64, cfo_hz: f64, seed: u64) -> Self {
        UplinkGen {
            g: UplinkGenerator::new(rate, 10f64.powf((MAIN_DB - snr_db) / 20.0), cfo_hz, seed),
            done: 0.0,
        }
    }
}

impl Generator for UplinkGen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let until = self.g.time_sec() + out.len() as f64 / self.g.rate() + 0.001;
        if until > self.done {
            let mut v = Vec::new();
            uplink_scene(self.done, until + 0.05, &mut v, MAIN_DB as f32);
            for x in v {
                self.g.add(x);
            }
            self.done = until + 0.05;
        }
        self.g.generate(out);
    }
}
