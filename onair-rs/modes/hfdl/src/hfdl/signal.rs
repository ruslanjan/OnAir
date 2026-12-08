// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HFDL test signal (C++ `hfdl_gen.cpp`): ground stations and aircraft on HFDL channels, PSK bursts shaped by a root
//! raised cosine (roll-off 0.35, 1800 baud) with the real burst structure, optionally through an HF channel of several
//! paths with Rayleigh fading (a sum of sinusoids with Gaussian Doppler frequencies). Traffic: every ground station
//! sends a squitter in slot 0 of every 32 s frame; aircraft log on, then send performance and frequency data with their
//! position and ACARS downlinks, and get ACARS uplinks; every data rate is used. Synthetic content only.

use super::chan::{cubic_at, rrc};
use super::layers::*;
use crate::util::Noise;
use num_complex::{Complex32 as C, Complex64};
use onair_hfdl::{phy, stations};
use std::f64::consts::PI;

const SPS: usize = 8;
const SPAN: i64 = 6;

/// One propagation path.
#[derive(Clone, Copy, Debug, Default)]
pub struct Path {
    pub delay_sec: f64,
    pub gain_db: f64,
    /// Two-sided Doppler spread.
    pub spread_hz: f64,
    pub shift_hz: f64,
}

/// One burst as a waveform at 8 samples a symbol around 0 Hz; `bb[0]` lies 6 symbols before the first symbol.
pub struct Wave {
    pub bb: Vec<C>,
}

/// The waveform of a burst through `paths` (none: one clean path).
pub fn make_wave(m1: usize, pdu: &[u8], paths: &[Path], seed: u64) -> Wave {
    let s = burst_symbols(m1, pdu);
    let pulse = |t: f64| -> f32 {
        if t.abs() >= SPAN as f64 {
            0.0
        } else {
            rrc(t, RRC_ALPHA) as f32
        }
    };
    let max_delay = paths.iter().map(|p| p.delay_sec).fold(0.0, f64::max);
    let extra = (max_delay * BAUD * SPS as f64).ceil() as usize + 2;
    let n = (s.len() + 2 * SPAN as usize) * SPS;
    let mut x = vec![C::default(); n + extra];
    for (i, xi) in x.iter_mut().enumerate().take(n) {
        let t = i as f64 / SPS as f64 - SPAN as f64;
        let k0 = t.floor() as i64;
        let mut v = C::default();
        for k in (k0 - SPAN)..=(k0 + SPAN + 1) {
            if k >= 0 && (k as usize) < s.len() {
                v += s[k as usize] * pulse(t - k as f64);
            }
        }
        *xi = v;
    }
    if paths.is_empty() {
        return Wave { bb: x };
    }
    let mut bb = vec![C::default(); x.len()];
    let mut rng = Noise::new(seed.wrapping_mul(7919).wrapping_add(13));
    let fsb = BAUD * SPS as f64;
    for p in paths {
        const K: usize = 12;
        let mut fd = [0f64; K];
        let mut ph = [0f64; K];
        for k in 0..K {
            fd[k] = if p.spread_hz > 0.0 {
                rng.gauss() * p.spread_hz / 2.0
            } else {
                0.0
            };
            ph[k] = rng.uniform() * 2.0 * PI;
        }
        let g = 10f64.powf(p.gain_db / 20.0);
        let ds = p.delay_sec * fsb;
        for (i, o) in bb.iter_mut().enumerate() {
            let t = i as f64 / fsb;
            let mut h = if p.spread_hz > 0.0 {
                let mut a = Complex64::default();
                for k in 0..K {
                    a += Complex64::from_polar(1.0, 2.0 * PI * fd[k] * t + ph[k]);
                }
                a / (K as f64).sqrt()
            } else {
                Complex64::new(1.0, 0.0)
            };
            h *= g * Complex64::from_polar(1.0, 2.0 * PI * p.shift_hz * t);
            *o += C::new(h.re as f32, h.im as f32) * cubic_at(&x, i as f64 - ds);
        }
    }
    Wave { bb }
}

/// Adds the wave to `out` (at `fs`, `out[0]` is sample `out_start` of the signal): the first prekey symbol at
/// `start_sec`, the carrier at `car_hz`, amplitude `amp`, the symbol clock off by `ppm`.
pub fn render(
    w: &Wave,
    out: &mut [C],
    out_start: u64,
    fs: f64,
    start_sec: f64,
    car_hz: f64,
    amp: f32,
    phase: f64,
    ppm: f64,
) {
    let rate = SPS as f64 * BAUD * (1.0 + ppm * 1e-6);
    let step = rate / fs;
    let off = (start_sec - SPAN as f64 / (BAUD * (1.0 + ppm * 1e-6))) * fs - out_start as f64;
    let i0 = off.ceil().max(0.0) as usize;
    let i1 = ((off + w.bb.len() as f64 / step).floor().max(0.0) as usize).min(out.len());
    let w0 = 2.0 * PI * car_hz / fs;
    for i in i0..i1 {
        let pos = (i as f64 - off) * step;
        let ph = phase + w0 * (i as u64 + out_start) as f64;
        out[i] += cubic_at(&w.bb, pos) * amp * C::new(ph.cos() as f32, ph.sin() as f32);
    }
}

/// The end of the wave in signal samples.
fn end_sample(w: &Wave, fs: f64, start_sec: f64) -> f64 {
    (start_sec - SPAN as f64 / BAUD) * fs + w.bb.len() as f64 / (SPS as f64 * BAUD) * fs
}

/// Seconds of a burst of rate `m1`, prekey included.
pub fn burst_seconds(m1: usize) -> f64 {
    (PREKEY as f64 + phy::burst_syms(m1 as i32) as f64) / BAUD
}

/// One burst of the traffic.
#[derive(Clone, Debug)]
pub struct TxBurst {
    pub t: f64,
    pub chan: usize,
    pub m1: usize,
    pub pdu: Vec<u8>,
    pub level_db: f64,
    pub car_off_hz: f64,
}

#[derive(Clone)]
struct Air {
    icao: u32,
    reg: String,
    flight: String,
    chan: usize,
    step: u8,
    ac_id: u8,
    lat: f64,
    lon: f64,
    dlat: f64,
    dlon: f64,
    level: f64,
    cfo: f64,
}

/// The traffic of a few ground stations and aircraft.
pub struct Traffic {
    /// Dial frequencies and the ground station on each.
    pub chans: Vec<(f64, u8)>,
    air: Vec<Air>,
    frame: u32,
    pending: Vec<TxBurst>,
    rate_factor: f64,
}

fn full_mask(gs: u8) -> u32 {
    stations::station(gs as i32)
        .map(|s| (1u32 << s.khz.len()) - 1)
        .unwrap_or(1)
}

impl Traffic {
    pub fn new(chans: &[(f64, u8)], aircraft: usize, seed: u64, cfo_spread: f64) -> Traffic {
        const REGS: [&str; 12] = [
            "N123UA", "G-VIIA", "C-FIUA", "EI-DUO", "D-AIMA", "A6-EUA", "JA736J", "VH-OQA",
            "B-LRA", "TF-FIA", "PH-BHA", "9V-SKA",
        ];
        const FLS: [&str; 12] = [
            "UA0901", "BA0117", "AC0848", "EI0105", "LH0400", "EK0201", "JL0006", "QF0011",
            "CX0888", "FI0615", "KL0641", "SQ0026",
        ];
        let mut r = Noise::new(seed);
        let air = (0..aircraft.max(1))
            .map(|i| Air {
                icao: 0xA00000 + (r.next_u64() % 0x5FFFF) as u32 + i as u32 * 0x1000,
                reg: REGS[i % 12].into(),
                flight: FLS[i % 12].into(),
                chan: i % chans.len().max(1),
                step: 0,
                ac_id: 10 + i as u8,
                lat: 35.0 + 25.0 * r.uniform(),
                lon: -60.0 + 50.0 * r.uniform(),
                dlat: (r.uniform() - 0.5) * 0.02,
                dlon: 0.03 + r.uniform() * 0.02,
                level: -10.0 * r.uniform(),
                cfo: (r.uniform() * 2.0 - 1.0) * cfo_spread,
            })
            .collect();
        Traffic {
            chans: chans.to_vec(),
            air,
            frame: 0,
            pending: Vec::new(),
            rate_factor: 1.0,
        }
    }

    fn fit(m1: usize, len: usize) -> usize {
        if len <= phy::payload_octets(m1 as i32) as usize {
            return m1;
        }
        let two = if m1 >= 4 { 4 } else { 0 };
        for r in (m1 & 3)..4 {
            if len <= phy::payload_octets((r + two) as i32) as usize {
                return r + two;
            }
        }
        7
    }

    fn make_frame(&mut self) {
        let t0 = self.frame as f64 * FRAME_SEC;
        let utc = (t0 as i32) % 86400 + 36000;
        let nc = self.chans.len();
        for c in 0..nc {
            let gs = self.chans[c].1;
            let other = |k: usize| {
                let id = self.chans[(c + k) % nc].1;
                GsMask {
                    id,
                    utc: true,
                    mask: full_mask(id),
                }
            };
            let sq = Squitter {
                gs_id: gs,
                utc: true,
                frame_index: ((utc / 32) & 0xFFF) as u16,
                mask: full_mask(gs),
                systable: 50,
                other: [other(1), if nc > 2 { other(2) } else { GsMask::default() }],
            };
            self.pending.push(TxBurst {
                t: t0 + 0.05 + 0.01 * c as f64,
                chan: c,
                m1: 1,
                pdu: spdu(&sq),
                level_db: 0.0,
                car_off_hz: 0.0,
            });
            let mut slot = 1usize;
            let want = ((3.0 * self.rate_factor).round() as usize).max(1);
            let mut done = 0;
            let na = self.air.len();
            for k in 0..na * want {
                if slot >= 13 || done >= want {
                    break;
                }
                let idx = (k + self.frame as usize) % na;
                if self.air[idx].chan != c {
                    continue;
                }
                let next = other(1);
                let a = &mut self.air[idx];
                a.lat += a.dlat * 32.0;
                a.lon += a.dlon * 32.0;
                let ut = utc + slot as i32 * 2;
                let (pdu, m1, down) = match a.step {
                    0 => (mpdu_down(gs, 0, &[logon_request(a.icao)]), 0, true),
                    1 => (mpdu_up(gs, 0, &[logon_confirm(a.icao, a.ac_id)]), 1, false),
                    2 => (
                        mpdu_down(
                            gs,
                            a.ac_id,
                            &[unnumbered(&perf_data(&a.flight, a.lat, a.lon, ut, gs, 0))],
                        ),
                        2,
                        true,
                    ),
                    3 => (
                        mpdu_down(
                            gs,
                            a.ac_id,
                            &[unnumbered(&acars_hfnpdu(
                                &a.reg,
                                "H1",
                                b'2',
                                &format!("M01A{}#DFB REQ WX {} FL350 M.84", a.flight, a.flight),
                            ))],
                        ),
                        7,
                        true,
                    ),
                    4 => (
                        mpdu_down(
                            gs,
                            a.ac_id,
                            &[unnumbered(&freq_data(
                                &a.flight,
                                a.lat,
                                a.lon,
                                ut,
                                &[
                                    GsMask {
                                        id: gs,
                                        utc: true,
                                        mask: full_mask(gs),
                                    },
                                    GsMask {
                                        id: next.id,
                                        utc: true,
                                        mask: 3,
                                    },
                                ],
                            ))],
                        ),
                        5,
                        true,
                    ),
                    5 => (
                        mpdu_up(
                            gs,
                            a.ac_id,
                            &[unnumbered(&acars_hfnpdu(
                                &a.reg,
                                "QA",
                                b'A',
                                "WX OK. CONTINUE AS FILED",
                            ))],
                        ),
                        6,
                        false,
                    ),
                    6 => (
                        mpdu_down(
                            gs,
                            a.ac_id,
                            &[unnumbered(&acars_hfnpdu(
                                &a.reg,
                                "5Z",
                                b'3',
                                &format!(
                                    "M02A{}/B6 POSN{:05}W{:06},,120000,350",
                                    a.flight,
                                    ddmm(a.lat),
                                    ddmm(-a.lon)
                                ),
                            ))],
                        ),
                        3,
                        true,
                    ),
                    _ => (
                        mpdu_up(
                            gs,
                            a.ac_id,
                            &[unnumbered(&acars_hfnpdu(&a.reg, "C1", b'B', "MSG RCVD"))],
                        ),
                        4,
                        false,
                    ),
                };
                a.step = if a.step >= 7 { 2 } else { a.step + 1 };
                let m1 = Self::fit(m1, pdu.len());
                let need = if m1 >= 4 { 2 } else { 1 };
                if slot + need > 13 {
                    break;
                }
                self.pending.push(TxBurst {
                    t: t0 + slot as f64 * SLOT_SEC + 0.05,
                    chan: c,
                    m1,
                    pdu,
                    level_db: if down { a.level } else { 0.0 },
                    car_off_hz: if down { a.cfo } else { 0.0 },
                });
                slot += need;
                done += 1;
            }
        }
        self.pending.sort_by(|a, b| b.t.total_cmp(&a.t));
        self.frame += 1;
    }

    /// The next burst, in time order.
    pub fn next_burst(&mut self) -> TxBurst {
        if self.pending.is_empty() {
            self.make_frame();
        }
        self.pending.pop().unwrap_or(TxBurst {
            t: 1e9,
            chan: 0,
            m1: 0,
            pdu: Vec::new(),
            level_db: -200.0,
            car_off_hz: 0.0,
        })
    }
}

/// Degrees as DDDMMm (degrees, minutes and tenths), the form of ACARS POS reports.
fn ddmm(v: f64) -> i32 {
    let v = v.abs();
    let d = v.floor();
    let m = ((v - d) * 600.0).round().min(599.0);
    d as i32 * 1000 + m as i32
}

/// Bursts as a capture at `fs` centred on `center_hz`, `secs` long: carriers at dial + 1440 Hz plus `cfo`, the
/// symbol clock off by `ppm`, through `paths`, amplitude 0.1 at 0 dB.
pub fn render_bursts(
    bursts: &[TxBurst],
    chans: &[(f64, u8)],
    fs: f64,
    center_hz: f64,
    secs: f64,
    cfo: f64,
    ppm: f64,
    paths: &[Path],
) -> Vec<C> {
    let mut out = vec![C::default(); (secs * fs) as usize];
    for (n, b) in bursts.iter().enumerate() {
        if b.t >= secs {
            continue;
        }
        let w = make_wave(b.m1, &b.pdu, paths, n as u64 + 1);
        let car = chans[b.chan].0 + CARRIER_HZ - center_hz + b.car_off_hz + cfo;
        let amp = 0.1 * 10f64.powf(b.level_db / 20.0) as f32;
        render(
            &w,
            &mut out,
            0,
            fs,
            b.t,
            car,
            amp,
            (n as f64 * 1.234) % (2.0 * PI),
            ppm,
        );
    }
    out
}

/// `secs` of the traffic.
pub fn traffic_scene(
    chans: &[(f64, u8)],
    aircraft: usize,
    seed: u64,
    fs: f64,
    center_hz: f64,
    secs: f64,
) -> (Vec<C>, Vec<TxBurst>) {
    let mut t = Traffic::new(chans, aircraft, seed, 30.0);
    let mut v = Vec::new();
    loop {
        let b = t.next_burst();
        if b.t >= secs {
            break;
        }
        v.push(b);
    }
    (
        render_bursts(&v, chans, fs, center_hz, secs, 0.0, 0.0, &[]),
        v,
    )
}

struct Live {
    w: Wave,
    start: f64,
    car: f64,
    amp: f32,
    phase: f64,
}

/// The real-time test signal: the traffic of three ground stations around 8.9 MHz (8927 kHz San Francisco, 8942 kHz
/// Shannon, 8977 kHz Shannon / Reykjavik in the table) and six aircraft, with a little noise.
pub struct HfdlGen {
    fs: f64,
    center: f64,
    traffic: Traffic,
    next: TxBurst,
    live: Vec<Live>,
    pos: u64,
    n: u64,
    noise: Noise,
}

/// The channels of the test signal.
pub const DEMO_CHANNELS: [(f64, u8); 3] = [(8.927e6, 1), (8.942e6, 7), (8.977e6, 3)];

impl HfdlGen {
    pub fn new(fs: f64, center: f64) -> HfdlGen {
        let mut traffic = Traffic::new(&DEMO_CHANNELS, 6, 1, 30.0);
        let next = traffic.next_burst();
        HfdlGen {
            fs,
            center,
            traffic,
            next,
            live: Vec::new(),
            pos: 0,
            n: 0,
            noise: Noise::new(77),
        }
    }
}

impl onair_core::Generator for HfdlGen {
    fn mode(&self) -> onair_core::ModeId {
        crate::HFDL
    }
    fn generate(&mut self, out: &mut [C]) {
        out.iter_mut().for_each(|v| *v = C::default());
        let t_end = (self.pos + out.len() as u64) as f64 / self.fs + 0.05;
        while self.next.t < t_end {
            let b = std::mem::replace(&mut self.next, self.traffic.next_burst());
            self.n += 1;
            let w = make_wave(b.m1, &b.pdu, &[], self.n);
            self.live.push(Live {
                w,
                start: b.t,
                car: self.traffic.chans[b.chan].0 + CARRIER_HZ - self.center + b.car_off_hz,
                amp: 0.1 * 10f64.powf(b.level_db / 20.0) as f32,
                phase: self.n as f64 * 1.234 % (2.0 * PI),
            });
        }
        for l in &self.live {
            render(
                &l.w, out, self.pos, self.fs, l.start, l.car, l.amp, l.phase, 0.0,
            );
        }
        self.pos += out.len() as u64;
        let (fs, pos) = (self.fs, self.pos as f64);
        self.live.retain(|l| end_sample(&l.w, fs, l.start) >= pos);
        // Es/N0 about 25 dB in the 1800 Hz symbol band
        let var = 0.01 / 10f64.powf(2.5) * (fs / BAUD);
        self.noise.add(out, var);
    }
}
