// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Each frame follows the layout documented in the rtl_433 file (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>),
// or the other source, named beside its decoder. Port of core/src/ism/ism_gen.cpp.

//! The RF scene: devices, bursts and noise.

use super::*;

/// One device of a scene.
#[derive(Clone, Debug)]
pub struct GenDevice {
    pub proto: Tx,
    /// From the centre of the samples, Hz.
    pub offset_hz: f64,
    /// Relative to the 0 dB device.
    pub level_db: f64,
    /// FSK deviation (0: the protocol's usual).
    pub dev_hz: f64,
    /// First sent at `phase` seconds, then every `period` seconds.
    pub period: f64,
    pub phase: f64,
}

impl GenDevice {
    pub fn new(proto: Tx, offset_hz: f64, phase: f64, period: f64) -> GenDevice {
        GenDevice {
            proto,
            offset_hz,
            level_db: 0.0,
            dev_hz: 0.0,
            period,
            phase,
        }
    }
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    /// Carrier to noise of a 0 dB device in 100 kHz; >= 99: no noise.
    pub snr_db: f64,
    /// Added to every device's frequency, Hz.
    pub cfo_hz: f64,
    /// The transmitters' clock error: every duration is longer by this factor (1.0: exact).
    pub clock: f64,
    /// Carrier amplitude of a 0 dB device.
    pub amp: f64,
    pub seed: u64,
    pub devs: Vec<GenDevice>,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: 2e6,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock: 1.0,
            amp: 0.1,
            seed: 1,
            devs: Vec::new(),
        }
    }
}

pub(super) struct Seg {
    pub(super) len: u64,
    /// 0 off, 1 mark, 2 space.
    pub(super) level: u8,
}

pub(super) struct Burst {
    pub(super) dev: usize,
    pub(super) segs: Vec<Seg>,
    pub(super) si: usize,
    pub(super) pos: u64,
    pub(super) ph: f64,
    pub(super) amp: f64,
    pub(super) amp_s: f64,
    pub(super) f_s: f64,
    pub(super) fsk: bool,
}

/// The RF scene: each device sends its bursts on its own schedule; OOK keys the carrier, FSK moves it by the deviation.
pub struct SceneGen {
    pub(super) c: GenConfig,
    pub(super) rng: Rng,
    pub(super) sigma: f64,
    pub(super) n: u64,
    pub(super) active: Vec<Burst>,
    pub(super) count: Vec<i32>,
    pub(super) next: Vec<f64>,
}

impl SceneGen {
    pub fn new(c: GenConfig) -> SceneGen {
        let sigma = if c.snr_db >= 99.0 {
            0.0
        } else {
            (c.amp * c.amp * c.rate / (2.0 * 1e5 * 10f64.powf(c.snr_db / 10.0))).sqrt()
        };
        let next = c.devs.iter().map(|d| d.phase).collect();
        let count = vec![0; c.devs.len()];
        SceneGen {
            rng: Rng::new(c.seed),
            c,
            sigma,
            n: 0,
            active: Vec::new(),
            count,
            next,
        }
    }

    /// Bursts started so far by device `i`.
    pub fn sent(&self, i: usize) -> i32 {
        self.count.get(i).copied().unwrap_or(0)
    }

    pub fn time_sec(&self) -> f64 {
        self.n as f64 / self.c.rate
    }

    pub(super) fn start(&mut self, di: usize) {
        let d = &self.c.devs[di];
        let t = encode(d.proto, self.count[di]);
        self.count[di] += 1;
        let sp = self.c.rate / 1e6 * self.c.clock;
        let mut segs = Vec::new();
        if t.fsk {
            segs.push(Seg {
                len: (100.0 * sp) as u64,
                level: 2,
            });
        }
        for (i, q) in t.p.iter().enumerate() {
            segs.push(Seg {
                len: (q.pulse_us as f64 * sp).round() as u64,
                level: 1,
            });
            if t.fsk || i + 1 < t.p.len() {
                segs.push(Seg {
                    len: (q.gap_us as f64 * sp).round() as u64,
                    level: if t.fsk { 2 } else { 0 },
                });
            }
        }
        let ph = self.rng.uniform() * 2.0 * PI;
        self.active.push(Burst {
            dev: di,
            segs,
            si: 0,
            pos: 0,
            ph,
            amp: self.c.amp * 10f64.powf(d.level_db / 20.0),
            amp_s: 0.0,
            f_s: 0.0,
            fsk: t.fsk,
        });
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let rate = self.c.rate;
        let k_edge = 1.0 - (-1.0 / (1.5e-6 * rate)).exp();
        let k_f = 1.0 - (-1.0 / (3e-6 * rate)).exp();
        for o in out.iter_mut() {
            let ts = self.n as f64 / rate;
            for di in 0..self.c.devs.len() {
                if ts >= self.next[di] {
                    self.start(di);
                    self.next[di] += self.c.devs[di].period.max(1e-3);
                }
            }
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for b in self.active.iter_mut() {
                let d = &self.c.devs[b.dev];
                let mut lvl = 0;
                while b.si < b.segs.len() && b.pos >= b.segs[b.si].len {
                    b.pos = 0;
                    b.si += 1;
                }
                if b.si < b.segs.len() {
                    lvl = b.segs[b.si].level;
                    b.pos += 1;
                }
                let dev = if d.dev_hz > 0.0 {
                    d.dev_hz
                } else {
                    default_dev(d.proto)
                };
                let target_a = if lvl == 0 { 0.0 } else { b.amp };
                let target_f = if b.fsk {
                    if lvl == 1 { dev } else { -dev }
                } else {
                    0.0
                };
                b.amp_s += k_edge * (target_a - b.amp_s);
                b.f_s += k_f * (target_f - b.f_s);
                let f = d.offset_hz + self.c.cfo_hz + b.f_s;
                b.ph += 2.0 * PI * f / rate;
                if b.ph > PI {
                    b.ph -= 2.0 * PI;
                } else if b.ph < -PI {
                    b.ph += 2.0 * PI;
                }
                re += b.amp_s * b.ph.cos();
                im += b.amp_s * b.ph.sin();
            }
            self.active
                .retain(|b| !(b.si >= b.segs.len() && b.amp_s < 1e-6));
            let nz = self.rng.noise(self.sigma);
            *o = Complex32::new(re as f32 + nz.re, im as f32 + nz.im);
            self.n += 1;
        }
    }
}

/// The C++ test scenes. 0: 433.92 MHz weather stations, TPMS, remotes and energy meters; 1: 868.3 MHz FSK stations and
/// wM-Bus; 2: Z-Wave R1 / R2 / R3; 3: KNX RF, HomeMatic, EnOcean, DASH7; 4: the 3.9 devices; 5: Davis. Offsets from the dial.
pub fn scene(n: i32) -> Vec<GenDevice> {
    let g = GenDevice::new;
    match n {
        1 => vec![
            g(Tx::Bresser6in1, 0.0, 0.3, 5.0),
            g(Tx::Bresser5in1, 20e3, 1.2, 5.0),
            g(Tx::Tx29, -15e3, 2.1, 5.0),
            g(Tx::Wh24, 30e3, 3.0, 5.0),
            g(Tx::MbusT, 650e3, 3.9, 5.0),
        ],
        2 => vec![
            g(Tx::ZwaveR1, -20e3, 0.3, 5.0),
            g(Tx::ZwaveR2, 20e3, 1.5, 5.0),
            g(Tx::ZwaveR3, 0.0, 2.7, 5.0),
        ],
        3 => vec![
            g(Tx::KnxRf, -25e3, 0.4, 5.0),
            g(Tx::HomeMatic, 30e3, 2.2, 5.0),
            g(Tx::EnOcean, 70e3, 3.6, 5.0),
            g(Tx::Dash7, -80e3, 1.3, 5.0),
        ],
        4 => vec![
            g(Tx::X10Rf, -60e3, 0.2, 6.0),
            g(Tx::Insteon, 40e3, 1.0, 6.0),
            g(Tx::Infactory, -20e3, 1.6, 6.0),
            g(Tx::Wh31e, 70e3, 2.6, 6.0),
            g(Tx::Nissan, -40e3, 3.0, 6.0),
            g(Tx::GmTpms, 10e3, 3.4, 6.0),
            g(Tx::EfergyOptical, -80e3, 3.8, 6.0),
            g(Tx::Emt7110, 25e3, 4.2, 6.0),
            g(Tx::ScmPlus, -5e3, 4.6, 6.0),
        ],
        5 => vec![g(Tx::Davis, -233.3e3, 0.3, 2.5625)],
        _ => vec![
            g(Tx::Nexus, -30e3, 0.20, 10.0),
            g(Tx::Tx141th, 40e3, 1.30, 10.0),
            g(Tx::AcuriteTower, -50e3, 1.90, 10.0),
            g(Tx::Wh1080, 15e3, 2.20, 10.0),
            g(Tx::F007th, 48e3, 2.50, 10.0),
            g(Tx::OregonV3, -10e3, 2.80, 10.0),
            g(Tx::OregonV21, 25e3, 3.10, 10.0),
            g(Tx::Schrader, -45e3, 3.40, 10.0),
            g(Tx::Ev1527, 0.0, 3.60, 10.0),
            g(Tx::Toyota, 20e3, 4.20, 10.0),
            g(Tx::Renault, -35e3, 4.40, 10.0),
            g(Tx::Ford, 45e3, 4.60, 10.0),
            g(Tx::Efergy, -370e3, 4.80, 10.0),
            g(Tx::CurrentCost, 5e3, 5.00, 10.0),
        ],
    }
}
