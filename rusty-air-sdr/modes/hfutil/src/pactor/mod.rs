// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PACTOR-II / -III / -IV monitor and test signals (port of core/src/pactorhf/pactorhf_rx.cpp and pactorhf_gen.cpp).
//!
//! Physical layer only: the channel coding of PACTOR-II .. IV is proprietary, so (as the C++) the receiver identifies
//! the signal (carriers, speed level, symbol rate, clock, PSK order, the repeating frame and its constant part) and
//! produces no text.
//!
//! Input: complex baseband at 12 kHz, the dial at 0 Hz, the upper sideband audio above it. The last 20 s of 8 kHz audio
//! are kept and analysed every 8 s of input, inside `process` (the C++ keeps 40 s and analyses every 4 s on a worker
//! thread; one analysis of 20 s costs about 0.5 s here). The work happens at fixed input sample counts, so the result
//! does not depend on the block size.

use crate::common::{Rng, event_decode, level_db};
use crate::pactor_dsp::{self, Analysis, FS};
use num_complex::Complex64 as Cd;
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_mode_fldigi::common::UsbFront;
use std::f64::consts::PI;

pub const ID_II: ModeId = ModeId("pactor_ii");
pub const ID_III: ModeId = ModeId("pactor_iii");
pub const ID_IV: ModeId = ModeId("pactor_iv");
pub const RATE: f64 = 12_000.0;
/// Audio kept for the analysis, seconds.
const BUF_SEC: f64 = 20.0;
/// Input seconds between analyses.
const EVERY_SEC: f64 = 8.0;
/// Detection events kept (C++ kPactorHfEventsMax).
const EVENTS_MAX: usize = 60;
/// Symbols per carrier row in the "symbols" table (C++ kPactorHfRowSyms).
const ROW_SYMS: usize = 200;

pub fn name(v: i32) -> &'static str {
    match v {
        3 => "PACTOR-III",
        4 => "PACTOR-IV",
        _ => "PACTOR-II",
    }
}

fn id_of(v: i32) -> ModeId {
    match v {
        3 => ID_III,
        4 => ID_IV,
        _ => ID_II,
    }
}

/// Which of the 18 PACTOR-III carriers (0 .. 17) a speed level uses: the centred sets of the counts 2, 6, 14, 14, 16, 18.
pub fn pactor3_carriers(level: i32) -> Vec<usize> {
    let count = match level {
        1 => 2,
        2 => 6,
        3 | 4 => 14,
        5 => 16,
        _ => 18,
    };
    let first = (18 - count) / 2;
    (first..first + count).collect()
}

// ---------------------------------------------------------------- generator

#[derive(Clone, Debug)]
pub struct PactorGenCfg {
    /// 2, 3, 4.
    pub variant: i32,
    /// PACTOR-III speed level.
    pub level: i32,
    /// Phase steps per symbol (II / III), constellation points (IV).
    pub order: usize,
    /// Output rate; the output is analytic, the dial at 0 Hz.
    pub rate: f64,
    /// PACTOR-II: the middle of the pair.
    pub audio_centre_hz: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    /// In 3 kHz (the C++ uses 2.5 kHz); None: no noise.
    pub snr_db: Option<f64>,
    /// Per carrier amplitude (PACTOR-IV: the carrier).
    pub amp: f64,
    pub frame_syms: usize,
    pub sync_syms: usize,
    /// A second path 1.5 ms later at -6 dB.
    pub two_path: bool,
    /// > 0: flat fading with this Doppler spread.
    pub fade_hz: f64,
    pub seed: u64,
}

impl PactorGenCfg {
    /// The settings of the C++ synth for a variant (amplitudes as HfSynth).
    pub fn new(variant: i32) -> Self {
        let level = 3;
        let n = if variant == 3 {
            pactor3_carriers(level).len()
        } else {
            2
        };
        PactorGenCfg {
            variant,
            level,
            order: 4,
            rate: RATE,
            audio_centre_hz: 885.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            snr_db: None,
            amp: if variant == 4 {
                0.3
            } else {
                0.25 / (n as f64).sqrt()
            },
            frame_syms: 362,
            sync_syms: 40,
            two_path: false,
            fade_hz: 0.0,
            seed: 1,
        }
    }
    pub fn with_level(mut self, level: i32) -> Self {
        self.level = level.clamp(1, 6);
        if self.variant == 3 {
            self.amp = 0.25 / (pactor3_carriers(self.level).len() as f64).sqrt();
        }
        self
    }
}

const CTL: f64 = 8000.0;
const BLOCK: i64 = 2000;
const MARGIN: i64 = 16;

pub struct PactorGen {
    cfg: PactorGenCfg,
    rng: Rng,
    carriers: Vec<f64>,
    /// PACTOR-II / III: the cumulative phase of every carrier per symbol.
    cum: Vec<Vec<f64>>,
    /// PACTOR-IV symbols.
    iv: Vec<Cd>,
    rrc: Vec<f64>,
    n: u64,
    sigma: f64,
    fph: [f64; 4],
    ffr: [f64; 4],
    block_start: i64,
    amps: Vec<Vec<Cd>>,
    rot: Vec<Cd>,
    step: Vec<Cd>,
    delay_rot: Vec<Cd>,
}

impl PactorGen {
    pub fn new(c: PactorGenCfg) -> Self {
        let carriers: Vec<f64> = match c.variant {
            2 => vec![c.audio_centre_hz - 100.0, c.audio_centre_hz + 100.0],
            3 => pactor3_carriers(c.level)
                .iter()
                .map(|&i| 480.0 + 120.0 * i as f64)
                .collect(),
            _ => vec![1500.0],
        };
        let order = c.order.max(2);
        let mut sr = Rng::new(12345);
        let sync: Vec<usize> = (0..c.sync_syms)
            .map(|_| (sr.next_u64() % order as u64) as usize)
            .collect();
        let mut rng = Rng::new(c.seed);
        let frame = c.frame_syms.max(1);
        let mut cum = Vec::new();
        let mut iv = Vec::new();
        let mut rrc = Vec::new();
        if c.variant != 4 {
            // 100 frames of symbols, then they wrap (the C++ wraps at 400 s)
            let total = frame * 100;
            let stp = 2.0 * PI / order as f64;
            for k in 0..carriers.len() {
                let mut p = 0.0;
                let mut v = Vec::with_capacity(total + 2);
                for i in 0..total {
                    let pos = i % frame;
                    let s = if pos < c.sync_syms {
                        (sync[pos] + k) % order
                    } else {
                        (rng.next_u64() % order as u64) as usize
                    };
                    p = (p + s as f64 * stp) % (2.0 * PI);
                    v.push(p);
                }
                v.push(p);
                v.push(p);
                cum.push(v);
            }
        } else {
            let total = frame * 600;
            let a4 = [-3.0, -1.0, 1.0, 3.0];
            for i in 0..total {
                let pos = i % frame;
                let r = if pos < c.sync_syms {
                    sync[pos]
                } else {
                    (rng.next_u64() % order as u64) as usize
                };
                iv.push(if c.order <= 8 {
                    let off = if c.order == 2 { 0.0 } else { PI / order as f64 };
                    Cd::from_polar(1.0, 2.0 * PI * r as f64 / order as f64 + off)
                } else {
                    Cd::new(a4[(r >> 2) & 3], a4[r & 3]) / 10f64.sqrt()
                });
            }
            let span = 8.0;
            let alpha = 0.35;
            let len = (2.0 * span * 16.0) as usize + 1;
            rrc = (0..len)
                .map(|i| {
                    let t = (i as f64 - span * 16.0) / 16.0;
                    if t.abs() < 1e-9 {
                        1.0 - alpha + 4.0 * alpha / PI
                    } else if ((4.0 * alpha * t).abs() - 1.0).abs() < 1e-6 {
                        alpha / 2f64.sqrt()
                            * ((1.0 + 2.0 / PI) * (PI / (4.0 * alpha)).sin()
                                + (1.0 - 2.0 / PI) * (PI / (4.0 * alpha)).cos())
                    } else {
                        ((PI * t * (1.0 - alpha)).sin()
                            + 4.0 * alpha * t * (PI * t * (1.0 + alpha)).cos())
                            / (PI * t * (1.0 - (4.0 * alpha * t).powi(2)))
                    }
                })
                .collect();
        }
        let mut sigma = 0.0;
        if let Some(snr) = c.snr_db {
            let p_sig = if c.variant == 4 {
                c.amp * c.amp * 0.2
            } else {
                carriers.len() as f64 * c.amp * c.amp * 0.75
            };
            sigma = (p_sig / 10f64.powf(snr / 10.0) * c.rate / 3000.0 / 2.0).sqrt();
        }
        let mut ffr = [0.0; 4];
        for (i, f) in ffr.iter_mut().enumerate() {
            *f = c.fade_hz * (0.6 + 0.35 * i as f64) * 0.5;
        }
        let k_n = carriers.len();
        let step = carriers
            .iter()
            .map(|&f0| {
                let f = (f0 + c.cfo_hz) * (1.0 + c.clock_ppm * 1e-6);
                Cd::from_polar(1.0, 2.0 * PI * f / c.rate)
            })
            .collect();
        let delay_rot = carriers
            .iter()
            .map(|&f0| Cd::from_polar(1.0, -2.0 * PI * (f0 + c.cfo_hz) * 0.0015))
            .collect();
        PactorGen {
            rng,
            carriers,
            cum,
            iv,
            rrc,
            n: 0,
            sigma,
            fph: [0.0, 1.3, 2.9, 4.1],
            ffr,
            block_start: -1_000_000,
            amps: vec![vec![Cd::new(0.0, 0.0); (BLOCK + 2 * MARGIN + 2) as usize]; k_n],
            rot: vec![Cd::new(1.0, 0.0); k_n],
            step,
            delay_rot,
            cfg: c,
        }
    }

    pub fn carrier_hz(&self) -> &[f64] {
        &self.carriers
    }

    fn cp(&self, k: usize, j: i64) -> f64 {
        let n = self.cum[k].len() - 2;
        self.cum[k][j.max(0) as usize % n]
    }

    /// Baseband amplitude of PACTOR-II / III carrier k at time t: PACTOR-II raised-cosine cross-fades over the whole
    /// symbol, PACTOR-III a flat top with a cross-fade of +-0.18 symbol around the boundaries.
    fn carrier_at(&self, k: usize, t: f64) -> Cd {
        let x = t * 100.0;
        let i = x.floor() as i64;
        let f = x - i as f64;
        let h = if self.cfg.variant == 3 { 0.18 } else { 0.5 };
        let fade = |d: f64| {
            if d <= -h {
                0.0
            } else if d >= h {
                1.0
            } else {
                (PI * (d + h) / (4.0 * h)).sin().powi(2)
            }
        };
        let c0 = Cd::from_polar(1.0, self.cp(k, i));
        if f < h {
            let w = fade(f);
            return Cd::from_polar(1.0, self.cp(k, i - 1)) * (1.0 - w) + c0 * w;
        }
        if f > 1.0 - h {
            let w = fade(f - 1.0);
            return c0 * (1.0 - w) + Cd::from_polar(1.0, self.cp(k, i + 1)) * w;
        }
        c0
    }

    fn pulse_iv(&self, t_sym: f64) -> Cd {
        let span = 8i64;
        let i0 = t_sym.floor() as i64;
        let mut acc = Cd::new(0.0, 0.0);
        let len = self.iv.len() as i64;
        for j in i0 - span + 1..=i0 + span {
            let x = ((t_sym - j as f64) + span as f64) * 16.0;
            if x < 0.0 || x >= self.rrc.len() as f64 - 1.0 {
                continue;
            }
            let xi = x as usize;
            let fr = x - xi as f64;
            let h = self.rrc[xi] * (1.0 - fr) + self.rrc[xi + 1] * fr;
            acc += self.iv[j.rem_euclid(len) as usize] * h;
        }
        acc
    }

    fn fade(&self, t: f64) -> Cd {
        if self.cfg.fade_hz <= 0.0 {
            return Cd::new(1.0, 0.0);
        }
        let mut g = Cd::new(0.0, 0.0);
        for i in 0..4 {
            let s = if i % 2 == 1 { 1.0 } else { -1.0 };
            g += Cd::from_polar(0.5, 2.0 * PI * self.ffr[i] * t * s + self.fph[i]);
        }
        g
    }

    fn fill_block(&mut self, bs: i64) {
        self.block_start = bs;
        for k in 0..self.carriers.len() {
            for m in -MARGIN..=BLOCK + MARGIN {
                let t = (bs + m) as f64 / CTL;
                let b = if self.cfg.variant == 4 {
                    self.pulse_iv(t * 1800.0) * 0.45
                } else {
                    self.carrier_at(k, t)
                };
                self.amps[k][(m + MARGIN) as usize] = b * self.fade(t) * self.cfg.amp;
            }
        }
    }

    fn next(&mut self) -> Cd {
        let t = self.n as f64 / self.cfg.rate * (1.0 + self.cfg.clock_ppm * 1e-6);
        self.n += 1;
        let x = t * CTL;
        let m = x.floor() as i64;
        let fr = x - m as f64;
        if m < self.block_start || m >= self.block_start + BLOCK {
            self.fill_block(m.div_euclid(BLOCK) * BLOCK);
        }
        let mi = (m - self.block_start + MARGIN) as usize;
        let dly = (0.0015 * CTL).round() as usize;
        let mut s = Cd::new(0.0, 0.0);
        for k in 0..self.carriers.len() {
            let a = &self.amps[k];
            let mut v = a[mi] * (1.0 - fr) + a[mi + 1] * fr;
            if self.cfg.two_path {
                let d = a[mi - dly] * (1.0 - fr) + a[mi - dly + 1] * fr;
                v += d * 0.5 * self.delay_rot[k];
            }
            s += v * self.rot[k];
            self.rot[k] *= self.step[k];
            if self.n & 1023 == 0 {
                let r = self.rot[k];
                self.rot[k] = r / r.norm();
            }
        }
        if self.sigma > 0.0 {
            s += Cd::new(self.sigma * self.rng.gauss(), self.sigma * self.rng.gauss());
        }
        s
    }
}

impl Generator for PactorGen {
    fn mode(&self) -> ModeId {
        id_of(self.cfg.variant)
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let s = self.next();
            *o = Complex32::new(s.re as f32, s.im as f32);
        }
    }
}

// ---------------------------------------------------------------- receiver

pub struct PactorReceiver {
    wanted: i32,
    usb: UsbFront,
    aud: Vec<f32>,
    /// The last BUF_SEC seconds of 8 kHz audio (ring).
    buf: Vec<f32>,
    wr: usize,
    /// Audio samples so far.
    na: u64,
    next_analysis: u64,
    level: f32,
    last: Option<Analysis>,
    analyses: u64,
    detections: u64,
    last_variant: i32,
    last_carriers: usize,
    last_sig_time: f64,
    /// Detection events (newest first), for the table.
    events: Vec<(f64, String)>,
    out_decodes: Vec<Decode>,
    out_tables: bool,
    decodes: u64,
}

mod receiver;

pub use receiver::*;
