// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Robust Packet test signal, physical layer only (port of core/src/rpr/rpr_gen.cpp). Nothing is transmitted.
//!
//! The real channel coding is not public, so the symbols are NOT RPR frames: every burst is an 8-symbol-per-carrier
//! DPSK preamble (a fixed pseudo-random pattern of our own) followed by pseudo-random differential symbols, then a
//! pause. What follows the published facts: eight carriers 60 Hz apart around 1500 Hz, 50 baud, D-BPSK (level 1) or
//! D-QPSK (level 2). The pulse shape is an assumption: a 20 ms symbol made of a 1/60 s active part and a 3.33 ms
//! guard, cross-faded.

use super::dsp::{CARRIERS, carriers_for};
use num_complex::Complex64 as Cd;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mode_hfutil::common::Rng;
use std::f64::consts::PI;

const LEAD: usize = 3;
const PRE: usize = 8;
const H: f64 = 1.0 / 12.0;
const T: f64 = 0.02;

fn win(d: f64) -> f64 {
    let u = d.abs();
    if u <= 0.5 - H {
        return 1.0;
    }
    if u >= 0.5 + H {
        return 0.0;
    }
    let c = (PI * (u - (0.5 - H)) / (4.0 * H)).cos();
    c * c
}

#[derive(Clone, Debug)]
pub struct RprGenCfg {
    /// Speed level: 1 D-BPSK, 2 D-QPSK.
    pub level: u32,
    pub rate: f64,
    pub centre_hz: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    /// Signal (during a burst) over noise in 3 kHz; None: no noise.
    pub snr_db: Option<f64>,
    /// Per carrier amplitude.
    pub amp: f64,
    /// Payload symbols per carrier (after the 8 symbol preamble).
    pub burst_syms: usize,
    pub gap_sec: f64,
    /// > 0: flat Rayleigh-like fading with this Doppler spread.
    pub fade_hz: f64,
    pub seed: u64,
}

impl Default for RprGenCfg {
    fn default() -> Self {
        RprGenCfg {
            level: 2,
            rate: super::RATE,
            centre_hz: 1500.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            snr_db: Some(20.0),
            amp: 0.08,
            burst_syms: 60,
            gap_sec: 1.5,
            fade_hz: 0.0,
            seed: 1,
        }
    }
}

pub struct RprGen {
    id: ModeId,
    cfg: RprGenCfg,
    order: u32,
    s: usize,
    burst_len: f64,
    period: f64,
    rng: Rng,
    sigma: f64,
    n: u64,
    rot: [Cd; CARRIERS],
    stp: [Cd; CARRIERS],
    cur_burst: i64,
    phase: Vec<Vec<f64>>,
    ffr: [f64; 4],
}

const FPH: [f64; 4] = [0.0, 1.3, 2.9, 4.1];

impl RprGen {
    pub fn new(id: ModeId, cfg: RprGenCfg) -> Self {
        let order = if cfg.level == 1 { 2 } else { 4 };
        let s = 1 + PRE + cfg.burst_syms.max(1);
        let burst_len = (s + 2 * LEAD) as f64 * T;
        let carriers = carriers_for(cfg.centre_hz);
        let stp = std::array::from_fn(|k| {
            let f = (carriers[k] + cfg.cfo_hz) * (1.0 + cfg.clock_ppm * 1e-6);
            Cd::from_polar(1.0, 2.0 * PI * f / cfg.rate)
        });
        let sigma = cfg
            .snr_db
            .map(|snr| {
                (CARRIERS as f64 * cfg.amp * cfg.amp / 10f64.powf(snr / 10.0) * cfg.rate
                    / 3000.0
                    / 2.0)
                    .sqrt()
            })
            .unwrap_or(0.0);
        let ffr = std::array::from_fn(|i| cfg.fade_hz * (0.6 + 0.35 * i as f64) * 0.5);
        RprGen {
            id,
            order,
            s,
            burst_len,
            period: burst_len + cfg.gap_sec.max(0.0),
            rng: Rng::new(cfg.seed.wrapping_add(17)),
            sigma,
            n: 0,
            rot: [Cd::new(1.0, 0.0); CARRIERS],
            stp,
            cur_burst: -1,
            phase: Vec::new(),
            ffr,
            cfg,
        }
    }

    pub fn burst_sec(&self) -> f64 {
        self.burst_len
    }
    pub fn period_sec(&self) -> f64 {
        self.period
    }

    /// What burst `b` sends: [carrier][i] the step of symbol i + 1 (the preamble first).
    pub fn steps(&self, b: u64) -> Vec<Vec<u8>> {
        let mut pr = Rng::new(777);
        let mut r = Rng::new(self.cfg.seed.wrapping_mul(1_000_003).wrapping_add(b));
        (0..CARRIERS)
            .map(|_| {
                (0..self.s - 1)
                    .map(|i| {
                        let g = if i < PRE { &mut pr } else { &mut r };
                        (g.next_u64() % self.order as u64) as u8
                    })
                    .collect()
            })
            .collect()
    }

    fn amp_at(&mut self, k: usize, t: f64) -> Cd {
        let b = (t / self.period).floor();
        let tau = t - b * self.period;
        if tau >= self.burst_len || b < 0.0 {
            return Cd::default();
        }
        if b as i64 != self.cur_burst {
            self.cur_burst = b as i64;
            let st = 2.0 * PI / self.order as f64;
            self.phase = self
                .steps(b as u64)
                .iter()
                .map(|v| {
                    let mut p = 0.0;
                    std::iter::once(0.0)
                        .chain(v.iter().map(|&s| {
                            p += s as f64 * st;
                            p
                        }))
                        .collect()
                })
                .collect();
        }
        let x = tau / T - LEAD as f64;
        let mut a = Cd::default();
        let m0 = x.floor() as i64;
        for m in m0..=m0 + 1 {
            if m < 0 || m >= self.s as i64 {
                continue;
            }
            a += Cd::from_polar(win(x - m as f64), self.phase[k][m as usize]);
        }
        a
    }

    fn fade(&self, t: f64) -> Cd {
        if self.cfg.fade_hz <= 0.0 {
            return Cd::new(1.0, 0.0);
        }
        (0..4)
            .map(|i| {
                let sgn = if i % 2 == 1 { 1.0 } else { -1.0 };
                Cd::from_polar(0.5, 2.0 * PI * self.ffr[i] * t * sgn + FPH[i])
            })
            .sum()
    }

    fn next(&mut self) -> Cd {
        let t = self.n as f64 / self.cfg.rate * (1.0 + self.cfg.clock_ppm * 1e-6);
        self.n += 1;
        let g = self.fade(t) * self.cfg.amp;
        let mut s = Cd::default();
        for k in 0..CARRIERS {
            s += self.amp_at(k, t) * g * self.rot[k];
            self.rot[k] *= self.stp[k];
            if self.n & 1023 == 0 {
                self.rot[k] /= self.rot[k].norm();
            }
        }
        if self.sigma > 0.0 {
            s += Cd::new(self.sigma * self.rng.gauss(), self.sigma * self.rng.gauss());
        }
        s
    }
}

impl Generator for RprGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let s = self.next();
            *o = Complex32::new(s.re as f32, s.im as f32);
        }
    }
}
