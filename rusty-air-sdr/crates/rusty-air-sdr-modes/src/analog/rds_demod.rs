// SPDX-License-Identifier: GPL-3.0-or-later
//! The RDS symbol demodulator of the FM broadcast receiver (port of
//! `core/src/fm/fm_rx.cpp`).

use rusty_air_sdr_core::Complex32;
use std::f64::consts::{PI, TAU};

const RDS_RATE: f64 = 19_000.0;
const RDS_BAUD: f64 = 1187.5;

/// RDS symbol demodulator at 16 samples per symbol: carrier phase (Costas
/// loop at the symbol rate), matched filter, bit timing by the energy of the
/// 16 sampling phases.
#[derive(Debug, Clone)]
pub(super) struct RdsDemod {
    costas_ph: f64,
    costas_fr: f64,
    mf: [Complex32; 16],
    tpl: [f32; 16],
    pos: usize,
    sample_idx: usize,
    best: usize,
    since: u32,
    energy: [f32; 16],
    prev_sym: bool,
    sym_avg: f32,
}

impl RdsDemod {
    pub(super) fn new() -> Self {
        let mut tpl = [0.0; 16];
        for (k, t) in tpl.iter_mut().enumerate() {
            *t = (TAU * (k as f64 + 0.5) / 16.0).sin() as f32;
        }
        RdsDemod {
            costas_ph: 0.0,
            costas_fr: 0.0,
            mf: [Complex32::default(); 16],
            tpl,
            pos: 0,
            sample_idx: 0,
            best: 0,
            since: 0,
            energy: [0.0; 16],
            prev_sym: false,
            sym_avg: 0.01,
        }
    }

    pub(super) fn reset_carrier(&mut self) {
        self.costas_ph = 0.0;
        self.costas_fr = 0.0;
    }

    /// One sample at 19 kHz; returns a data bit when a symbol is complete.
    pub(super) fn sample(&mut self, z: Complex32, synced: bool) -> Option<bool> {
        let z = if z.re.is_finite() && z.im.is_finite() {
            z
        } else {
            Complex32::default()
        };
        let r = z * Complex32::from_polar(1.0, -self.costas_ph as f32);
        self.costas_ph = (self.costas_ph + self.costas_fr + PI).rem_euclid(TAU) - PI;
        self.mf[self.pos] = r;
        self.pos = (self.pos + 1) & 15;
        let mut y = Complex32::default();
        for k in 0..16 {
            y += self.mf[(self.pos + k) & 15] * self.tpl[k];
        }
        let ph = self.sample_idx & 15;
        let e = y.norm_sqr();
        self.energy[ph] += (if e.is_finite() { e } else { 0.0 } - self.energy[ph]) * 0.01;
        let mut best = 0;
        for k in 1..16 {
            if self.energy[k] > self.energy[best] {
                best = k;
            }
        }
        if self.energy[best] > 1.15 * self.energy[self.best] {
            self.best = best;
        }
        self.sample_idx = self.sample_idx.wrapping_add(1);
        self.since += 1;
        // A symbol at the best phase or up to two samples after it, at most
        // one per 8 samples: a moving best phase neither repeats nor skips one.
        if self.since < 8 || ((ph + 16 - self.best) & 15) >= 3 {
            return None;
        }
        self.since = 0;
        self.sym_avg += (y.re.abs() - self.sym_avg) * 0.02;
        if !self.sym_avg.is_finite() {
            self.sym_avg = 0.01;
        }
        let sym = y.re >= 0.0;
        // Costas loop once per symbol: wide (20 Hz) until blocks decode, then 5 Hz.
        let err = (if sym { y.im } else { -y.im }) as f64 / (self.sym_avg as f64).max(1e-9);
        let err = if err.is_finite() {
            err.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        let bn = if synced { 5.0 } else { 20.0 };
        let wn = 2.0 * bn / (0.707 + 1.0 / (4.0 * 0.707));
        let wt = wn / RDS_BAUD;
        self.costas_ph += 2.0 * 0.707 * wt * err;
        let lim = TAU * 25.0 / RDS_RATE;
        self.costas_fr = (self.costas_fr + wt * wt * err / 16.0).clamp(-lim, lim);
        let bit = sym ^ self.prev_sym;
        self.prev_sym = sym;
        Some(bit)
    }
}
