// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The D8PSK of VDL Modes 2 and 3 (ICAO Annex 10 Vol III Part I 6.3.2 / 6.4.2): 10 500 symbols/s, Gray-coded phase steps in units of
//! pi/4, raised cosine pulses (alpha 0.6). The test-signal modulator renders a burst (ramp-up symbols, training, data, tail) at any rate.

use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

/// Symbols per second.
pub const SYMBOL_RATE: f64 = 10_500.0;
/// Annex 10 Table 6-1: phase step (units of pi/4) to its three bits, the first sent the most significant.
pub const GRAY_BITS: [u8; 8] = [0, 1, 3, 2, 6, 7, 5, 4];

/// The phase step that sends these three bits.
pub fn step_for_bits(b: u8) -> u8 {
    GRAY_BITS.iter().position(|&g| g == (b & 7)).unwrap_or(0) as u8
}

const RAMP: usize = 3;
const SPAN: f64 = 5.0;
const RES: usize = 256;

/// One burst as symbols: the absolute phase (units of pi/4) and the envelope of each, ramp included.
#[derive(Clone, Debug, Default)]
pub struct Wave {
    pub ph: Vec<u8>,
    pub env: Vec<f32>,
    /// Sample position (at the render rate) of the first symbol after the ramp.
    pub start: f64,
    pub car_hz: f64,
    pub amp: f64,
    pub phase: f64,
}

impl Wave {
    /// A burst: three ramp symbols at phase 0, the `training` phases, then `bits` as phase steps, then two tail symbols.
    pub fn new(training: &[u8], bits: &[u8]) -> Wave {
        let mut w = Wave::default();
        for e in [0.2f32, 0.6, 0.9] {
            w.ph.push(0);
            w.env.push(e);
        }
        for &p in training {
            w.ph.push(p & 7);
            w.env.push(1.0);
        }
        let mut cur = *w.ph.last().unwrap_or(&0);
        for c in bits.chunks(3) {
            let b = (c[0] << 2)
                | (c.get(1).copied().unwrap_or(0) << 1)
                | c.get(2).copied().unwrap_or(0);
            cur = (cur + step_for_bits(b)) % 8;
            w.ph.push(cur);
            w.env.push(1.0);
        }
        w.ph.push(cur);
        w.env.push(0.6);
        w.ph.push(cur);
        w.env.push(0.25);
        w
    }

    /// Symbols in the burst (ramp and tail included).
    pub fn symbols(&self) -> usize {
        self.ph.len()
    }

    /// The last sample (at `rate`) the burst touches.
    pub fn end_sample(&self, rate: f64) -> f64 {
        self.start + (self.ph.len() as f64 + SPAN) * rate / SYMBOL_RATE
    }

    /// Adds the burst to `out`, whose first sample is `out_start` (samples at `rate`).
    pub fn render(&self, table: &PulseTable, out: &mut [Complex32], out_start: i64, rate: f64) {
        let t = rate / SYMBOL_RATE;
        let s0 = self.start - (RAMP as f64 + SPAN) * t;
        let s1 = self.start + (self.ph.len() as f64 - RAMP as f64 + SPAN) * t;
        let a = out_start.max(s0.ceil() as i64);
        let b = (out_start + out.len() as i64).min(s1.floor() as i64);
        if a >= b {
            return;
        }
        let pts: Vec<Complex32> = (0..8)
            .map(|k| Complex32::from_polar(self.amp as f32, (k as f64 * PI / 4.0) as f32))
            .collect();
        let ns = self.ph.len() as i64;
        let w = 2.0 * PI * self.car_hz / rate;
        for i in a..b {
            let u = (i as f64 - self.start) / t + RAMP as f64;
            let k0 = ((u - SPAN).ceil() as i64).max(0);
            let k1 = ((u + SPAN).floor() as i64).min(ns - 1);
            let mut acc = Complex32::new(0.0, 0.0);
            for k in k0..=k1 {
                acc += pts[self.ph[k as usize] as usize]
                    * (self.env[k as usize] * table.at(u - k as f64));
            }
            let ph = w * (i as f64 - self.start) + self.phase;
            out[(i - out_start) as usize] += acc * Complex32::new(ph.cos() as f32, ph.sin() as f32);
        }
    }
}

/// The raised cosine pulse (alpha 0.6, gently truncated to +-5 symbols) as a table.
pub struct PulseTable(Vec<f32>);

impl Default for PulseTable {
    fn default() -> Self {
        Self::new()
    }
}

impl PulseTable {
    pub fn new() -> PulseTable {
        let n = (2.0 * SPAN) as usize * RES + 2;
        let a = 0.6;
        let v = (0..n)
            .map(|i| {
                let x = i as f64 / RES as f64 - SPAN;
                let s = if x.abs() < 1e-9 {
                    1.0
                } else {
                    (PI * x).sin() / (PI * x)
                };
                let d = 1.0 - 4.0 * a * a * x * x;
                let c = if d.abs() < 1e-9 {
                    PI / 4.0
                } else {
                    (PI * a * x).cos() / d
                };
                let w = 0.5 + 0.5 * (PI * x / SPAN).cos();
                (s * c * w) as f32
            })
            .collect();
        PulseTable(v)
    }
    fn at(&self, x: f64) -> f32 {
        let u = (x + SPAN) * RES as f64;
        if u <= 0.0 || u >= 2.0 * SPAN * RES as f64 {
            return 0.0;
        }
        let i = u as usize;
        let f = (u - i as f64) as f32;
        self.0[i] * (1.0 - f) + self.0[i + 1] * f
    }
}
