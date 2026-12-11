// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The W1A voiceband modes (port of `core/src/w1a/`): the ELT 121.5 MHz swept-tone detector, the voice inversion scrambler
//! detector and descrambler, and HF packet radio (AX.25 in 300 Bd AFSK). Input: complex baseband at 12 kHz. Packet: the upper
//! sideband, audio frequency f at +f Hz. Inversion: a narrow-FM channel at 0 Hz. ELT: an AM channel at 0 Hz.

pub mod elt;
pub mod invert;
pub mod packet;

#[cfg(test)]
mod tests;

use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const RATE: f64 = 12_000.0;

/// Windowed-sinc low-pass (Hamming), streaming.
#[derive(Clone, Debug)]
pub struct Fir {
    h: Vec<f32>,
    d: Vec<f32>,
    w: usize,
}

impl Fir {
    pub fn new(cutoff_hz: f64, taps: usize, rate: f64) -> Self {
        let n = taps | 1;
        let c = (n / 2) as f64;
        let fc = cutoff_hz / rate;
        let mut h: Vec<f64> = (0..n)
            .map(|i| {
                let t = i as f64 - c;
                let v = if t == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * PI * fc * t).sin() / (PI * t)
                };
                v * (0.54 - 0.46 * (2.0 * PI * i as f64 / (n - 1) as f64).cos())
            })
            .collect();
        let s: f64 = h.iter().sum();
        for v in &mut h {
            *v /= s;
        }
        Fir {
            h: h.into_iter().map(|v| v as f32).collect(),
            d: vec![0.0; 2 * n],
            w: 0,
        }
    }
    pub fn delay(&self) -> usize {
        self.h.len() / 2
    }
    pub fn process(&mut self, x: f32) -> f32 {
        let n = self.h.len();
        self.d[self.w] = x;
        self.d[self.w + n] = x;
        self.w = (self.w + 1) % n;
        self.d[self.w..self.w + n]
            .iter()
            .zip(&self.h)
            .map(|(a, b)| a * b)
            .sum()
    }
}

/// 12 kHz -> 48 kHz audio: zero stuffing and a 5 kHz low-pass.
#[derive(Clone, Debug)]
pub struct Up4 {
    fir: Fir,
}

impl Default for Up4 {
    fn default() -> Self {
        Up4 {
            fir: Fir::new(5000.0, 95, 48_000.0),
        }
    }
}

impl Up4 {
    pub fn push(&mut self, x: &[f32], out: &mut Vec<f32>) {
        for &v in x {
            out.push(self.fir.process(4.0 * v).clamp(-1.0, 1.0));
            for _ in 0..3 {
                out.push(self.fir.process(0.0).clamp(-1.0, 1.0));
            }
        }
    }
}

/// Test impairments: carrier offset, white noise for an SNR in a 3 kHz band (>= 90: none), sample clock error in ppm.
pub fn impair(x: &[Complex32], cfo_hz: f64, snr_db_3k: f64, ppm: f64, seed: u64) -> Vec<Complex32> {
    let r = 1.0 + ppm * 1e-6;
    let mut y = Vec::with_capacity((x.len() as f64 / r) as usize + 1);
    let mut t = 0.0f64;
    while t + 1.0 < x.len() as f64 {
        let k = t as usize;
        let f = (t - k as f64) as f32;
        y.push(x[k] * (1.0 - f) + x[k + 1] * f);
        t += r;
    }
    let (mut ps, mut nz) = (0.0f64, 0usize);
    for v in &y {
        let p = v.norm_sqr() as f64;
        if p > 1e-8 {
            ps += p;
            nz += 1;
        }
    }
    let ps = if nz > 0 { ps / nz as f64 } else { 0.0 };
    let sig = if snr_db_3k < 90.0 {
        (4.0 * ps / 10f64.powf(snr_db_3k / 10.0) / 2.0).sqrt()
    } else {
        0.0
    };
    let mut rng = Rng::new(seed);
    for (i, v) in y.iter_mut().enumerate() {
        let p = 2.0 * PI * ((cfo_hz * i as f64 / RATE) % 1.0);
        *v *= Complex32::new(p.cos() as f32, p.sin() as f32);
    }
    rng.add_noise(&mut y, sig as f32);
    y
}

/// A generator that plays a prepared signal over and over.
pub struct LoopGen {
    mode: ModeId,
    x: Vec<Complex32>,
    pos: usize,
}

impl LoopGen {
    pub fn new(mode: ModeId, x: Vec<Complex32>) -> Self {
        let x = if x.is_empty() {
            vec![Complex32::default()]
        } else {
            x
        };
        LoopGen { mode, x, pos: 0 }
    }
}

impl Generator for LoopGen {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for v in out.iter_mut() {
            *v = self.x[self.pos];
            self.pos = (self.pos + 1) % self.x.len();
        }
    }
}
