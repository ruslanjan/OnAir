// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Helpers of the tests: a noise source, channel impairments and a check of the received transport stream.

#![allow(dead_code)]

use rusty_air_sdr_core::Complex32;
use std::sync::{Arc, Mutex};

/// xorshift64* and Box-Muller: repeatable Gaussian noise.
pub struct Noise(u64);

impl Noise {
    pub fn new(seed: u64) -> Self {
        Noise(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        ((self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> (f64, f64) {
        let r = (-2.0 * self.uniform().ln()).sqrt();
        let a = 2.0 * std::f64::consts::PI * self.uniform();
        (r * a.cos(), r * a.sin())
    }
}

/// Mean power of a signal.
pub fn power(x: &[Complex32]) -> f64 {
    x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len().max(1) as f64
}

/// Adds complex white noise for an SNR (dB) measured over the whole sample band.
pub fn add_noise(x: &mut [Complex32], snr_db: f64, seed: u64) {
    let p = power(x);
    let s = (p / 10f64.powf(snr_db / 10.0) / 2.0).sqrt();
    let mut n = Noise::new(seed);
    for v in x.iter_mut() {
        let (a, b) = n.gauss();
        *v += Complex32::new((a * s) as f32, (b * s) as f32);
    }
}

/// Frequency offset (Hz at the sample rate `fs`).
pub fn shift(x: &mut [Complex32], hz: f64, fs: f64) {
    let w = 2.0 * std::f64::consts::PI * hz / fs;
    for (i, v) in x.iter_mut().enumerate() {
        let (s, c) = (w * i as f64).sin_cos();
        *v *= Complex32::new(c as f32, s as f32);
    }
}

/// Sample clock offset: the receiver's clock runs `ppm` fast (cubic interpolation).
pub fn resample_ppm(x: &[Complex32], ppm: f64) -> Vec<Complex32> {
    let r = 1.0 + ppm * 1e-6;
    let mut out = Vec::with_capacity(x.len());
    let mut t = 1.0f64;
    while (t as usize) + 2 < x.len() {
        let i = t as usize;
        let f = (t - i as f64) as f32;
        let (p0, p1, p2, p3) = (x[i - 1], x[i], x[i + 1], x[i + 2]);
        let a = p3 - p0 + (p1 - p2) * 3.0;
        let b = p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3;
        let c = p2 - p0;
        out.push(p1 + (c + (b + a * f) * f) * f * 0.5);
        t += 1.0 / r;
    }
    out
}

/// The packets a generator sent, shared with the test.
pub type Sent = Arc<Mutex<Vec<[u8; 188]>>>;

/// How many received packets continue the sent stream in order, without a gap; and the count of all received.
pub fn check_stream(sent: &[[u8; 188]], got: &[[u8; 188]]) -> (usize, usize) {
    if got.is_empty() {
        return (0, 0);
    }
    let mut best = 0;
    for first in (0..sent.len()).filter(|&i| sent[i] == got[0]) {
        let ok = got
            .iter()
            .zip(&sent[first..])
            .take_while(|(g, s)| g == s)
            .count();
        best = best.max(ok);
    }
    let ok = best;
    (ok, got.len())
}
