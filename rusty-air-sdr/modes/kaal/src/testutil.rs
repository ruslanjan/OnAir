// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test helpers: deterministic noise, frequency and clock offsets, block-wise feeding.

use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

/// Deterministic Gaussian noise (xorshift + Box-Muller).
pub struct Noise(u64);

impl Noise {
    pub fn new(seed: u64) -> Noise {
        Noise(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn uni(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 + 0.5) / 9_007_199_254_740_992.0
    }
    pub fn gauss(&mut self) -> f64 {
        let (u, v) = (self.uni(), self.uni());
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
}

/// Mean power of the samples that are not zero (the bursts).
pub fn burst_power(x: &[Complex32]) -> f64 {
    let (mut s, mut n) = (0f64, 0usize);
    for v in x {
        let p = f64::from(v.norm_sqr());
        if p > 1e-12 {
            s += p;
            n += 1;
        }
    }
    if n == 0 { 0.0 } else { s / n as f64 }
}

/// Complex white noise at `snr_db` measured in `bw` Hz of a stream at `rate`, for a signal of power `ps`.
pub fn add_noise(x: &mut [Complex32], ps: f64, snr_db: f64, bw: f64, rate: f64, seed: u64) {
    let n_total = ps / 10f64.powf(snr_db / 10.0) * (rate / bw);
    let s = (n_total / 2.0).sqrt();
    let mut g = Noise::new(seed);
    for v in x.iter_mut() {
        *v += Complex32::new((g.gauss() * s) as f32, (g.gauss() * s) as f32);
    }
}

/// Shift by `hz` at `rate`.
pub fn shift(x: &mut [Complex32], hz: f64, rate: f64) {
    let w = std::f64::consts::TAU * hz / rate;
    for (n, v) in x.iter_mut().enumerate() {
        let ph = (w * n as f64) % std::f64::consts::TAU;
        *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
}

/// The sender's clock runs fast by `ppm`: the signal is read at a rate `ppm` low (cubic interpolation).
pub fn clock(x: &[Complex32], ppm: f64) -> Vec<Complex32> {
    let step = 1.0 + ppm * 1e-6;
    let mut out = Vec::with_capacity(x.len());
    let mut t = 1.0f64;
    while t + 2.0 < x.len() as f64 {
        let i = t.floor() as usize;
        let f = (t - i as f64) as f32;
        let (y0, y1, y2, y3) = (x[i - 1], x[i], x[i + 1], x[i + 2]);
        let a = y3 - y0 + (y1 - y2) * 3.0;
        let b = y0 * 2.0 - y1 * 5.0 + y2 * 4.0 - y3;
        let c = y2 - y0;
        out.push(y1 + ((a * f + b) * f + c) * f * 0.5);
        t += step;
    }
    out
}

/// Feed in blocks of `block` samples; all decodes.
pub fn run(rx: &mut dyn Receiver, x: &[Complex32], block: usize) -> Vec<Decode> {
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
    }
    all
}

pub fn summaries(d: &[Decode]) -> Vec<String> {
    d.iter().map(|d| d.summary.clone()).collect()
}

/// Random, NaN, huge and empty input must not panic.
pub fn garbage(rx: &mut dyn Receiver, rate: f64) {
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut g = Noise::new(99);
    let n = (rate * 3.0) as usize;
    let rnd: Vec<Complex32> = (0..n)
        .map(|_| Complex32::new(g.uni() as f32 * 2.0 - 1.0, g.uni() as f32 * 2.0 - 1.0))
        .collect();
    rx.process(&rnd, &mut out);
    let nan = vec![Complex32::new(f32::NAN, f32::INFINITY); n / 3];
    rx.process(&nan, &mut out);
    let huge = vec![Complex32::new(1e30, -1e30); n / 3];
    rx.process(&huge, &mut out);
    rx.process(&rnd, &mut out);
    let _ = rx.status();
    rx.reset();
    rx.process(&rnd[..1], &mut out);
}
