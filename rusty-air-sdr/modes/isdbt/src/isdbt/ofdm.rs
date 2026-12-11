// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The pilot-grid interpolator (windowed sinc with the channel's delay centred in its pass band, after
//! `GridInterpolator` in `core/src/t2/t2ofdm.cpp`; the same code as the DVB-T crate's) and a rotator.

use rusty_air_sdr_core::Complex32;

const HALF: usize = 8;

fn bessel_i0(x: f64) -> f64 {
    let mut sum = 1.0;
    let mut term = 1.0;
    let q = x * x / 4.0;
    for k in 1..40 {
        term *= q / (k as f64 * k as f64);
        sum += term;
        if term < 1e-12 * sum {
            break;
        }
    }
    sum
}

/// Interpolates a channel known every `s` carriers onto every carrier.
#[derive(Default)]
pub struct GridInterp {
    s: usize,
    /// taps[p][t] for output phase p (0..s).
    taps: Vec<[f32; 2 * HALF]>,
    pre: Vec<Complex32>,
    work: Vec<Complex32>,
}

impl GridInterp {
    fn build(&mut self, s: usize) {
        self.s = s;
        let beta = 5.0;
        self.taps = (0..s)
            .map(|p| {
                let frac = p as f64 / s as f64;
                let mut h = [0f64; 2 * HALF];
                for (t, v) in h.iter_mut().enumerate() {
                    let x = frac - (t as f64 - (HALF as f64 - 1.0));
                    let sinc = if x.abs() < 1e-12 {
                        1.0
                    } else {
                        (std::f64::consts::PI * x).sin() / (std::f64::consts::PI * x)
                    };
                    let r = x / HALF as f64;
                    let w = if r.abs() >= 1.0 {
                        0.0
                    } else {
                        bessel_i0(beta * (1.0 - r * r).sqrt()) / bessel_i0(beta)
                    };
                    *v = sinc * w;
                }
                let sum: f64 = h.iter().sum();
                let mut o = [0f32; 2 * HALF];
                for t in 0..2 * HALF {
                    o[t] = (h[t] / sum) as f32;
                }
                o
            })
            .collect();
    }

    /// `grid[n]` is the channel at carrier `s n`; `h` gets carriers 0..k. `tau0`: centre of the channel's delay
    /// spread in samples of an `n_fft` transform (NaN: measured from the grid).
    pub fn run(
        &mut self,
        grid: &[Complex32],
        s: usize,
        k: usize,
        n_fft: usize,
        tau0: f64,
        h: &mut Vec<Complex32>,
    ) {
        h.clear();
        let m = grid.len();
        if m == 0 || s == 0 {
            h.resize(k, Complex32::new(1.0, 0.0));
            return;
        }
        if s != self.s {
            self.build(s);
        }
        // the delay centre: given, or the power centroid of the channel (from the phase step along the grid)
        let tau0 = if tau0.is_finite() {
            tau0
        } else {
            let (mut ar, mut ai) = (0f64, 0f64);
            for w in grid.windows(2) {
                let z = w[1] * w[0].conj();
                ar += z.re as f64;
                ai += z.im as f64;
            }
            if ar == 0.0 && ai == 0.0 {
                0.0
            } else {
                -ai.atan2(ar) * n_fft as f64 / (2.0 * std::f64::consts::PI * s as f64)
            }
        };
        let pad = HALF + 2;
        self.pre.clear();
        self.pre.resize(m + 2 * pad, Complex32::new(0.0, 0.0));
        let step = 2.0 * std::f64::consts::PI * s as f64 * tau0 / n_fft as f64;
        let rot = rotator(step, m);
        for i in 0..m {
            self.pre[pad + i] = grid[i] * rot[i];
        }
        // odd reflection about both edges keeps linear trends
        for i in 1..=pad {
            let a = (i).min(m - 1);
            let b = (m - 1).saturating_sub(i);
            self.pre[pad - i] = self.pre[pad] * 2.0 - self.pre[pad + a];
            self.pre[pad + m - 1 + i] = self.pre[pad + m - 1] * 2.0 - self.pre[pad + b];
        }
        self.work.clear();
        self.work.resize(m * s, Complex32::new(0.0, 0.0));
        for i in 0..m {
            self.work[i * s] = self.pre[pad + i];
            for p in 1..s {
                let taps = &self.taps[p];
                let base = pad + i - (HALF - 1);
                let mut acc = Complex32::new(0.0, 0.0);
                for (t, &w) in taps.iter().enumerate() {
                    acc += self.pre[base + t] * w;
                }
                self.work[i * s + p] = acc;
            }
        }
        let post = rotator(-2.0 * std::f64::consts::PI * tau0 / n_fft as f64, k);
        for i in 0..k {
            let v = if i < self.work.len() {
                self.work[i]
            } else {
                *self.work.last().unwrap_or(&Complex32::new(1.0, 0.0))
            };
            h.push(v * post[i]);
        }
    }
}

/// e^{j step i} for i in 0..n (double precision recurrence, renormalised).
pub fn rotator(step: f64, n: usize) -> Vec<Complex32> {
    let mut out = Vec::with_capacity(n);
    let (s, c) = step.sin_cos();
    let (mut zr, mut zi) = (1.0f64, 0.0f64);
    for i in 0..n {
        out.push(Complex32::new(zr as f32, zi as f32));
        let nr = zr * c - zi * s;
        zi = zr * s + zi * c;
        zr = nr;
        if i & 255 == 255 {
            let m = (zr * zr + zi * zi).sqrt();
            zr /= m;
            zi /= m;
        }
    }
    out
}

/// Multiplies `x[i]` by e^{j (ph0 + dph i)} (blocks of 64 with an exact phasor at each block start).
pub fn rotate(x: &mut [Complex32], ph0: f64, dph: f64) {
    let mut tab = [Complex32::new(0.0, 0.0); 64];
    for (i, t) in tab.iter_mut().enumerate() {
        let (s, c) = (dph * i as f64).sin_cos();
        *t = Complex32::new(c as f32, s as f32);
    }
    for (bi, blk) in x.chunks_mut(64).enumerate() {
        let (s, c) = (ph0 + dph * (bi * 64) as f64).sin_cos();
        let c0 = Complex32::new(c as f32, s as f32);
        for (v, t) in blk.iter_mut().zip(tab.iter()) {
            *v *= c0 * t;
        }
    }
}
