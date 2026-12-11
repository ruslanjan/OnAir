// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by DVB-C and DVB-C2: a deterministic Gaussian noise source, an FFT wrapper, the level.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft as RFft, FftPlanner};
use std::sync::Arc;

/// Deterministic Gaussian noise (xorshift64* and Box-Muller).
pub struct Noise {
    s: u64,
    spare: Option<f32>,
}

impl Noise {
    pub fn new(seed: u64) -> Self {
        Noise {
            s: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            spare: None,
        }
    }
    pub fn uniform(&mut self) -> f64 {
        self.s ^= self.s >> 12;
        self.s ^= self.s << 25;
        self.s ^= self.s >> 27;
        let v = self.s.wrapping_mul(0x2545_F491_4F6C_DD1D);
        ((v >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f32 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform();
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let a = 2.0 * std::f64::consts::PI * u2;
        self.spare = Some((r * a.sin()) as f32);
        (r * a.cos()) as f32
    }
    pub fn complex(&mut self, sigma: f32) -> Complex32 {
        Complex32::new(sigma * self.gauss(), sigma * self.gauss())
    }
}

/// A forward / inverse FFT of one size (unnormalised).
pub struct Fft {
    fwd: Arc<dyn RFft<f32>>,
    inv: Arc<dyn RFft<f32>>,
    scratch: Vec<Complex32>,
}

impl Fft {
    pub fn new(n: usize) -> Self {
        let mut p = FftPlanner::new();
        let fwd = p.plan_fft_forward(n);
        let inv = p.plan_fft_inverse(n);
        let len = fwd
            .get_inplace_scratch_len()
            .max(inv.get_inplace_scratch_len());
        Fft {
            fwd,
            inv,
            scratch: vec![Complex32::new(0.0, 0.0); len],
        }
    }
    pub fn forward(&mut self, x: &mut [Complex32]) {
        if x.len() == self.fwd.len() {
            self.fwd.process_with_scratch(x, &mut self.scratch);
        }
    }
    pub fn inverse(&mut self, x: &mut [Complex32]) {
        if x.len() == self.inv.len() {
            self.inv.process_with_scratch(x, &mut self.scratch);
        }
    }
}

/// Finite and not huge, else zero.
#[inline]
pub fn clean(v: Complex32) -> Complex32 {
    if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e9 && v.im.abs() < 1e9 {
        v
    } else {
        Complex32::new(0.0, 0.0)
    }
}

/// Mean power in dB (of the finite samples).
pub fn level_db(x: &[Complex32]) -> f32 {
    if x.is_empty() {
        return -120.0;
    }
    let p: f64 = x.iter().map(|v| clean(*v).norm_sqr() as f64).sum::<f64>() / x.len() as f64;
    (10.0 * p.max(1e-12).log10()) as f32
}

/// A windowed-sinc interpolator for a small rate change (a clock offset): `step` input samples per output sample.
pub struct FracResampler {
    step: f64,
    t: f64,
    hist: Vec<Complex32>,
    taps: Vec<f32>,
}

const FR_TAPS: usize = 48;
const FR_PHASES: usize = 1024;

impl FracResampler {
    pub fn new(step: f64) -> Self {
        let mut taps = vec![0f32; FR_TAPS * FR_PHASES];
        let beta = 6.0;
        let i0 = |x: f64| {
            let (mut s, mut t) = (1.0, 1.0);
            for k in 1..40 {
                t *= x * x / 4.0 / (k * k) as f64;
                s += t;
            }
            s
        };
        for p in 0..FR_PHASES {
            let frac = p as f64 / FR_PHASES as f64;
            let mut sum = 0.0;
            for j in 0..FR_TAPS {
                // tap j multiplies input sample (base + j - (FR_TAPS/2 - 1)); the output sits at base + frac
                let x = j as f64 - (FR_TAPS / 2 - 1) as f64 - frac;
                let sinc = if x.abs() < 1e-12 {
                    1.0
                } else {
                    (std::f64::consts::PI * x).sin() / (std::f64::consts::PI * x)
                };
                let r = x / (FR_TAPS / 2) as f64;
                let w = if r.abs() >= 1.0 {
                    0.0
                } else {
                    i0(beta * (1.0 - r * r).sqrt()) / i0(beta)
                };
                taps[p * FR_TAPS + j] = (sinc * w) as f32;
                sum += sinc * w;
            }
            for j in 0..FR_TAPS {
                taps[p * FR_TAPS + j] /= sum as f32;
            }
        }
        FracResampler {
            step: if step.is_finite() && step > 0.5 && step < 2.0 {
                step
            } else {
                1.0
            },
            t: (FR_TAPS / 2) as f64,
            hist: vec![Complex32::new(0.0, 0.0); FR_TAPS],
            taps,
        }
    }

    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        self.hist.extend_from_slice(x);
        while self.t + (FR_TAPS / 2) as f64 + 1.0 < self.hist.len() as f64 {
            let base = self.t.floor();
            let p = (((self.t - base) * FR_PHASES as f64) as usize).min(FR_PHASES - 1);
            let s0 = base as usize + 1 - FR_TAPS / 2;
            let h = &self.taps[p * FR_TAPS..(p + 1) * FR_TAPS];
            let mut acc = Complex32::new(0.0, 0.0);
            for (a, b) in h.iter().zip(&self.hist[s0..s0 + FR_TAPS]) {
                acc += b * *a;
            }
            out.push(acc);
            self.t += self.step;
        }
        let drop = (self.t.floor() as usize).saturating_sub(FR_TAPS);
        if drop > 4096 {
            self.hist.drain(..drop);
            self.t -= drop as f64;
        }
    }
}
