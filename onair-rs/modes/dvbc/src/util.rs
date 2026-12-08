// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by DVB-C and DVB-C2: a deterministic Gaussian noise source, an FFT wrapper, the level.

use onair_core::Complex32;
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
