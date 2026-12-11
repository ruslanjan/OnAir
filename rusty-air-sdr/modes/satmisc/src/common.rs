// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: a deterministic random source for the test signals,
//! a forward FFT that keeps its plan, and input cleaning.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// xorshift64* with Box-Muller Gaussians: the same test signal on every platform.
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        let mut z = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        Rng((z ^ (z >> 31)) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in (0, 1).
    pub fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) * (1.0 / 9_007_199_254_740_992.0)
    }
    pub fn bit(&mut self) -> bool {
        self.next_u64() >> 63 == 1
    }
    /// A complex Gaussian with variance `sigma^2` per real dimension.
    pub fn cgauss(&mut self, sigma: f64) -> Complex32 {
        let r = (-2.0 * self.uniform().ln()).sqrt() * sigma;
        let a = 2.0 * std::f64::consts::PI * self.uniform();
        Complex32::new((r * a.cos()) as f32, (r * a.sin()) as f32)
    }
    pub fn gauss(&mut self) -> f64 {
        let r = (-2.0 * self.uniform().ln()).sqrt();
        r * (2.0 * std::f64::consts::PI * self.uniform()).cos()
    }
}

/// A forward FFT of one size with its plan and scratch.
pub struct FwdFft {
    fft: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
}

impl FwdFft {
    pub fn new(n: usize) -> FwdFft {
        let fft = FftPlanner::new().plan_fft_forward(n.max(1));
        let scratch = vec![Complex32::new(0.0, 0.0); fft.get_inplace_scratch_len()];
        FwdFft { fft, scratch }
    }
    /// In place; `x` must have `len()` samples (other lengths are left alone).
    pub fn run(&mut self, x: &mut [Complex32]) {
        if x.len() == self.fft.len() {
            self.fft.process_with_scratch(x, &mut self.scratch);
        }
    }
}

impl std::fmt::Debug for FwdFft {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "FwdFft({})", self.fft.len())
    }
}

/// The sample, or zero when it is not finite.
#[inline]
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() {
        x
    } else {
        Complex32::new(0.0, 0.0)
    }
}

/// Hann window of `n` points.
pub fn hann(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| {
            (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / n.max(1) as f64).cos()) as f32
        })
        .collect()
}

/// A float parameter value: finite and in range, or an error.
pub fn parse_f64(key: &str, v: &str, min: f64, max: f64) -> rusty_air_sdr_core::Result<f64> {
    match v.trim().parse::<f64>() {
        Ok(x) if x.is_finite() && x >= min && x <= max => Ok(x),
        _ => Err(rusty_air_sdr_core::Error::Format(format!(
            "{key}: \"{v}\" is not a number in {min} ..= {max}"
        ))),
    }
}

/// 10 log10, floored.
pub fn db(p: f64) -> f64 {
    10.0 * p.max(1e-30).log10()
}
