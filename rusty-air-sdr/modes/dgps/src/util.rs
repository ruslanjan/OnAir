// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A small deterministic PRNG (SplitMix64) with Gaussian noise, for the test
//! signals and the tests.

use rusty_air_sdr_core::Complex32;

#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed ^ 0x9E37_79B9_7F4A_7C15)
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in [0, 1).
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn bit(&mut self) -> u8 {
        (self.next_u64() >> 63) as u8
    }
    /// A pair of independent standard normal values.
    pub fn gauss2(&mut self) -> (f32, f32) {
        let u = self.uni().max(1e-300);
        let v = self.uni();
        let r = (-2.0 * u.ln()).sqrt();
        let a = std::f64::consts::TAU * v;
        ((r * a.cos()) as f32, (r * a.sin()) as f32)
    }
    /// Adds complex white noise of total power `var` per sample.
    pub fn add_noise(&mut self, x: &mut [Complex32], var: f32) {
        let s = (var / 2.0).max(0.0).sqrt();
        for v in x {
            let (a, b) = self.gauss2();
            *v += Complex32::new(a * s, b * s);
        }
    }
}

/// Replaces non-finite samples by zero and clamps huge ones.
pub fn clean(x: Complex32) -> Complex32 {
    let f = |v: f32| {
        if v.is_finite() {
            v.clamp(-1e6, 1e6)
        } else {
            0.0
        }
    };
    Complex32::new(f(x.re), f(x.im))
}
