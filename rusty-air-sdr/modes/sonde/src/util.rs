// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: a deterministic noise source and input clean-up.

use rusty_air_sdr_core::Complex32;

/// Deterministic Gaussian noise (xorshift64* and Box-Muller), for the generators and the tests.
#[derive(Clone)]
pub struct Noise {
    s: u64,
    spare: Option<f64>,
}

impl Noise {
    pub fn new(seed: u64) -> Noise {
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
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform();
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let a = 2.0 * std::f64::consts::PI * u2;
        self.spare = Some(r * a.sin());
        r * a.cos()
    }
    /// Add complex noise of total variance `var` per sample.
    pub fn add(&mut self, out: &mut [Complex32], var: f64) {
        if !(var > 0.0) {
            return;
        }
        let s = (var / 2.0).sqrt();
        for x in out.iter_mut() {
            x.re += (s * self.gauss()) as f32;
            x.im += (s * self.gauss()) as f32;
        }
    }
}

/// A finite, not absurdly large copy of a sample (NaN and infinity become 0).
#[inline]
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e12 && x.im.abs() < 1e12 {
        x
    } else {
        Complex32::new(0.0, 0.0)
    }
}

/// Feed `iq` to `f` in pieces of at most `n` samples.
pub fn chunks<F: FnMut(&[Complex32])>(iq: &[Complex32], n: usize, mut f: F) {
    for c in iq.chunks(n.max(1)) {
        f(c);
    }
}
