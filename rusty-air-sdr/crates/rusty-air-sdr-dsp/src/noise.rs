// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Helpers: a deterministic noise source for the generator and the tests, and input cleaning.

use rusty_air_sdr_core::Complex32;

/// xorshift64 with Box-Muller: deterministic.
#[derive(Clone, Debug)]
pub struct Rng {
    s: u64,
    spare: Option<f64>,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        let mut s = 0x9E37_79B9_7F4A_7C15u64 ^ seed.wrapping_mul(0xD1B5_4A32_D192_ED03);
        if s == 0 {
            s = 1;
        }
        Rng { s, spare: None }
    }
    pub fn next_u64(&mut self) -> u64 {
        self.s ^= self.s << 13;
        self.s ^= self.s >> 7;
        self.s ^= self.s << 17;
        self.s
    }
    /// Uniform in (0, 1).
    pub fn uni(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / 9_007_199_254_740_992.0
    }
    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u = self.uni();
        let v = self.uni();
        let r = (-2.0 * u.ln()).sqrt();
        let a = 2.0 * std::f64::consts::PI * v;
        self.spare = Some(r * a.sin());
        r * a.cos()
    }
}

/// Fast white Gaussian noise: runs of 4096 values from random places in a table of normal values
/// (as the C++ `NoiseSource`). Each part has unit variance before `sigma`.
#[derive(Clone, Debug)]
pub struct NoiseSource {
    table: Vec<Complex32>,
    rng: Rng,
    pos: usize,
    left: usize,
}

const TABLE: usize = 1 << 16;

impl NoiseSource {
    pub fn new(seed: u64) -> NoiseSource {
        let mut r = Rng::new(seed ^ 0x5151);
        let table = (0..TABLE)
            .map(|_| Complex32::new(r.gauss() as f32, r.gauss() as f32))
            .collect();
        NoiseSource {
            table,
            rng: Rng::new(seed),
            pos: 0,
            left: 0,
        }
    }

    /// `v[i] += sigma * noise` (sigma per real part).
    pub fn add(&mut self, v: &mut [Complex32], sigma: f32) {
        let mut i = 0;
        while i < v.len() {
            if self.left == 0 {
                self.pos = (self.rng.next_u64() as usize) & (TABLE - 1);
                self.left = 4096;
            }
            let run = (v.len() - i).min(self.left).min(TABLE - self.pos);
            for (d, s) in v[i..i + run]
                .iter_mut()
                .zip(&self.table[self.pos..self.pos + run])
            {
                *d += *s * sigma;
            }
            i += run;
            self.pos += run;
            self.left -= run;
            if self.pos >= TABLE {
                self.pos = 0;
            }
        }
    }
}

/// A sample with NaN, infinity or an absurd value replaced by 0.
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e15 && x.im.abs() < 1e15 {
        x
    } else {
        Complex32::new(0.0, 0.0)
    }
}
