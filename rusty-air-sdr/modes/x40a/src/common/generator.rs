// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator helpers: the random source, the looped and function generators and the FM modulator.

use super::*;

/// Deterministic random numbers for the test signals (xorshift64*).
#[derive(Clone)]
pub struct Rng(pub(super) u64, pub(super) Option<f64>);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1, None)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn bit(&mut self) -> u8 {
        (self.next_u64() >> 63) as u8
    }
    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.1.take() {
            return v;
        }
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let (s, c) = (2.0 * PI * u2).sin_cos();
        self.1 = Some(r * s);
        r * c
    }
    /// Complex Gaussian noise of the given sigma per quadrature.
    pub fn cnoise(&mut self, sigma: f64) -> C32 {
        C32::new((sigma * self.gauss()) as f32, (sigma * self.gauss()) as f32)
    }
}

/// A generator that plays a precomputed loop of samples (with fresh noise each pass).
pub struct LoopGen {
    pub id: ModeId,
    pub buf: Vec<C32>,
    pub pos: usize,
    pub noise: f64,
    pub rng: Rng,
}

impl LoopGen {
    pub fn new(id: ModeId, buf: Vec<C32>, noise_sigma: f64, seed: u64) -> Self {
        LoopGen {
            id,
            buf,
            pos: 0,
            noise: noise_sigma,
            rng: Rng::new(seed),
        }
    }
}

impl rusty_air_sdr_core::Generator for LoopGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [C32]) {
        if self.buf.is_empty() {
            out.iter_mut().for_each(|v| *v = C32::default());
            return;
        }
        for v in out.iter_mut() {
            let mut s = self.buf[self.pos];
            if self.noise > 0.0 {
                s += self.rng.cnoise(self.noise);
            }
            *v = s;
            self.pos += 1;
            if self.pos >= self.buf.len() {
                self.pos = 0;
            }
        }
    }
}

/// A generator built from a sample function of time (stateful closure).
pub struct FnGen<F: FnMut() -> C32 + Send> {
    pub id: ModeId,
    pub f: F,
}

impl<F: FnMut() -> C32 + Send> rusty_air_sdr_core::Generator for FnGen<F> {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [C32]) {
        for v in out.iter_mut() {
            *v = (self.f)();
        }
    }
}

/// Phase-continuous FM modulator: integrate a frequency (Hz) per sample.
#[derive(Clone, Default)]
pub struct FmMod {
    pub ph: f64,
}

impl FmMod {
    pub fn step(&mut self, hz: f64, fs: f64) -> C32 {
        self.ph += 2.0 * PI * hz / fs;
        if self.ph > PI {
            self.ph -= 2.0 * PI;
        } else if self.ph < -PI {
            self.ph += 2.0 * PI;
        }
        C32::new(self.ph.cos() as f32, self.ph.sin() as f32)
    }
}
