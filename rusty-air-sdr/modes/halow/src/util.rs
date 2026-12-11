// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: a deterministic PRNG and white noise for the test signals, hex text,
//! little-endian reads, and a block feeder that makes a receiver's output independent of how its input was cut.

use rusty_air_sdr_core::Complex32;

/// xorshift64* PRNG (deterministic test signals).
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn next_u32(&mut self) -> u32 {
        (self.next_u64() >> 32) as u32
    }
    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f64 {
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }
    /// Adds complex white noise of total power `power` (per complex sample) to `x`.
    pub fn add_noise(&mut self, x: &mut [Complex32], power: f64) {
        if power <= 0.0 || !power.is_finite() {
            return;
        }
        let s = (power / 2.0).sqrt();
        for v in x {
            v.re += (s * self.gauss()) as f32;
            v.im += (s * self.gauss()) as f32;
        }
    }
}

/// "0A 1B 2C".
pub fn hex(p: &[u8]) -> String {
    let mut s = String::with_capacity(p.len() * 3);
    for (i, b) in p.iter().enumerate() {
        if i > 0 {
            s.push(' ');
        }
        s.push_str(&format!("{b:02X}"));
    }
    s
}

/// "0a1b2c".
pub fn hex_compact(p: &[u8]) -> String {
    p.iter().map(|b| format!("{b:02x}")).collect()
}

pub fn le16(p: &[u8]) -> u16 {
    u16::from(p[0]) | u16::from(p[1]) << 8
}
pub fn le32(p: &[u8]) -> u32 {
    u32::from(p[0]) | u32::from(p[1]) << 8 | u32::from(p[2]) << 16 | u32::from(p[3]) << 24
}
pub fn le64(p: &[u8]) -> u64 {
    u64::from(le32(p)) | u64::from(le32(&p[4..])) << 32
}

/// Collects input into fixed blocks, so a receiver sees the same blocks whatever the caller's cut.
#[derive(Default)]
pub struct Blocker {
    pend: Vec<Complex32>,
}

impl Blocker {
    /// Calls `f` for every whole block of `size` samples in the pending input plus `x`. Non-finite samples become 0.
    pub fn feed(&mut self, x: &[Complex32], size: usize, mut f: impl FnMut(&[Complex32])) {
        let size = size.max(1);
        for v in x {
            let v = if v.re.is_finite() && v.im.is_finite() {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            };
            self.pend.push(v);
            if self.pend.len() == size {
                f(&self.pend);
                self.pend.clear();
            }
        }
    }
    pub fn clear(&mut self) {
        self.pend.clear();
    }
}

/// Mean power of a block, dB (-200 for silence).
pub fn power_db(x: &[Complex32]) -> f32 {
    if x.is_empty() {
        return -200.0;
    }
    let p: f64 = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
    (10.0 * (p + 1e-20).log10()) as f32
}
