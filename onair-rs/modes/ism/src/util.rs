// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Small helpers shared by the modes of this crate: a deterministic random generator for the test signals and a few
//! bit-vector builders.

use onair_core::Complex32;

/// SplitMix64: deterministic, seedable, no dependencies.
#[derive(Clone, Debug)]
pub struct Rng {
    s: u64,
    spare: Option<f64>,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng {
            s: seed,
            spare: None,
        }
    }
    pub fn next_u64(&mut self) -> u64 {
        self.s = self.s.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.s;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let a = 2.0 * std::f64::consts::PI * u2;
        self.spare = Some(r * a.sin());
        r * a.cos()
    }
    /// Complex white noise with `sigma` per component.
    pub fn noise(&mut self, sigma: f64) -> Complex32 {
        Complex32::new((self.gauss() * sigma) as f32, (self.gauss() * sigma) as f32)
    }
}

/// A list of bits (0 / 1), MSB first from bytes.
pub type Bitv = Vec<u8>;

pub fn put(v: &mut Bitv, b: &[u8], nbits: usize) {
    for i in 0..nbits {
        v.push((b[i >> 3] >> (7 - (i & 7))) & 1);
    }
}

pub fn put_bytes(v: &mut Bitv, b: &[u8]) {
    put(v, b, b.len() * 8);
}

/// "0101 0011": the 0 and 1 characters, other characters ignored.
pub fn put_str(v: &mut Bitv, s: &str) {
    v.extend(
        s.bytes()
            .filter(|c| *c == b'0' || *c == b'1')
            .map(|c| c - b'0'),
    );
}

/// Bits to bytes, MSB first; the last byte padded with zeros.
pub fn pack(bits: &[u8]) -> Vec<u8> {
    let mut o = vec![0u8; bits.len().div_ceil(8)];
    for (i, &b) in bits.iter().enumerate() {
        if b != 0 {
            o[i >> 3] |= 0x80 >> (i & 7);
        }
    }
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rng_is_deterministic_and_normal() {
        let mut a = Rng::new(7);
        let mut b = Rng::new(7);
        let mut s2 = 0.0;
        for _ in 0..20000 {
            let x = a.gauss();
            assert_eq!(x, b.gauss());
            s2 += x * x;
        }
        let var = s2 / 20000.0;
        assert!((var - 1.0).abs() < 0.05, "{var}");
        let mut v = Vec::new();
        put_str(&mut v, "1010 0001");
        assert_eq!(pack(&v), vec![0xA1]);
    }
}
