// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the layers: bits one per byte, the CRCs, the baseband scrambler of A/322 5.2.3, the
//! deterministic noise of the tests and the generator, and complex helpers.

use onair_core::Complex32;
use std::sync::OnceLock;

pub type C32 = Complex32;

pub const fn c32(re: f32, im: f32) -> C32 {
    Complex32::new(re, im)
}

/// MSB first, one bit per byte.
pub fn bytes_to_bits(b: &[u8]) -> Vec<u8> {
    let mut v = Vec::with_capacity(b.len() * 8);
    for &x in b {
        for k in (0..8).rev() {
            v.push((x >> k) & 1);
        }
    }
    v
}

/// The reverse (a trailing partial byte is dropped).
pub fn bits_to_bytes(bits: &[u8]) -> Vec<u8> {
    bits.chunks_exact(8)
        .map(|c| c.iter().fold(0u8, |a, &b| (a << 1) | (b & 1)))
        .collect()
}

/// Writes fields MSB first, one bit per byte.
#[derive(Default)]
pub struct BitWriter {
    pub b: Vec<u8>,
}

impl BitWriter {
    pub fn put(&mut self, value: u64, n: usize) {
        for i in (0..n).rev() {
            self.b.push(((value >> i) & 1) as u8);
        }
    }
}

/// Reads fields MSB first from bits one per byte; past the end it reads zeros (callers check the length first).
pub struct BitReader<'a> {
    pub b: &'a [u8],
    pub pos: usize,
}

impl<'a> BitReader<'a> {
    pub fn new(b: &'a [u8]) -> Self {
        BitReader { b, pos: 0 }
    }
    pub fn get(&mut self, n: usize) -> u32 {
        let mut v = 0u32;
        for _ in 0..n {
            v = (v << 1) | self.b.get(self.pos).copied().unwrap_or(0) as u32;
            self.pos += 1;
        }
        v
    }
}

/// CRC-32 of A/322 6.1.2.2 (x^32 + x^26 + ... as written there: register initialised to ones, no final inversion),
/// over bits one per byte.
pub fn l1_crc32(bits: &[u8]) -> u32 {
    let mut reg = 0xFFFF_FFFFu32;
    let poly = (1u32 << 21) | (1 << 16) | (1 << 11) | 1;
    for &b in bits {
        let fb = ((reg >> 31) & 1) ^ (b as u32 & 1);
        reg <<= 1;
        if fb != 0 {
            reg ^= poly;
        }
    }
    reg
}

/// CRC-32 of IEEE 802.3 / gzip.
pub fn crc32_ieee(d: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in d {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

fn scramble_table() -> &'static [u8] {
    // 64800 bits are the longest use (a FEC block); longer requests repeat the generator below.
    static T: OnceLock<Vec<u8>> = OnceLock::new();
    T.get_or_init(|| make_scramble(1 << 20))
}

fn make_scramble(n: usize) -> Vec<u8> {
    // A/322 Figure 5.6: a 16 stage register of the Galois kind, G(x) = 1 + X + X^3 + X^6 + X^7 + X^11 + X^12 + X^13 +
    // X^16, loaded with 0xF180 (X1 .. X16 = 0000 0001 1000 1111). One shift per byte; the byte is D7 .. D0 = X14, X13,
    // X12, X11, X7, X4, X3, X1, sent MSB first (the first bytes are 0xC0 0x6D 0x3F, as in the standard's text).
    let mut out = vec![0u8; n];
    let mut x = [0u8; 17];
    for (i, xi) in x.iter_mut().enumerate().skip(1) {
        *xi = ((0x018Fu32 >> (16 - i)) & 1) as u8;
    }
    const D: [usize; 8] = [14, 13, 12, 11, 7, 4, 3, 1];
    for (i, o) in out.iter_mut().enumerate() {
        *o = x[D[i & 7]];
        if i & 7 != 7 {
            continue;
        }
        let fb = x[16];
        for k in (2..=16).rev() {
            let t = matches!(k, 2 | 4 | 7 | 8 | 12 | 13 | 14);
            x[k] = x[k - 1] ^ if t { fb } else { 0 };
        }
        x[1] = fb;
    }
    out
}

/// The scrambling sequence of A/322 5.2.3 (baseband packets, L1 signalling, dummy cells), `n` bits.
pub fn bb_scramble_sequence(n: usize) -> Vec<u8> {
    let t = scramble_table();
    if n <= t.len() {
        t[..n].to_vec()
    } else {
        make_scramble(n)
    }
}

/// Scrambles (or descrambles) bits one per byte in place.
pub fn bb_scramble(bits: &mut [u8]) {
    let t = scramble_table();
    if bits.len() <= t.len() {
        for (b, s) in bits.iter_mut().zip(t) {
            *b ^= s;
        }
    } else {
        let s = make_scramble(bits.len());
        for (b, s) in bits.iter_mut().zip(&s) {
            *b ^= s;
        }
    }
}

/// Deterministic Gaussian noise (xorshift64* and Box-Muller) for the generator and the tests.
#[derive(Clone)]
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
    pub fn next_u64(&mut self) -> u64 {
        self.s ^= self.s >> 12;
        self.s ^= self.s << 25;
        self.s ^= self.s >> 27;
        self.s.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in (0, 1].
    pub fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 1.0) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f32 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let r = (-2.0 * self.uniform().ln()).sqrt();
        let t = 2.0 * std::f64::consts::PI * self.uniform();
        self.spare = Some((r * t.sin()) as f32);
        (r * t.cos()) as f32
    }
}

/// e^(j ph)
pub fn expj(ph: f64) -> C32 {
    c32(ph.cos() as f32, ph.sin() as f32)
}

/// `x * e^(-j 2 pi f (i + start) / rate)` in place.
pub fn derotate(x: &mut [C32], f: f64, rate: f64, start: f64) {
    if f == 0.0 || x.is_empty() {
        return;
    }
    let w = -2.0 * std::f64::consts::PI * f / rate;
    let mut i0 = 0usize;
    while i0 < x.len() {
        let e = (i0 + 256).min(x.len());
        let mut rot = expj((w * (start + i0 as f64)).rem_euclid(2.0 * std::f64::consts::PI));
        let step = expj(w);
        for v in &mut x[i0..e] {
            *v *= rot;
            rot *= step;
        }
        i0 = e;
    }
}

/// Big endian helpers.
pub fn be16(d: &[u8], i: usize) -> u32 {
    ((d[i] as u32) << 8) | d[i + 1] as u32
}
pub fn be32(d: &[u8], i: usize) -> u32 {
    ((d[i] as u32) << 24) | ((d[i + 1] as u32) << 16) | ((d[i + 2] as u32) << 8) | d[i + 3] as u32
}
pub fn put16(v: &mut Vec<u8>, x: u32) {
    v.extend_from_slice(&[(x >> 8) as u8, x as u8]);
}
pub fn put32(v: &mut Vec<u8>, x: u32) {
    v.extend_from_slice(&x.to_be_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scrambler_first_bytes() {
        let s = bits_to_bytes(&bb_scramble_sequence(24));
        assert_eq!(s, vec![0xC0, 0x6D, 0x3F]);
    }

    #[test]
    fn crc32_check_value() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
    }
}
