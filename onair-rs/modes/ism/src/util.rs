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

/// The error function (Abramowitz and Stegun 7.1.26, error under 1.5e-7).
pub fn erf(x: f64) -> f64 {
    let s = if x < 0.0 { -1.0 } else { 1.0 };
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let y = 1.0
        - (((((1.061_405_429 * t - 1.453_152_027) * t) + 1.421_413_741) * t - 0.284_496_736) * t
            + 0.254_829_592)
            * t
            * (-x * x).exp();
    s * y
}

/// The frequency pulse of GFSK: a one-symbol rectangle through a Gaussian filter of bandwidth-time `bt`, at `tau` symbols from
/// its centre.
pub fn gfsk_pulse(tau: f64, bt: f64) -> f64 {
    let sigma = 2f64.ln().sqrt() / (2.0 * std::f64::consts::PI * bt);
    let k = 1.0 / (2f64.sqrt() * sigma);
    0.5 * (erf((tau + 0.5) * k) - erf((tau - 0.5) * k))
}

/// Windowed-sinc low-pass taps (Hamming), cutoff `fc` as a fraction of the rate, unit DC gain.
pub fn lowpass(n: usize, fc: f64) -> Vec<f32> {
    let n = n.max(1);
    let mut t: Vec<f64> = (0..n)
        .map(|i| {
            let x = i as f64 - (n - 1) as f64 / 2.0;
            let s = if x == 0.0 {
                2.0 * fc
            } else {
                (2.0 * std::f64::consts::PI * fc * x).sin() / (std::f64::consts::PI * x)
            };
            let w = if n > 1 {
                0.54 - 0.46 * (2.0 * std::f64::consts::PI * i as f64 / (n - 1) as f64).cos()
            } else {
                1.0
            };
            s * w
        })
        .collect();
    let sum: f64 = t.iter().sum();
    if sum.abs() > 1e-12 {
        for v in t.iter_mut() {
            *v /= sum;
        }
    }
    t.into_iter().map(|v| v as f32).collect()
}

/// A mixer and decimating FIR: shifts the input by `-shift_hz` and keeps every `dec`-th filtered sample. Works on any block
/// size with the same output.
#[derive(Clone, Debug)]
pub struct Ddc {
    taps: Vec<f32>,
    dec: usize,
    w: f64,
    ph: f64,
    hist: Vec<Complex32>,
    hpos: usize,
    count: usize,
}

impl Ddc {
    pub fn new(rate: f64, shift_hz: f64, dec: usize, taps: Vec<f32>) -> Ddc {
        let n = taps.len().max(1);
        Ddc {
            taps,
            dec: dec.max(1),
            w: -2.0 * std::f64::consts::PI * shift_hz / rate,
            ph: 0.0,
            hist: vec![Complex32::default(); 2 * n],
            hpos: 0,
            count: 0,
        }
    }
    /// Feed `x`; the decimated outputs are appended to `out`.
    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        let n = self.taps.len();
        for &v in x {
            let v = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Complex32::default()
            };
            let m = v * Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            self.ph += self.w;
            if self.ph > std::f64::consts::PI {
                self.ph -= 2.0 * std::f64::consts::PI;
            } else if self.ph < -std::f64::consts::PI {
                self.ph += 2.0 * std::f64::consts::PI;
            }
            // a doubled ring so the last n samples are contiguous
            self.hist[self.hpos] = m;
            self.hist[self.hpos + n] = m;
            self.hpos = (self.hpos + 1) % n;
            self.count += 1;
            if self.count >= self.dec {
                self.count = 0;
                let w = &self.hist[self.hpos..self.hpos + n];
                let (mut re, mut im) = (0f32, 0f32);
                for (t, s) in self.taps.iter().zip(w) {
                    re += t * s.re;
                    im += t * s.im;
                }
                out.push(Complex32::new(re, im));
            }
        }
    }
}
