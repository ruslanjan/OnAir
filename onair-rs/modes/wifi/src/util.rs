// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: the error function (the Gaussian pulse of GFSK), a windowed-sinc low-pass,
//! hex text, levels, and the deterministic PRNG / noise and block feeder of the HaLow crate.

pub use onair_mode_halow::util::{Blocker, Rng, power_db};

use onair_core::Complex32;
use std::f64::consts::PI;

/// erf(x), absolute error below 1.2e-7 (Numerical Recipes' Chebyshev fit of erfc).
pub fn erf(x: f64) -> f64 {
    if !x.is_finite() {
        return if x.is_nan() { 0.0 } else { x.signum() };
    }
    let z = x.abs();
    let t = 1.0 / (1.0 + 0.5 * z);
    let r = t
        * (-z * z - 1.265_512_23
            + t * (1.000_023_68
                + t * (0.374_091_96
                    + t * (0.096_784_18
                        + t * (-0.186_288_06
                            + t * (0.278_868_07
                                + t * (-1.135_203_98
                                    + t * (1.488_515_87
                                        + t * (-0.822_152_23 + t * 0.170_872_77)))))))))
            .exp();
    if x >= 0.0 { 1.0 - r } else { r - 1.0 }
}

/// The frequency pulse of GFSK: a one-bit rectangle through a Gaussian filter of bandwidth-time product `bt`; `tau` in bits from the
/// middle of the bit.
pub fn gfsk_pulse(tau: f64, bt: f64) -> f64 {
    let sigma = 2f64.ln().sqrt() / (2.0 * PI * bt);
    let k = 1.0 / (2f64.sqrt() * sigma);
    0.5 * (erf((tau + 0.5) * k) - erf((tau - 0.5) * k))
}

/// Hamming-windowed sinc low-pass of `n` taps, cut-off `fc` (cycles per sample), unit gain at DC.
pub fn lowpass(n: usize, fc: f64) -> Vec<f32> {
    let n = n.max(1);
    let mut h = vec![0f64; n];
    let mut sum = 0.0;
    for (i, v) in h.iter_mut().enumerate() {
        let m = i as f64 - (n as f64 - 1.0) / 2.0;
        let s = if m == 0.0 {
            2.0 * fc
        } else {
            (2.0 * PI * fc * m).sin() / (PI * m)
        };
        let w = if n > 1 {
            0.54 - 0.46 * (2.0 * PI * i as f64 / (n as f64 - 1.0)).cos()
        } else {
            1.0
        };
        *v = s * w;
        sum += *v;
    }
    let sum = if sum.abs() < 1e-12 { 1.0 } else { sum };
    h.iter().map(|v| (v / sum) as f32).collect()
}

/// Fast complex white noise for the test signals: runs of a fixed table of Gaussian values (unit power per complex sample), started
/// at pseudo-random places (the C++ generators' NoiseSource).
pub struct Noise {
    table: std::sync::Arc<Vec<Complex32>>,
    state: u32,
    pos: usize,
    left: usize,
}

impl Noise {
    pub fn new(seed: u32) -> Self {
        static T: std::sync::OnceLock<std::sync::Arc<Vec<Complex32>>> = std::sync::OnceLock::new();
        let table = T
            .get_or_init(|| {
                let mut r = Rng::new(0x5EED);
                let s = std::f64::consts::FRAC_1_SQRT_2;
                std::sync::Arc::new(
                    (0..1 << 17)
                        .map(|_| Complex32::new((r.gauss() * s) as f32, (r.gauss() * s) as f32))
                        .collect(),
                )
            })
            .clone();
        Noise {
            table,
            state: seed.wrapping_mul(2_654_435_761).wrapping_add(0x9E37_79B9) | 1,
            pos: 0,
            left: 0,
        }
    }
    /// x += noise of power `power` per complex sample.
    pub fn add(&mut self, x: &mut [Complex32], power: f64) {
        if !(power > 0.0 && power.is_finite()) {
            return;
        }
        let s = power.sqrt() as f32;
        let n = self.table.len();
        let mut i = 0;
        while i < x.len() {
            if self.left == 0 {
                self.state ^= self.state << 13;
                self.state ^= self.state >> 17;
                self.state ^= self.state << 5;
                self.pos = self.state as usize & (n - 1);
                self.left = 4096;
            }
            let run = (x.len() - i).min(self.left).min(n - self.pos);
            for (v, t) in x[i..i + run]
                .iter_mut()
                .zip(&self.table[self.pos..self.pos + run])
            {
                *v += t * s;
            }
            i += run;
            self.pos = (self.pos + run) % n;
            self.left -= run;
        }
    }
}

/// "01 02 AB", at most `max` bytes ("..." after).
pub fn hex_spaced(p: &[u8], max: usize) -> String {
    let m = p.len().min(max);
    let mut s = String::with_capacity(m * 3 + 4);
    for (i, b) in p[..m].iter().enumerate() {
        if i > 0 {
            s.push(' ');
        }
        s.push_str(&format!("{b:02X}"));
    }
    if m < p.len() {
        s.push_str(" ...");
    }
    s
}

/// "0102AB" (upper case, no spaces).
pub fn hex(p: &[u8]) -> String {
    p.iter().map(|b| format!("{b:02X}")).collect()
}

/// Mean power of complex samples as dB (full scale 0), -200 for none.
pub fn db(p: f64) -> f32 {
    (10.0 * (p.max(0.0) + 1e-20).log10()) as f32
}

/// A sample with non-finite parts replaced by zero.
#[inline]
pub fn finite(v: Complex32) -> Complex32 {
    if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e30 && v.im.abs() < 1e30 {
        v
    } else {
        Complex32::new(0.0, 0.0)
    }
}

/// Little-endian 16 bits.
pub fn le16(p: &[u8]) -> u32 {
    u32::from(p[0]) | u32::from(p[1]) << 8
}

/// Little-endian 32 bits.
pub fn le32(p: &[u8]) -> u32 {
    u32::from(p[0]) | u32::from(p[1]) << 8 | u32::from(p[2]) << 16 | u32::from(p[3]) << 24
}

/// CRC-32 (IEEE 802.3, reflected, init and final xor 0xFFFFFFFF): the Wi-Fi FCS.
pub fn crc32(p: &[u8]) -> u32 {
    static T: std::sync::OnceLock<[u32; 256]> = std::sync::OnceLock::new();
    let t = T.get_or_init(|| {
        let mut t = [0u32; 256];
        for (i, v) in t.iter_mut().enumerate() {
            let mut c = i as u32;
            for _ in 0..8 {
                c = if c & 1 != 0 {
                    0xEDB8_8320 ^ (c >> 1)
                } else {
                    c >> 1
                };
            }
            *v = c;
        }
        t
    });
    let mut c = 0xFFFF_FFFFu32;
    for &b in p {
        c = t[((c ^ u32::from(b)) & 0xFF) as usize] ^ (c >> 8);
    }
    !c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn erf_and_crc() {
        assert!((erf(0.5) - 0.520_499_877_8).abs() < 2e-7);
        assert!((erf(-1.3) + 0.934_007_945).abs() < 2e-7);
        assert_eq!(erf(f64::NAN), 0.0);
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        let h = lowpass(27, 0.16);
        assert!((h.iter().sum::<f32>() - 1.0).abs() < 1e-5);
        assert!((gfsk_pulse(0.0, 0.5) - 0.94).abs() < 0.01);
    }
}
