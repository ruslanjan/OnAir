// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Helpers shared by the modes of this crate: a deterministic random source (test signals and test noise), white noise and hex text.

use rusty_air_sdr_core::Complex32;

/// Xorshift64* random source: deterministic, the same on every platform.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    /// A source from a seed (any value, 0 included).
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    /// The next 64 random bits.
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [0, 1).
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f64 {
        let u = self.uni().max(1e-300);
        let v = self.uni();
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
    /// Adds complex white noise of total power `power` per sample.
    pub fn add_noise(&mut self, x: &mut [Complex32], power: f64) {
        if !(power.is_finite() && power > 0.0) {
            return;
        }
        let s = (power / 2.0).sqrt();
        for v in x {
            *v += Complex32::new((self.gauss() * s) as f32, (self.gauss() * s) as f32);
        }
    }
}

/// The noise power per sample at `rate` that gives `snr_db` for a carrier of power `sig_power` measured in a band of `band_hz`.
pub fn noise_power(sig_power: f64, snr_db: f64, rate: f64, band_hz: f64) -> f64 {
    if !(snr_db.is_finite() && rate > 0.0 && band_hz > 0.0) {
        return 0.0;
    }
    sig_power / 10f64.powf(snr_db / 10.0) * rate / band_hz
}

/// Bytes as upper-case hex, space separated.
pub fn hex(d: &[u8]) -> String {
    let mut s = String::with_capacity(d.len() * 3);
    for (i, b) in d.iter().enumerate() {
        if i > 0 {
            s.push(' ');
        }
        s.push_str(&format!("{b:02X}"));
    }
    s
}

/// Bytes as printable ASCII, '.' for the others.
pub fn ascii(d: &[u8]) -> String {
    d.iter()
        .map(|&b| {
            if (0x20..0x7F).contains(&b) {
                b as char
            } else {
                '.'
            }
        })
        .collect()
}

/// The sample with NaN / infinite / huge parts replaced by 0.
#[inline]
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e4 && x.im.abs() < 1e4 {
        x
    } else {
        Complex32::default()
    }
}

/// Level in dB of a mean power (floor -200 dB).
pub fn db(p: f64) -> f32 {
    if p.is_finite() && p > 1e-20 {
        (10.0 * p.log10()) as f32
    } else {
        -200.0
    }
}
