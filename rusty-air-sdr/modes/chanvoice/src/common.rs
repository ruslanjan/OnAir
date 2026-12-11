// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared helpers: a deterministic random generator, white noise, level helpers and small filters.

use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

/// xorshift64* generator: deterministic, the same on every platform.
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        let mut r = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x2545_F491_4F6C_DD1D);
        if r.0 == 0 {
            r.0 = 1;
        }
        r.next_u64();
        r
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [0, 1).
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0)
    }
    pub fn bit(&mut self) -> u8 {
        (self.next_u64() >> 33) as u8 & 1
    }
    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f32 {
        let u = self.uni().max(1e-300);
        let v = self.uni();
        ((-2.0 * u.ln()).sqrt() * (2.0 * PI * v).cos()) as f32
    }
}

/// Adds complex white Gaussian noise of total power `var` to `x`.
pub fn add_noise(rng: &mut Rng, x: &mut [Complex32], var: f32) {
    if var <= 0.0 || !var.is_finite() {
        return;
    }
    let s = (var / 2.0).sqrt();
    for v in x {
        *v += Complex32::new(rng.gauss() * s, rng.gauss() * s);
    }
}

/// An RBJ biquad in f64 (low-pass or high-pass).
#[derive(Clone, Copy, Debug, Default)]
pub struct Bq {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl Bq {
    pub fn new(high: bool, fc: f64, fs: f64, q: f64) -> Bq {
        let w = 2.0 * PI * fc / fs;
        let al = w.sin() / (2.0 * q);
        let c = w.cos();
        let a0 = 1.0 + al;
        let (b0, b1) = if high {
            ((1.0 + c) / 2.0 / a0, -(1.0 + c) / a0)
        } else {
            ((1.0 - c) / 2.0 / a0, (1.0 - c) / a0)
        };
        Bq {
            b0,
            b1,
            b2: b0,
            a1: -2.0 * c / a0,
            a2: (1.0 - al) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }
    #[inline]
    pub fn run(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        if !y.is_finite() {
            self.z1 = 0.0;
            self.z2 = 0.0;
            return 0.0;
        }
        y
    }
}

/// A 4th-order Butterworth low-pass on a complex signal.
#[derive(Clone, Copy, Debug, Default)]
pub struct CLp {
    i: [Bq; 2],
    q: [Bq; 2],
}

impl CLp {
    pub fn new(fc: f64, fs: f64) -> CLp {
        let a = Bq::new(false, fc, fs, 0.5412);
        let b = Bq::new(false, fc, fs, 1.3066);
        CLp {
            i: [a, b],
            q: [a, b],
        }
    }
    #[inline]
    pub fn run(&mut self, re: f64, im: f64) -> (f64, f64) {
        let (mut i, mut q) = (re, im);
        for k in 0..2 {
            i = self.i[k].run(i);
            q = self.q[k].run(q);
        }
        (i, q)
    }
}

/// Power in dB of a mean power value (floor -200).
pub fn db(p: f64) -> f64 {
    if p > 1e-20 && p.is_finite() {
        10.0 * p.log10()
    } else {
        -200.0
    }
}

/// Replaces non-finite samples by 0 and clamps huge ones.
#[inline]
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() {
        Complex32::new(x.re.clamp(-1e6, 1e6), x.im.clamp(-1e6, 1e6))
    } else {
        Complex32::new(0.0, 0.0)
    }
}

/// A NUL-terminated static name of the protocol crates as a plain `&str`.
pub fn cstr(s: &'static str) -> &'static str {
    s.trim_end_matches('\0')
}

/// The codec plug-in frame (12 bytes, id `ambe2`) of 72 AMBE+2 voice bits in
/// the NXDN / dPMR / DMR order: the bits are put in mbelib's code words
/// C0..C3 (`fr[4][24]`) and packed row by row, MSB first (as the C++
/// `NxdnAmbe::decode` and `packCodeWords`).
pub fn ambe72_plugin_frame(bits: &[u8; 72]) -> Vec<u8> {
    let mut fr = [0u8; 96];
    rusty_air_sdr_nxdn::msg::ambe_frame(bits, &mut fr);
    rusty_air_sdr_core::codec::pack_code_words(&fr)
}

/// A codec for the tests: 160 samples of silence per frame; it counts the frames and checks their size.
#[cfg(test)]
pub mod test_codec {
    use rusty_air_sdr_core::codec::{LocalCodecs, SpeechCodecs, SpeechDecoder, install_local};
    use std::sync::Arc;
    use std::sync::atomic::{AtomicU64, Ordering};

    struct Count(Arc<AtomicU64>, usize);
    impl SpeechDecoder for Count {
        fn sample_rate(&self) -> u32 {
            8000
        }
        fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
            assert_eq!(coded.len(), self.1);
            self.0.fetch_add(1, Ordering::Relaxed);
            vec![0; 160]
        }
    }
    struct Set(&'static str, usize, Arc<AtomicU64>);
    impl SpeechCodecs for Set {
        fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>> {
            (id == self.0).then(|| Box::new(Count(self.2.clone(), self.1)) as _)
        }
        fn available(&self, id: &str) -> bool {
            id == self.0
        }
    }

    /// Installs the codec `id` (frames of `size` bytes) for this thread; `n` counts the frames.
    pub fn install(id: &'static str, size: usize, n: Arc<AtomicU64>) -> LocalCodecs {
        install_local(Arc::new(Set(id, size, n)))
    }
}
