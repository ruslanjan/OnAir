// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: deterministic noise, a double-precision biquad, level in dB,
//! and the test driver that runs a generator through a receiver.

use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

/// SplitMix64 with Box-Muller: deterministic white noise for the generators and the tests.
#[derive(Clone, Debug)]
pub struct Rng {
    s: u64,
    spare: Option<f64>,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng {
            s: seed ^ 0x9E37_79B9_7F4A_7C15,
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
    pub fn next_u32(&mut self) -> u32 {
        (self.next_u64() >> 32) as u32
    }
    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        self.spare = Some(r * (2.0 * PI * u2).sin());
        r * (2.0 * PI * u2).cos()
    }
    /// Complex noise of standard deviation `sigma` per component.
    pub fn noise(&mut self, sigma: f64) -> Complex32 {
        Complex32::new((self.gauss() * sigma) as f32, (self.gauss() * sigma) as f32)
    }
    /// Adds noise of `sigma` per component to every sample.
    pub fn add_noise(&mut self, v: &mut [Complex32], sigma: f64) {
        if sigma > 0.0 {
            for s in v.iter_mut() {
                *s += self.noise(sigma);
            }
        }
    }
}

/// Noise sigma per component for a signal of power `sig_power` at `snr_db` in `noise_bw` Hz, sampled at `rate`.
/// `snr_db` >= 99 (or not finite) means no noise.
pub fn noise_sigma(sig_power: f64, snr_db: f64, noise_bw: f64, rate: f64) -> f64 {
    if snr_db >= 99.0 || !snr_db.is_finite() || noise_bw <= 0.0 {
        return 0.0;
    }
    let nb = sig_power / 10f64.powf(snr_db / 10.0);
    (nb * rate / noise_bw / 2.0).sqrt()
}

/// Power in dB (-200 for nothing).
pub fn db(p: f64) -> f64 {
    if p > 1e-20 && p.is_finite() {
        10.0 * p.log10()
    } else {
        -200.0
    }
}

/// True when a sample is finite in both parts.
#[inline]
pub fn finite(v: Complex32) -> bool {
    v.re.is_finite() && v.im.is_finite()
}

/// Replaces non-finite samples by zero and clamps huge ones (keeps every filter finite).
#[inline]
pub fn clean(v: Complex32) -> Complex32 {
    if finite(v) {
        Complex32::new(v.re.clamp(-1e6, 1e6), v.im.clamp(-1e6, 1e6))
    } else {
        Complex32::new(0.0, 0.0)
    }
}

/// RBJ low-pass biquad in f64 for one real signal.
#[derive(Clone, Debug, Default)]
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
    pub fn lowpass(fc: f64, fs: f64, q: f64) -> Bq {
        let w = 2.0 * PI * fc / fs;
        let (c, s) = (w.cos(), w.sin());
        let al = s / (2.0 * q);
        let a0 = 1.0 + al;
        Bq {
            b0: (1.0 - c) / 2.0 / a0,
            b1: (1.0 - c) / a0,
            b2: (1.0 - c) / 2.0 / a0,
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
            self.clear();
            return 0.0;
        }
        y
    }
    pub fn clear(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
}

/// Wraps a phase to (-pi, pi].
#[inline]
pub fn wrap(mut p: f64) -> f64 {
    if !p.is_finite() {
        return 0.0;
    }
    while p > PI {
        p -= 2.0 * PI;
    }
    while p <= -PI {
        p += 2.0 * PI;
    }
    p
}

#[cfg(test)]
pub mod testing {
    //! The driver the mode tests share.
    use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput, TableOut};

    /// What a run produced.
    #[derive(Default)]
    pub struct Run {
        pub decodes: Vec<Decode>,
        pub tables: Vec<TableOut>,
    }

    impl Run {
        /// The last table with this key.
        pub fn table(&self, key: &str) -> Option<&TableOut> {
            self.tables.iter().rev().find(|t| t.key == key)
        }
        pub fn summaries(&self) -> Vec<String> {
            self.decodes.iter().map(|d| d.summary.clone()).collect()
        }
        pub fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
            d.fields.iter().find(|f| f.0 == k).map(|f| f.1.as_str())
        }
    }

    /// Feeds `samples` in blocks of `block` (cycling through `blocks` when several are given).
    pub fn feed(rx: &mut dyn Receiver, samples: &[Complex32], blocks: &[usize]) -> Run {
        let mut run = Run::default();
        let mut out = RxOutput::default();
        let mut i = 0;
        let mut k = 0;
        while i < samples.len() {
            let b = blocks[k % blocks.len()].max(1);
            k += 1;
            let e = (i + b).min(samples.len());
            out.clear();
            rx.process(&samples[i..e], &mut out);
            run.decodes.append(&mut out.decodes);
            run.tables.append(&mut out.tables);
            i = e;
        }
        run
    }

    pub fn generate(g: &mut dyn Generator, n: usize) -> Vec<Complex32> {
        let mut v = vec![Complex32::new(0.0, 0.0); n];
        let mut i = 0;
        while i < n {
            let e = (i + 8192).min(n);
            g.generate(&mut v[i..e]);
            i = e;
        }
        v
    }

    /// Random, NaN, huge and empty input must not panic.
    pub fn garbage(rx: &mut dyn Receiver) {
        let mut rng = super::Rng::new(99);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut v: Vec<Complex32> = (0..50_000).map(|_| rng.noise(1.0)).collect();
        rx.process(&v, &mut out);
        for (i, s) in v.iter_mut().enumerate() {
            *s = match i % 4 {
                0 => Complex32::new(f32::NAN, 0.0),
                1 => Complex32::new(f32::INFINITY, -f32::INFINITY),
                2 => Complex32::new(1e30, -1e30),
                _ => Complex32::new(0.0, 0.0),
            };
        }
        rx.process(&v, &mut out);
        rx.reset();
        rx.process(&v[..1], &mut out);
        let _ = rx.status();
    }
}
