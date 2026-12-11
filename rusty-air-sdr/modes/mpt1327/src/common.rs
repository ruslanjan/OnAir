// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared helpers of the crate: a deterministic random generator, white noise, input cleaning, a complex low-pass,
//! an FM discriminator and an FM modulator for the test signals.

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

/// Noise power at the sample rate `fs` for a signal of power `sig_pow` at `snr_db` measured in `bw_hz`.
pub fn noise_var(sig_pow: f64, snr_db: f64, fs: f64, bw_hz: f64) -> f32 {
    (sig_pow / 10f64.powf(snr_db / 10.0) * fs / bw_hz.max(1.0)) as f32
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

/// Power in dB of a mean power value (floor -200).
pub fn db(p: f64) -> f64 {
    if p > 1e-20 && p.is_finite() {
        10.0 * p.log10()
    } else {
        -200.0
    }
}

/// An RBJ low-pass biquad in f64.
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
    pub fn lowpass(fc: f64, fs: f64, q: f64) -> Bq {
        let w = 2.0 * PI * fc / fs;
        let al = w.sin() / (2.0 * q);
        let c = w.cos();
        let a0 = 1.0 + al;
        let b0 = (1.0 - c) / 2.0 / a0;
        Bq {
            b0,
            b1: (1.0 - c) / a0,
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
        let a = Bq::lowpass(fc, fs, 0.5412);
        let b = Bq::lowpass(fc, fs, 1.3066);
        CLp {
            i: [a, b],
            q: [a, b],
        }
    }
    #[inline]
    pub fn run(&mut self, x: Complex32) -> Complex32 {
        let (mut i, mut q) = (f64::from(x.re), f64::from(x.im));
        for k in 0..2 {
            i = self.i[k].run(i);
            q = self.q[k].run(q);
        }
        Complex32::new(i as f32, q as f32)
    }
}

/// FM discriminator: the instantaneous frequency in Hz of each sample, with the channel power for the level.
#[derive(Clone, Debug)]
pub struct Disc {
    fs: f64,
    last: Complex32,
    pub pow_sum: f64,
    pub pow_n: u64,
}

impl Disc {
    pub fn new(fs: f64) -> Disc {
        Disc {
            fs,
            last: Complex32::new(0.0, 0.0),
            pow_sum: 0.0,
            pow_n: 0,
        }
    }
    #[inline]
    pub fn push(&mut self, z: Complex32) -> f32 {
        self.pow_sum += f64::from(z.norm_sqr());
        self.pow_n += 1;
        let d = z * self.last.conj();
        self.last = z;
        if d.re == 0.0 && d.im == 0.0 {
            return 0.0;
        }
        (f64::from(d.im.atan2(d.re)) * self.fs / (2.0 * PI)) as f32
    }
    /// The mean level since the last call, dBFS (None when no samples came).
    pub fn take_level_db(&mut self) -> Option<f32> {
        if self.pow_n == 0 {
            return None;
        }
        let l = db(self.pow_sum / self.pow_n as f64) as f32;
        self.pow_sum = 0.0;
        self.pow_n = 0;
        Some(l)
    }
}

/// A phase-continuous FM modulator: `push(hz)` gives the next sample of a carrier deviated by `hz`.
#[derive(Clone, Debug)]
pub struct FmMod {
    fs: f64,
    ph: f64,
    pub amp: f32,
}

impl FmMod {
    pub fn new(fs: f64, amp: f32) -> FmMod {
        FmMod { fs, ph: 0.0, amp }
    }
    #[inline]
    pub fn push(&mut self, hz: f64) -> Complex32 {
        self.ph = (self.ph + 2.0 * PI * hz / self.fs) % (2.0 * PI);
        Complex32::new(
            self.amp * self.ph.cos() as f32,
            self.amp * self.ph.sin() as f32,
        )
    }
}

/// Bits of `v`, `n` of them, most significant first, appended to `b`.
pub fn push_bits(b: &mut Vec<u8>, v: u64, n: u32) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}
