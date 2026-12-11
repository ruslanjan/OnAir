// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: a deterministic noise source, an FFT wrapper, the boxcar
//! averager the C++ receivers use to bring a stream to a lower rate, a fourth-order CIC decimator and hex text.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// xorshift64* and Box-Muller: deterministic white Gaussian noise (tests and test signals).
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in (0, 1).
    pub fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.uniform()
    }
    pub fn gauss(&mut self) -> f64 {
        let (u, v) = (self.uniform(), self.uniform());
        (-2.0 * u.ln()).sqrt() * (2.0 * std::f64::consts::PI * v).cos()
    }
    /// Adds complex white noise of `sigma` per rail.
    pub fn add_noise(&mut self, x: &mut [Complex32], sigma: f32) {
        if sigma <= 0.0 || !sigma.is_finite() {
            return;
        }
        for v in x.iter_mut() {
            *v += Complex32::new(sigma * self.gauss() as f32, sigma * self.gauss() as f32);
        }
    }
}

/// A forward / inverse FFT of one size with its scratch space.
pub struct FftBox {
    fwd: Arc<dyn Fft<f32>>,
    inv: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
}

impl FftBox {
    pub fn new(n: usize) -> Self {
        let mut p = FftPlanner::new();
        let fwd = p.plan_fft_forward(n.max(1));
        let inv = p.plan_fft_inverse(n.max(1));
        let s = fwd
            .get_inplace_scratch_len()
            .max(inv.get_inplace_scratch_len());
        FftBox {
            fwd,
            inv,
            scratch: vec![Complex32::default(); s],
        }
    }
    pub fn len(&self) -> usize {
        self.fwd.len()
    }
    pub fn is_empty(&self) -> bool {
        self.fwd.len() == 0
    }
    /// In place; `x.len()` must be the size (other lengths are left alone).
    pub fn forward(&mut self, x: &mut [Complex32]) {
        if x.len() == self.fwd.len() {
            self.fwd.process_with_scratch(x, &mut self.scratch);
        }
    }
    /// In place, not scaled.
    pub fn inverse(&mut self, x: &mut [Complex32]) {
        if x.len() == self.inv.len() {
            self.inv.process_with_scratch(x, &mut self.scratch);
        }
    }
}

/// Mixer and boxcar average to a lower, possibly fractional, rate (the C++ receivers' front end): the
/// output sample k is the mean of the input samples up to (k + 1) x in / out.
#[derive(Clone, Debug)]
pub struct Averager {
    ratio: f64,
    lo: (f64, f64),
    step: (f64, f64),
    acc: (f64, f64),
    n_acc: u32,
    n_in: u64,
    k_out: u64,
    bin_end: f64,
    renorm: u32,
}

impl Averager {
    /// `shift_hz` is mixed to 0 Hz first.
    pub fn new(in_rate: f64, out_rate: f64, shift_hz: f64) -> Self {
        let ratio = (in_rate / out_rate).max(1.0);
        let w = -2.0 * std::f64::consts::PI * shift_hz / in_rate;
        Averager {
            ratio,
            lo: (1.0, 0.0),
            step: (w.cos(), w.sin()),
            acc: (0.0, 0.0),
            n_acc: 0,
            n_in: 0,
            k_out: 0,
            bin_end: ratio,
            renorm: 0,
        }
    }
    pub fn reset(&mut self) {
        let s = self.step;
        let r = self.ratio;
        *self = Averager {
            ratio: r,
            lo: (1.0, 0.0),
            step: s,
            acc: (0.0, 0.0),
            n_acc: 0,
            n_in: 0,
            k_out: 0,
            bin_end: r,
            renorm: 0,
        };
    }
    /// One input sample (non-finite counts as 0); Some when an output sample is complete.
    #[inline]
    pub fn push(&mut self, x: Complex32) -> Option<Complex32> {
        let (mut re, mut im) = (x.re as f64, x.im as f64);
        if !re.is_finite() || !im.is_finite() {
            re = 0.0;
            im = 0.0;
        }
        let (lr, li) = self.lo;
        self.acc.0 += re * lr - im * li;
        self.acc.1 += re * li + im * lr;
        self.n_acc += 1;
        let (sr, si) = self.step;
        self.lo = (lr * sr - li * si, lr * si + li * sr);
        self.renorm += 1;
        if self.renorm >= 4096 {
            self.renorm = 0;
            let a = 1.0 / (self.lo.0 * self.lo.0 + self.lo.1 * self.lo.1).sqrt();
            self.lo = (self.lo.0 * a, self.lo.1 * a);
        }
        self.n_in += 1;
        if self.n_in as f64 >= self.bin_end {
            let inv = 1.0 / self.n_acc.max(1) as f64;
            let o = Complex32::new((self.acc.0 * inv) as f32, (self.acc.1 * inv) as f32);
            self.acc = (0.0, 0.0);
            self.n_acc = 0;
            self.k_out += 1;
            self.bin_end = (self.k_out + 1) as f64 * self.ratio;
            return Some(o);
        }
        None
    }
}

/// Fourth-order CIC decimator on wrapping integers (`dcs_cic.h`), complex.
#[derive(Clone, Debug)]
pub struct Cic4 {
    d: u32,
    cnt: u32,
    integ: [[u64; 2]; 4],
    comb: [[u64; 2]; 4],
    norm: f64,
    lim: f32,
}

impl Cic4 {
    pub fn new(d: u32) -> Self {
        let d = d.max(1);
        let g = (d as f64).powi(4) * 16_777_216.0;
        Cic4 {
            d,
            cnt: 0,
            integ: [[0; 2]; 4],
            comb: [[0; 2]; 4],
            norm: 1.0 / g,
            lim: (4.0e18 / g).min(4096.0) as f32,
        }
    }
    fn q(&self, v: f32) -> u64 {
        let v = if v.is_finite() {
            v.clamp(-self.lim, self.lim)
        } else {
            0.0
        };
        ((v * 16_777_216.0).round() as i64) as u64
    }
    #[inline]
    pub fn push(&mut self, x: Complex32) -> Option<Complex32> {
        let mut s = [self.q(x.re), self.q(x.im)];
        for k in 0..4 {
            for c in 0..2 {
                self.integ[k][c] = self.integ[k][c].wrapping_add(s[c]);
                s[c] = self.integ[k][c];
            }
        }
        self.cnt += 1;
        if self.cnt < self.d {
            return None;
        }
        self.cnt = 0;
        for k in 0..4 {
            for c in 0..2 {
                let t = s[c].wrapping_sub(self.comb[k][c]);
                self.comb[k][c] = s[c];
                s[c] = t;
            }
        }
        Some(Complex32::new(
            (s[0] as i64 as f64 * self.norm) as f32,
            (s[1] as i64 as f64 * self.norm) as f32,
        ))
    }
}

/// Bits (one per byte, MSB first) as hex, padded with zeros on the right to whole digits.
pub fn bits_hex(bits: &[u8], from: usize, n: usize) -> String {
    let mut s = String::with_capacity(n.div_ceil(4));
    let mut i = 0;
    while i < n {
        let mut v = 0u32;
        for k in 0..4 {
            let b = if i + k < n {
                bits.get(from + i + k).map_or(0, |b| b & 1)
            } else {
                0
            };
            v = v << 1 | b as u32;
        }
        s.push(char::from_digit(v, 16).unwrap_or('0').to_ascii_uppercase());
        i += 4;
    }
    s
}

/// Bytes as upper-case hex.
pub fn bytes_hex(b: &[u8]) -> String {
    let mut s = String::with_capacity(b.len() * 2);
    for v in b {
        s.push_str(&format!("{v:02X}"));
    }
    s
}

/// Parabolic interpolation of a peak on log values: the offset in bins (clamped to +-lim).
pub fn parabolic(a: f64, b: f64, c: f64, lim: f64) -> f64 {
    let (la, lb, lc) = ((a + 1e-30).ln(), (b + 1e-30).ln(), (c + 1e-30).ln());
    let den = la - 2.0 * lb + lc;
    if den.abs() > 1e-9 {
        (0.5 * (la - lc) / den).clamp(-lim, lim)
    } else {
        0.0
    }
}

/// The k-th smallest element (a copy is sorted partially).
pub fn nth(v: &mut [f32], k: usize) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let k = k.min(v.len() - 1);
    v.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    v[k]
}
