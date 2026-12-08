// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small pieces, copied from the wxsat crate (modes/wxsat/src/util.rs): a
//! deterministic noise source, the root raised cosine, streaming filters and
//! a sine table for the carrier loop.

use onair_core::Complex32;
use std::f64::consts::PI;

/// Deterministic PRNG (xorshift64*), with Gaussian samples (Box-Muller).
#[derive(Clone, Debug)]
pub struct Rng {
    s: u64,
    spare: Option<f32>,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng {
            s: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            spare: None,
        }
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.s;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.s = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f32 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let (s, c) = (2.0 * PI * u2).sin_cos();
        self.spare = Some((r * s) as f32);
        (r * c) as f32
    }
    pub fn cgauss(&mut self, sigma: f32) -> Complex32 {
        Complex32::new(self.gauss() * sigma, self.gauss() * sigma)
    }
}

/// The root raised cosine impulse response at `t` symbols, roll-off `a`.
pub fn rrc(t: f64, a: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if a > 0.0 && (t.abs() - 1.0 / (4.0 * a)).abs() < 1e-9 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    ((PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos())
        / (PI * t * (1.0 - 16.0 * a * a * t * t))
}

/// Second order loop gains (proportional, integral) for a loop bandwidth
/// `bl` (per update) and damping `zeta`.
pub fn loop_gains(bl: f64, zeta: f64) -> (f64, f64) {
    let w = bl / (zeta + 1.0 / (4.0 * zeta));
    let d = 1.0 + 2.0 * zeta * w + w * w;
    (4.0 * zeta * w / d, 4.0 * w * w / d)
}

/// A complex sample with non-finite parts replaced by zero.
#[inline]
pub fn finite(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e18 && x.im.abs() < 1e18 {
        x
    } else {
        Complex32::new(0.0, 0.0)
    }
}

#[inline]
pub fn sat8(v: f32) -> i8 {
    if v.is_nan() {
        return 0;
    }
    v.round().clamp(-127.0, 127.0) as i8
}

/// Decimating FIR (Hamming windowed sinc), complex data on a doubled ring.
#[derive(Clone, Debug)]
pub struct FirDec {
    taps: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    pos: usize,
    n: usize,
    dec: usize,
    cnt: usize,
}

impl FirDec {
    /// `ratio` the decimation, `cutoff` in cycles per input sample.
    pub fn new(ratio: usize, cutoff: f64) -> Self {
        let dec = ratio.max(1);
        let n = (12 * dec + 1).max(3);
        let mut taps = vec![0f32; n];
        let mut sum = 0.0;
        for (i, t) in taps.iter_mut().enumerate() {
            let x = i as f64 - (n - 1) as f64 / 2.0;
            let s = if x == 0.0 {
                2.0 * cutoff
            } else {
                (2.0 * PI * cutoff * x).sin() / (PI * x)
            };
            let w = 0.54 - 0.46 * (2.0 * PI * i as f64 / (n - 1) as f64).cos();
            *t = (s * w) as f32;
            sum += *t as f64;
        }
        if sum.abs() > 1e-12 {
            for t in &mut taps {
                *t /= sum as f32;
            }
        }
        FirDec {
            taps,
            re: vec![0.0; 2 * n],
            im: vec![0.0; 2 * n],
            pos: 0,
            n,
            dec,
            cnt: 0,
        }
    }
    pub fn clear(&mut self) {
        self.re.fill(0.0);
        self.im.fill(0.0);
        self.pos = 0;
        self.cnt = 0;
    }
    #[inline]
    pub fn push(&mut self, x: Complex32) -> Option<Complex32> {
        self.pos = if self.pos == 0 { self.n } else { self.pos } - 1;
        self.re[self.pos] = x.re;
        self.re[self.pos + self.n] = x.re;
        self.im[self.pos] = x.im;
        self.im[self.pos + self.n] = x.im;
        self.cnt += 1;
        if self.cnt < self.dec {
            return None;
        }
        self.cnt = 0;
        let r = &self.re[self.pos..self.pos + self.n];
        let i = &self.im[self.pos..self.pos + self.n];
        let (mut a, mut b) = (0f32, 0f32);
        for k in 0..self.n {
            a += self.taps[k] * r[k];
            b += self.taps[k] * i[k];
        }
        Some(Complex32::new(a, b))
    }
}

/// Root raised cosine matched filter (unit energy), streaming.
#[derive(Clone, Debug)]
pub struct RrcFilter {
    h: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    np: usize,
    pos: usize,
}

impl RrcFilter {
    pub fn new(sps: f64, alpha: f64) -> Self {
        let sps = if sps.is_finite() && sps > 0.5 {
            sps
        } else {
            2.0
        };
        let half = ((4.0 * sps).ceil() as usize).max(4);
        let n = 2 * half + 1;
        let np = n.div_ceil(8) * 8;
        let mut h = vec![0f32; np];
        let mut e = 0.0;
        for (i, v) in h.iter_mut().take(n).enumerate() {
            *v = rrc((i as f64 - half as f64) / sps, alpha) as f32;
            e += (*v as f64) * (*v as f64);
        }
        let s = e.sqrt() as f32;
        for v in h.iter_mut().take(n) {
            *v /= s;
        }
        RrcFilter {
            h,
            re: vec![0.0; 2 * np],
            im: vec![0.0; 2 * np],
            np,
            pos: 0,
        }
    }
    pub fn clear(&mut self) {
        self.re.fill(0.0);
        self.im.fill(0.0);
        self.pos = 0;
    }
    fn dot(h: &[f32], r: &[f32]) -> f32 {
        let mut a = [0f32; 8];
        for (hc, rc) in h.chunks_exact(8).zip(r.chunks_exact(8)) {
            for k in 0..8 {
                a[k] += hc[k] * rc[k];
            }
        }
        ((a[0] + a[1]) + (a[2] + a[3])) + ((a[4] + a[5]) + (a[6] + a[7]))
    }
    #[inline]
    pub fn push(&mut self, x: Complex32, complex_in: bool) -> Complex32 {
        self.pos = if self.pos == 0 { self.np } else { self.pos } - 1;
        let (p, np) = (self.pos, self.np);
        self.re[p] = x.re;
        self.re[p + np] = x.re;
        let a = Self::dot(&self.h, &self.re[p..p + np]);
        if !complex_in {
            return Complex32::new(a, 0.0);
        }
        self.im[p] = x.im;
        self.im[p + np] = x.im;
        Complex32::new(a, Self::dot(&self.h, &self.im[p..p + np]))
    }
}

/// A table of a windowed root raised cosine, for the generators.
#[derive(Clone, Debug)]
pub struct PulseTable {
    tab: Vec<f32>,
    pub span: i64,
    res: usize,
    /// Energy of the pulse (sum of squares per symbol).
    pub energy: f64,
}

impl PulseTable {
    pub fn new(alpha: f64, span: i64) -> Self {
        let res = 256usize;
        let len = 2 * span as usize * res + 1;
        let mut tab = vec![0f32; len];
        let mut e = 0.0;
        for (i, v) in tab.iter_mut().enumerate() {
            let t = i as f64 / res as f64 - span as f64;
            let w = 0.5 + 0.5 * (PI * t / span as f64).cos();
            *v = (rrc(t, alpha) * w) as f32;
            e += (*v as f64) * (*v as f64) / res as f64;
        }
        PulseTable {
            tab,
            span,
            res,
            energy: e,
        }
    }
    #[inline]
    pub fn h(&self, t: f64) -> f32 {
        let u = (t + self.span as f64) * self.res as f64;
        if u <= 0.0 || u >= (self.tab.len() - 1) as f64 {
            return 0.0;
        }
        let i = u as usize;
        let f = (u - i as f64) as f32;
        self.tab[i] + f * (self.tab[i + 1] - self.tab[i])
    }
}

/// exp(-j phase) from a table of 4096 steps (the C++ used a table too: a sine in double each sample was its largest single cost).
pub struct SinTable {
    tab: Vec<(f32, f32)>,
}

const SIN_BITS: u32 = 12;

impl Default for SinTable {
    fn default() -> Self {
        Self::new()
    }
}

impl SinTable {
    pub fn new() -> Self {
        let n = 1usize << SIN_BITS;
        let tab = (0..n)
            .map(|i| {
                let (s, c) = (2.0 * PI * i as f64 / n as f64).sin_cos();
                (c as f32, s as f32)
            })
            .collect();
        SinTable { tab }
    }
    /// cos(p) - j sin(p), `p` in radians (any finite value).
    #[inline]
    pub fn conj_polar(&self, p: f64) -> Complex32 {
        const SCALE: f64 = (1u64 << SIN_BITS) as f64 / (2.0 * PI);
        // truncation, then the index wraps (negative phases too); a non-finite phase gives index 0
        let k = ((p * SCALE) as i64 as usize) & ((1usize << SIN_BITS) - 1);
        let (c, s) = self.tab[k];
        Complex32::new(c, -s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rng_and_table() {
        let mut a = Rng::new(5);
        let mut b = Rng::new(5);
        assert_eq!(a.next_u64(), b.next_u64());
        let t = SinTable::new();
        for p in [-7.0, -1.0, 0.0, 0.3, 2.0, 9.5] {
            let v = t.conj_polar(p);
            assert!((v.re - (p as f32).cos()).abs() < 0.003);
            assert!((v.im + (p as f32).sin()).abs() < 0.003);
        }
        assert!(t.conj_polar(f64::NAN).re.is_finite());
    }
}
