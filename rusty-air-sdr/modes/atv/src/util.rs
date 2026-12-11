// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the TV modes of this crate: a deterministic noise
//! source, filter design, a sample store with fractional reads and pictures.

use rusty_air_sdr_core::{Complex32, ImageOut};
use std::f64::consts::PI;

/// xorshift64* with Box-Muller normals: deterministic test noise.
#[derive(Clone, Debug)]
pub struct Prng {
    s: u64,
    spare: Option<f64>,
}

impl Prng {
    pub fn new(seed: u64) -> Self {
        Prng {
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
    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let (s, c) = (2.0 * PI * u2).sin_cos();
        self.spare = Some(r * s);
        r * c
    }
    /// Adds complex white noise of rms `sigma` per real dimension.
    pub fn add_noise(&mut self, buf: &mut [Complex32], sigma: f32) {
        if sigma <= 0.0 || !sigma.is_finite() {
            return;
        }
        for z in buf.iter_mut() {
            z.re += sigma * self.gauss() as f32;
            z.im += sigma * self.gauss() as f32;
        }
    }
}

/// Modified Bessel function of the first kind, order 0.
pub fn bessel_i0(x: f64) -> f64 {
    let mut s = 1.0;
    let mut t = 1.0;
    let y = x * x / 4.0;
    for k in 1..60 {
        t *= y / (k as f64 * k as f64);
        s += t;
        if t < 1e-14 * s {
            break;
        }
    }
    s
}

/// Kaiser window at x in [-1, 1].
pub fn kaiser(x: f64, beta: f64) -> f64 {
    if x.abs() >= 1.0 {
        return 0.0;
    }
    bessel_i0(beta * (1.0 - x * x).sqrt()) / bessel_i0(beta)
}

pub fn sinc(x: f64) -> f64 {
    if x.abs() < 1e-12 {
        1.0
    } else {
        (PI * x).sin() / (PI * x)
    }
}

/// A real odd-length FIR (2 half + 1 taps) whose frequency response is the
/// real even function `h(f)` (f in cycles per sample, 0..0.5), Kaiser window.
pub fn design_even(half: usize, h: impl Fn(f64) -> f64, beta: f64) -> Vec<f32> {
    let n = 2 * half + 1;
    let grid = 2048;
    let mut taps = vec![0f32; n];
    for (i, t) in taps.iter_mut().enumerate() {
        let k = i as f64 - half as f64;
        // tap k = 2 * integral_0^0.5 h(f) cos(2 pi f k) df
        let mut s = 0.0;
        for g in 0..grid {
            let f = (g as f64 + 0.5) / grid as f64 * 0.5;
            s += h(f) * (2.0 * PI * f * k).cos();
        }
        s *= 2.0 * 0.5 / grid as f64;
        *t = (s * kaiser(k / (half as f64 + 1.0), beta)) as f32;
    }
    taps
}

/// A real odd-length FIR whose response is `-j sgn(f) q(|f|)` (antisymmetric
/// taps): a Hilbert transformer weighted by `q`.
pub fn design_odd(half: usize, q: impl Fn(f64) -> f64, beta: f64) -> Vec<f32> {
    let n = 2 * half + 1;
    let grid = 2048;
    let mut taps = vec![0f32; n];
    for (i, t) in taps.iter_mut().enumerate() {
        let k = i as f64 - half as f64;
        // tap k = 2 * integral_0^0.5 q(f) sin(2 pi f k) df
        let mut s = 0.0;
        for g in 0..grid {
            let f = (g as f64 + 0.5) / grid as f64 * 0.5;
            s += q(f) * (2.0 * PI * f * k).sin();
        }
        s *= 2.0 * 0.5 / grid as f64;
        *t = (s * kaiser(k / (half as f64 + 1.0), beta)) as f32;
    }
    taps
}

/// A complex odd-length FIR whose response is the real function `d(f)`,
/// f in cycles per sample over -0.5..0.5 (any shape: one-sided filters),
/// Kaiser window. Taps in time order (tap i multiplies x[n - i]).
pub fn design_complex(half: usize, d: impl Fn(f64) -> f64, beta: f64) -> Vec<Complex32> {
    let n = 2 * half + 1;
    let grid = 4096;
    let dv: Vec<f64> = (0..grid)
        .map(|g| d((g as f64 + 0.5) / grid as f64 - 0.5))
        .collect();
    let mut taps = vec![Complex32::new(0.0, 0.0); n];
    for (i, t) in taps.iter_mut().enumerate() {
        let k = i as f64 - half as f64;
        let (mut re, mut im) = (0.0, 0.0);
        for (g, &v) in dv.iter().enumerate() {
            let f = (g as f64 + 0.5) / grid as f64 - 0.5;
            let p = 2.0 * PI * f * k;
            re += v * p.cos();
            im += v * p.sin();
        }
        let w = kaiser(k / (half as f64 + 1.0), beta) / grid as f64;
        *t = Complex32::new((re * w) as f32, (im * w) as f32);
    }
    taps
}

/// Windowed-sinc low-pass, unit DC gain, `cutoff` in cycles per sample.
pub fn lowpass(half: usize, cutoff: f64, beta: f64) -> Vec<f32> {
    let mut v: Vec<f64> = (0..=2 * half)
        .map(|i| {
            let k = i as f64 - half as f64;
            2.0 * cutoff * sinc(2.0 * cutoff * k) * kaiser(k / (half as f64 + 1.0), beta)
        })
        .collect();
    let s: f64 = v.iter().sum();
    if s.abs() > 1e-12 {
        v.iter_mut().for_each(|x| *x /= s);
    }
    v.into_iter().map(|x| x as f32).collect()
}

/// First-order IIR y = b0 x + b1 x1 - a1 y1.
#[derive(Clone, Copy, Debug, Default)]
pub struct Iir1 {
    pub b0: f32,
    pub b1: f32,
    pub a1: f32,
    x1: f32,
    y1: f32,
}

impl Iir1 {
    /// Bilinear transform of `gain (1 + s/wz) / (1 + s/wp)`.
    pub fn shelf(fz: f64, fp: f64, gain: f64, fs: f64) -> Iir1 {
        let k = 2.0 * fs;
        let wz = 2.0 * PI * fz;
        let wp = 2.0 * PI * fp;
        let n0 = gain * (1.0 + k / wz);
        let n1 = gain * (1.0 - k / wz);
        let d0 = 1.0 + k / wp;
        let d1 = 1.0 - k / wp;
        Iir1 {
            b0: (n0 / d0) as f32,
            b1: (n1 / d0) as f32,
            a1: (d1 / d0) as f32,
            x1: 0.0,
            y1: 0.0,
        }
    }
    /// One-pole low-pass `1 / (1 + s tau)` (de-emphasis), bilinear.
    pub fn deemphasis(tau: f64, fs: f64) -> Iir1 {
        let k = 2.0 * fs * tau;
        Iir1 {
            b0: (1.0 / (1.0 + k)) as f32,
            b1: (1.0 / (1.0 + k)) as f32,
            a1: ((1.0 - k) / (1.0 + k)) as f32,
            x1: 0.0,
            y1: 0.0,
        }
    }
    #[inline]
    pub fn run(&mut self, x: f32) -> f32 {
        let x = if x.is_finite() { x } else { 0.0 };
        let mut y = self.b0 * x + self.b1 * self.x1 - self.a1 * self.y1;
        if !y.is_finite() {
            y = 0.0;
        }
        self.x1 = x;
        self.y1 = y;
        y
    }
    /// Settle at a constant input `x`.
    pub fn settle(&mut self, x: f32) {
        let g = (self.b0 + self.b1) / (1.0 + self.a1);
        self.x1 = x;
        self.y1 = g * x;
    }
}

/// A growing store of real samples with absolute indexing and fractional
/// (cubic) reads; old samples are dropped by `trim`.
#[derive(Clone, Debug, Default)]
pub struct SampleStore {
    buf: Vec<f32>,
    base: i64,
}

impl SampleStore {
    pub fn clear(&mut self) {
        self.buf.clear();
        self.base = 0;
    }
    pub fn push_slice(&mut self, x: &[f32]) {
        self.buf.extend_from_slice(x);
    }
    pub fn push(&mut self, x: f32) {
        self.buf.push(x);
    }
    /// Absolute index of the first sample held.
    pub fn base(&self) -> i64 {
        self.base
    }
    /// Absolute index one past the newest sample.
    pub fn end(&self) -> i64 {
        self.base + self.buf.len() as i64
    }
    pub fn get(&self, i: i64) -> f32 {
        let k = i - self.base;
        if k < 0 || k >= self.buf.len() as i64 {
            0.0
        } else {
            self.buf[k as usize]
        }
    }
    /// Catmull-Rom interpolation at absolute position `x`.
    pub fn at(&self, x: f64) -> f32 {
        if !x.is_finite() {
            return 0.0;
        }
        let i = x.floor();
        let t = (x - i) as f32;
        let i = i as i64;
        let k = i - self.base;
        if k >= 1 && k + 2 < self.buf.len() as i64 {
            let k = k as usize;
            let (a, b, c, d) = (
                self.buf[k - 1],
                self.buf[k],
                self.buf[k + 1],
                self.buf[k + 2],
            );
            b + 0.5
                * t
                * (c - a + t * (2.0 * a - 5.0 * b + 4.0 * c - d + t * (3.0 * (b - c) + d - a)))
        } else {
            self.get(i)
        }
    }
    /// Drops samples before absolute index `keep_from` (in large steps).
    pub fn trim(&mut self, keep_from: i64) {
        let drop = keep_from - self.base;
        if drop > 1 << 16 {
            let d = (drop as usize).min(self.buf.len());
            self.buf.drain(..d);
            self.base += d as i64;
        }
    }
    /// Drops everything but the newest `keep` samples.
    pub fn keep_last(&mut self, keep: usize) {
        if self.buf.len() > keep {
            let d = self.buf.len() - keep;
            self.buf.drain(..d);
            self.base += d as i64;
        }
    }
    pub fn len(&self) -> usize {
        self.buf.len()
    }
    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }
    /// Turns every held sample round (sign), keeping the positions.
    pub fn negate(&mut self) {
        for v in &mut self.buf {
            *v = -*v;
        }
    }
}

/// Scales an RGBA picture to at most `max_w` wide (area average horizontally,
/// nearest rows vertically), keeping the aspect ratio of `aspect` (display
/// width / height, 0: the pixels are square).
pub fn picture(
    key: &str,
    title: &str,
    w: usize,
    h: usize,
    rgba: &[u8],
    max_w: usize,
    aspect: f64,
) -> ImageOut {
    let (w, h) = (w.max(1), h.max(1));
    if rgba.len() < w * h * 4 {
        return ImageOut::default();
    }
    let disp_w = if aspect > 0.0 {
        (h as f64 * aspect).round() as usize
    } else {
        w
    };
    let mut dw = disp_w.min(max_w).max(1);
    let mut dh = ((h as f64) * dw as f64 / disp_w as f64).round().max(1.0) as usize;
    if disp_w <= max_w {
        dw = disp_w;
        dh = h;
    }
    let mut out = vec![0u8; dw * dh * 4];
    for y in 0..dh {
        let sy = ((y as f64 + 0.5) * h as f64 / dh as f64) as usize;
        let row = &rgba[sy.min(h - 1) * w * 4..];
        for x in 0..dw {
            let x0 = x as f64 * w as f64 / dw as f64;
            let x1 = (x + 1) as f64 * w as f64 / dw as f64;
            let (a, b) = (x0.floor() as usize, (x1.ceil() as usize).min(w).max(1));
            let a = a.min(b - 1);
            let mut acc = [0u32; 3];
            for sx in a..b {
                for c in 0..3 {
                    acc[c] += row[sx * 4 + c] as u32;
                }
            }
            let n = (b - a) as u32;
            let o = (y * dw + x) * 4;
            for c in 0..3 {
                out[o + c] = (acc[c] / n) as u8;
            }
            out[o + 3] = 255;
        }
    }
    ImageOut {
        key: key.to_owned(),
        title: title.to_owned(),
        width: dw as u32,
        height: dh as u32,
        rgba: out,
        partial: false,
    }
}

/// 0..1 to a byte.
#[inline]
pub fn q8(v: f32) -> u8 {
    if v.is_nan() {
        0
    } else {
        (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8
    }
}

/// Power in dB of complex samples (mean |z|^2).
pub fn power_db(x: &[Complex32]) -> f32 {
    if x.is_empty() {
        return -200.0;
    }
    let p: f64 = x
        .iter()
        .map(|z| {
            let v = z.norm_sqr() as f64;
            if v.is_finite() { v } else { 0.0 }
        })
        .sum::<f64>()
        / x.len() as f64;
    (10.0 * (p + 1e-20).log10()) as f32
}

/// Replaces non-finite samples by zero (in a copy only when needed).
pub fn sanitize(x: &[Complex32], scratch: &mut Vec<Complex32>) -> bool {
    if x.iter().all(|z| z.re.is_finite() && z.im.is_finite()) {
        return false;
    }
    scratch.clear();
    scratch.extend(x.iter().map(|z| {
        if z.re.is_finite() && z.im.is_finite() && z.re.abs() < 1e6 && z.im.abs() < 1e6 {
            *z
        } else {
            Complex32::new(0.0, 0.0)
        }
    }));
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn filters_have_the_asked_response() {
        let lp = lowpass(32, 0.1, 6.0);
        assert!((rusty_air_sdr_dsp::fir::response(&lp, 0.0) - 1.0).abs() < 1e-3);
        assert!(rusty_air_sdr_dsp::fir::response(&lp, 0.2) < 0.01);
        // a Hilbert transformer with unit weight: magnitude 1 in the middle of the band
        let h = design_odd(40, |_| 1.0, 6.0);
        assert!((rusty_air_sdr_dsp::fir::response(&h, 0.25) - 1.0).abs() < 0.02);
        let e = design_even(40, |f| if f < 0.1 { 1.0 } else { 0.0 }, 6.0);
        assert!((rusty_air_sdr_dsp::fir::response(&e, 0.02) - 1.0).abs() < 0.02);
        assert!(rusty_air_sdr_dsp::fir::response(&e, 0.3) < 0.01);
    }

    #[test]
    fn store_interpolates() {
        let mut s = SampleStore::default();
        let v: Vec<f32> = (0..100).map(|i| i as f32).collect();
        s.push_slice(&v);
        assert!((s.at(10.5) - 10.5).abs() < 1e-4);
        assert_eq!(s.at(f64::NAN), 0.0);
        let img = picture("v", "t", 4, 2, &[200; 32], 960, 0.0);
        assert!(img.is_valid() && img.width == 4);
    }
}
