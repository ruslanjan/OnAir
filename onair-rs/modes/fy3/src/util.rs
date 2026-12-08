// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small pieces shared by the receivers and generators of this crate: a
//! deterministic noise source, the root raised cosine, streaming filters and
//! the pictures (channel planes kept line by line, turned into `ImageOut`).

use onair_core::{Complex32, Error, ImageOut, Result};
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

/// A picture of `channels` planes, `width` wide, kept line by line (8 bit,
/// channel major per line: px[c * width + x]). Lines never received stay
/// absent (black). At most `max_lines` lines.
#[derive(Clone, Debug)]
pub struct Picture {
    pub key: String,
    pub name: String,
    pub width: usize,
    pub channels: usize,
    pub max_lines: usize,
    pub lines: Vec<Option<Vec<u8>>>,
    pub dirty: bool,
    pub got: u64,
}

impl Picture {
    pub fn new(key: &str, name: &str, width: usize, channels: usize, max_lines: usize) -> Self {
        Picture {
            key: key.into(),
            name: name.into(),
            width,
            channels,
            max_lines,
            lines: Vec::new(),
            dirty: false,
            got: 0,
        }
    }
    pub fn clear(&mut self) {
        self.lines.clear();
        self.dirty = true;
    }
    pub fn height(&self) -> usize {
        self.lines.len()
    }
    /// The line `idx` to write in (made when missing); None when past the cap.
    pub fn line_mut(&mut self, idx: usize) -> Option<&mut [u8]> {
        if idx >= self.max_lines {
            return None;
        }
        if self.lines.len() <= idx {
            self.lines.resize(idx + 1, None);
        }
        let n = self.width * self.channels;
        self.dirty = true;
        Some(
            self.lines[idx]
                .get_or_insert_with(|| vec![0u8; n])
                .as_mut_slice(),
        )
    }
    /// A whole line from 8-bit values.
    pub fn set_line(&mut self, idx: usize, px: &[u8]) {
        if let Some(l) = self.line_mut(idx) {
            let n = l.len().min(px.len());
            l[..n].copy_from_slice(&px[..n]);
            self.got += 1;
        }
    }
    /// A whole line from 10 (or more) bit values shifted down by `shift`.
    pub fn set_line16(&mut self, idx: usize, px: &[u16], shift: u32) {
        if let Some(l) = self.line_mut(idx) {
            for (o, &v) in l.iter_mut().zip(px) {
                *o = (v >> shift).min(255) as u8;
            }
            self.got += 1;
        }
    }

    fn rgba_from(
        &self,
        title: String,
        key: String,
        f: impl Fn(&[u8], usize) -> [u8; 3],
    ) -> ImageOut {
        let h = self.lines.len().max(1);
        let w = self.width.max(1);
        let mut rgba = vec![0u8; w * h * 4];
        for (y, l) in self.lines.iter().enumerate() {
            let row = &mut rgba[y * w * 4..(y + 1) * w * 4];
            match l {
                Some(px) => {
                    for x in 0..w {
                        let c = f(px, x);
                        row[x * 4..x * 4 + 4].copy_from_slice(&[c[0], c[1], c[2], 255]);
                    }
                }
                None => {
                    for x in 0..w {
                        row[x * 4 + 3] = 255;
                    }
                }
            }
        }
        if self.lines.is_empty() {
            for p in rgba.chunks_exact_mut(4) {
                p[3] = 255;
            }
        }
        ImageOut {
            key,
            title,
            width: w as u32,
            height: h as u32,
            rgba,
            partial: true,
        }
    }

    /// One channel in grey.
    pub fn channel_image(&self, c: usize, label: &str) -> ImageOut {
        let w = self.width;
        let c = c.min(self.channels.saturating_sub(1));
        self.rgba_from(
            format!("{} {}", self.name, label),
            format!("{}_ch{}", self.key, c + 1),
            |px, x| {
                let v = px.get(c * w + x).copied().unwrap_or(0);
                [v, v, v]
            },
        )
    }

    /// Three channels as red, green, blue (`invert` per channel turns an
    /// infrared channel's cold-is-bright around).
    pub fn composite(&self, ch: [usize; 3], invert: [bool; 3], label: &str, key: &str) -> ImageOut {
        let w = self.width;
        let last = self.channels.saturating_sub(1);
        let ch = ch.map(|c| c.min(last));
        self.rgba_from(
            format!("{} {}", self.name, label),
            format!("{}_{}", self.key, key),
            |px, x| {
                let mut o = [0u8; 3];
                for k in 0..3 {
                    let v = px.get(ch[k] * w + x).copied().unwrap_or(0);
                    o[k] = if invert[k] { 255 - v } else { v };
                }
                o
            },
        )
    }

    /// A crop of the line (APT's channels A and B) in grey.
    pub fn crop_image(&self, from: usize, width: usize, label: &str, key: &str) -> ImageOut {
        let mut p = Picture::new(&self.key, &self.name, width, 1, self.max_lines);
        p.lines = self
            .lines
            .iter()
            .map(|l| {
                l.as_ref()
                    .map(|v| {
                        v.get(from..(from + width).min(v.len()))
                            .unwrap_or(&[])
                            .to_vec()
                    })
                    .map(|mut v| {
                        v.resize(width, 0);
                        v
                    })
            })
            .collect();
        p.rgba_from(
            format!("{} {}", self.name, label),
            format!("{}_{}", self.key, key),
            |px, x| {
                let v = px.get(x).copied().unwrap_or(0);
                [v, v, v]
            },
        )
    }
}

/// Signal-time publishing cadence: true every `period` samples.
#[derive(Clone, Debug)]
pub struct Every {
    period: u64,
    next: u64,
}

impl Every {
    pub fn new(period: u64) -> Self {
        Every {
            period: period.max(1),
            next: period.max(1),
        }
    }
    pub fn tick(&mut self, now: u64) -> bool {
        if now >= self.next {
            self.next = now + self.period;
            true
        } else {
            false
        }
    }
}

/// "true" or "false".
pub fn parse_bool(v: &str) -> Result<bool> {
    match v {
        "true" => Ok(true),
        "false" => Ok(false),
        _ => Err(Error::Format(format!("\"{v}\": not true or false"))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rng_is_deterministic_and_gaussian() {
        let mut a = Rng::new(5);
        let mut b = Rng::new(5);
        let (mut s, mut s2) = (0.0f64, 0.0f64);
        for _ in 0..20000 {
            let v = a.gauss();
            assert_eq!(v, b.gauss());
            s += v as f64;
            s2 += (v * v) as f64;
        }
        assert!((s / 20000.0).abs() < 0.05);
        assert!((s2 / 20000.0 - 1.0).abs() < 0.05);
    }

    #[test]
    fn picture_cap_and_images() {
        let mut p = Picture::new("k", "K", 4, 2, 3);
        p.set_line(0, &[1, 2, 3, 4, 5, 6, 7, 8]);
        p.set_line(5, &[9; 8]);
        assert_eq!(p.height(), 1);
        let im = p.channel_image(1, "2");
        assert!(im.is_valid());
        assert_eq!(im.rgba[0], 5);
        let im = p.composite([1, 0, 0], [false, false, true], "c", "c");
        assert_eq!(&im.rgba[..4], &[5, 1, 254, 255]);
        let im = p.crop_image(1, 2, "a", "a");
        assert_eq!(im.width, 2);
        assert_eq!(im.rgba[0], 2);
    }
}
