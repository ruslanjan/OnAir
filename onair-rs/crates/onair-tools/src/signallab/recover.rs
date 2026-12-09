// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Stage 3b: symbol recovery. A matched filter for the family, a Gardner
//! timing loop (cubic interpolation) at the estimated rate, then for PSK /
//! QAM a carrier loop (x^M coarse lock and a decision-directed second-order
//! PLL), and a slicer.

use super::classify::{Mod, kmeans1d};
use super::rate::symbol_signal;
use crate::util::{Cf, c64, fft, moving_average, next_pow2};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::ops::{Add, Mul, Sub};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Symbols {
    /// Real slicer: the sampled values.
    pub soft: Vec<f32>,
    /// Complex slicer: the constellation after carrier and timing recovery.
    #[serde(skip)]
    pub points: Vec<Cf>,
    /// Decided symbol index 0..order-1.
    pub sym: Vec<usize>,
    /// Real slicer: level centres, ascending.
    pub levels: Vec<f32>,
    pub order: usize,
    /// rms error vector / rms level.
    pub evm: f64,
    /// Carrier loop: the frequency it settled on (complex) / level offset (real).
    pub residual_hz: f64,
    /// rms timing error, in symbols.
    pub timing_jitter: f64,
}

/// A sample that the timing loop can take: a real or a complex value.
pub trait Sample: Copy + Add<Output = Self> + Sub<Output = Self> + Mul<f32, Output = Self> {
    fn mag2(self) -> f32;
    fn ted(mid: Self, prev: Self, cur: Self) -> f32;
}

impl Sample for f32 {
    fn mag2(self) -> f32 {
        self * self
    }
    fn ted(mid: f32, prev: f32, cur: f32) -> f32 {
        mid * (prev - cur)
    }
}

impl Sample for Cf {
    fn mag2(self) -> f32 {
        self.norm_sqr()
    }
    fn ted(mid: Cf, prev: Cf, cur: Cf) -> f32 {
        (mid.conj() * (prev - cur)).re
    }
}

/// Catmull-Rom interpolation at fractional index `t` (clamped at the ends).
fn interp<T: Sample>(v: &[T], t: f64) -> T {
    let i = t.floor() as i64;
    let u = (t - i as f64) as f32;
    let n = v.len() as i64;
    let at = |k: i64| v[k.clamp(0, n - 1) as usize];
    let (y0, y1, y2, y3) = (at(i - 1), at(i), at(i + 1), at(i + 2));
    let a = y1 * 2.0;
    let b = y2 - y0;
    let c = y0 * 2.0 - y1 * 5.0 + y2 * 4.0 - y3;
    let d = y1 * 3.0 - y0 - y2 * 3.0 + y3;
    (a + b * u + c * (u * u) + d * (u * u * u)) * 0.5
}

/// Gardner timing loop at `sps` samples per symbol, loop bandwidth `bn` per
/// symbol. Returns the symbol samples and the rms timing error.
pub fn gardner<T: Sample>(s: &[T], sps: f64, bn: f64) -> (Vec<T>, f64) {
    let mut out = Vec::new();
    if !(sps >= 1.5) || s.len() < (sps * 8.0) as usize {
        return (out, 0.0);
    }
    let pw = s.iter().map(|v| v.mag2() as f64).sum::<f64>() / s.len() as f64;
    if !(pw > 0.0) || !pw.is_finite() {
        return (out, 0.0);
    }
    // initial phase: the one with the most energy at the symbol instants
    let nph = 16;
    let mut best_e = -1.0;
    let mut ph0 = 0.0;
    let nsym = (s.len() as f64 / sps - 3.0).min(300.0) as i64;
    for k in 0..nph {
        let ph = sps * k as f64 / nph as f64;
        let mut e = 0.0f64;
        for j in 1..nsym {
            e += interp(s, ph + j as f64 * sps).mag2() as f64;
        }
        if e > best_e {
            best_e = e;
            ph0 = ph;
        }
    }
    let zeta = 0.707;
    let th = bn / (zeta + 0.25 / zeta);
    let kd = 3.0;
    let den = 1.0 + 2.0 * zeta * th + th * th;
    let k1 = 4.0 * zeta * th / den / kd;
    let k2 = 4.0 * th * th / den / kd;
    let mut p = ph0 + sps;
    let mut w = 0.0f64;
    let mut ee = 0.0f64;
    let mut ne = 0usize;
    let mut prev = interp(s, ph0);
    out.push(prev);
    while p + 3.0 < s.len() as f64 {
        let tt = sps * (1.0 + w);
        let cur = interp(s, p);
        let mid = interp(s, p - tt / 2.0);
        let mut e = T::ted(mid, prev, cur) as f64 / pw;
        if !e.is_finite() {
            e = 0.0;
        }
        e = e.clamp(-1.0, 1.0);
        w = (w + k2 * e).clamp(-0.05, 0.05);
        out.push(cur);
        prev = cur;
        ee += e * e;
        ne += 1;
        p += tt + sps * k1 * e;
    }
    let jitter = if ne > 0 {
        (ee / ne as f64).sqrt() / kd
    } else {
        0.0
    };
    (out, jitter)
}

/// Root-raised-cosine pulse at `t` symbols, roll-off `a`.
pub fn rrc(t: f64, a: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if a > 0.0 && (t.abs() - 1.0 / (4.0 * a)).abs() < 1e-6 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    ((PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos())
        / (PI * t * (1.0 - 16.0 * a * a * t * t))
}

fn rrc_filter(x: &[Cf], sps: f64, a: f64) -> Vec<Cf> {
    let half = (4.0 * sps).ceil() as i64;
    let mut h: Vec<f32> = (-half..=half)
        .map(|i| rrc(i as f64 / sps, a) as f32)
        .collect();
    let e: f64 = h.iter().map(|v| (*v as f64) * (*v as f64)).sum();
    for v in h.iter_mut() {
        *v = (*v as f64 / e.sqrt()) as f32;
    }
    let n = x.len() as i64;
    (0..n)
        .map(|i| {
            let mut acc = Cf::new(0.0, 0.0);
            for k in -half..=half {
                let j = i - k;
                if j >= 0 && j < n {
                    acc += x[j as usize] * h[(k + half) as usize];
                }
            }
            acc
        })
        .collect()
}

fn ref_rot(m: usize, qam: bool) -> f64 {
    if qam || m == 4 { PI / 4.0 } else { 0.0 }
}

/// The nearest constellation point and its index.
fn decide(z: Cf, m: usize, qam: bool) -> (Cf, usize) {
    if qam {
        let i = (((z.re + 3.0) / 2.0).round() as i64).clamp(0, 3);
        let q = (((z.im + 3.0) / 2.0).round() as i64).clamp(0, 3);
        return (
            Cf::new((2 * i - 3) as f32, (2 * q - 3) as f32),
            (i * 4 + q) as usize,
        );
    }
    let m = m.max(1);
    let r = ref_rot(m, false);
    let st = 2.0 * PI / m as f64;
    let mut k = ((z.arg() as f64 - r) / st).round() as i64;
    if !(-1_000_000..=1_000_000).contains(&k) {
        k = 0;
    }
    let k = k.rem_euclid(m as i64) as usize;
    (Cf::from_polar(1.0, (r + st * k as f64) as f32), k)
}

fn gray(k: usize) -> usize {
    k ^ (k >> 1)
}

fn pow_norm(z: Complex64, m: usize, keep: i32) -> Complex64 {
    let mut p = Complex64::new(1.0, 0.0);
    for _ in 0..m {
        p *= z;
    }
    p / z.norm().powi(m as i32 - keep).max(1e-12)
}

/// Carrier recovery: coarse from the x^M line, then a decision-directed
/// second-order PLL for M-PSK (M = 2/4/8) or 16-QAM. Returns the points and
/// the frequency it settled on, cycles per symbol.
pub fn carrier_recover(sym: &[Cf], m: usize, qam: bool) -> (Vec<Cf>, f64) {
    let mut z = sym.to_vec();
    if z.is_empty() {
        return (z, 0.0);
    }
    let pw = z.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / z.len() as f64;
    let g = if pw > 0.0 {
        ((if qam { 10.0 } else { 1.0 }) / pw).sqrt() as f32
    } else {
        1.0
    };
    for v in z.iter_mut() {
        *v *= g;
    }
    let mm = if qam { 4 } else { m.max(1) };
    let n = (next_pow2(z.len()) * 4).min(65536);
    let mut b = vec![Complex64::new(0.0, 0.0); n];
    for i in 0..z.len().min(n) {
        b[i] = pow_norm(c64(z[i]), mm, 1);
    }
    fft(&mut b, false);
    let mut pk = 0;
    for i in 1..n {
        if b[i].norm_sqr() > b[pk].norm_sqr() {
            pk = i;
        }
    }
    let mut fb = pk as f64;
    if fb >= n as f64 / 2.0 {
        fb -= n as f64;
    }
    let f0 = fb / n as f64 / mm as f64;
    let mut acc = Complex64::new(0.0, 0.0);
    for (i, v) in z.iter().enumerate().take(64) {
        let q = c64(*v) * Complex64::from_polar(1.0, -2.0 * PI * f0 * i as f64);
        acc += pow_norm(q, mm, 1);
    }
    let mut ph = (acc.arg() - mm as f64 * ref_rot(m, qam)) / mm as f64;
    let mut w = 2.0 * PI * f0;
    let (al, be) = (0.08, 0.0016);
    let mut o = Vec::with_capacity(z.len());
    for v in &z {
        let r = *v * Cf::from_polar(1.0, -ph as f32);
        let (d, _) = decide(r, m, qam);
        let mut e = (r * d.conj()).arg() as f64;
        if !e.is_finite() {
            e = 0.0;
        }
        o.push(r);
        w += be * e;
        ph += w + al * e;
        if ph.abs() > 1e6 {
            ph %= 2.0 * PI;
        }
    }
    (o, w / (2.0 * PI))
}

pub fn recover_symbols(x: &[Cf], fs: f64, baud: f64, m: Mod, order: usize) -> Symbols {
    let mut s = Symbols {
        order: order.max(2),
        ..Default::default()
    };
    if !(baud > 0.0) || fs / baud < 1.5 || x.len() < 32 {
        return s;
    }
    let sps = fs / baud;
    if m == Mod::Psk || m == Mod::Qam {
        let qam = m == Mod::Qam;
        if qam {
            s.order = 16;
        }
        let y = rrc_filter(x, sps, 0.35);
        let (t, j) = gardner(&y, sps, 0.01);
        s.timing_jitter = j;
        let (pts, f) = carrier_recover(&t, s.order, qam);
        s.points = pts;
        s.residual_hz = f * baud;
        let (mut ee, mut rr) = (0.0f64, 0.0f64);
        for (i, p) in s.points.iter().enumerate() {
            let (d, k) = decide(*p, s.order, qam);
            s.sym.push(k);
            if i >= s.points.len() / 10 {
                ee += (p - d).norm_sqr() as f64;
                rr += d.norm_sqr() as f64;
            }
        }
        s.evm = if rr > 0.0 { (ee / rr).sqrt() } else { 0.0 };
        return s;
    }
    let mut v = symbol_signal(x, fs, m);
    let frac = if m == Mod::Ook || m == Mod::Ask {
        0.8
    } else {
        0.7
    };
    v = moving_average(&v, ((sps * frac).round() as usize).max(1));
    let c2 = kmeans1d(&v, 2, 25);
    let mid = 0.5 * (c2[0] + c2[1]);
    for q in v.iter_mut() {
        *q -= mid;
    }
    let (soft, j) = gardner(&v, sps, 0.01);
    s.soft = soft;
    s.timing_jitter = j;
    s.levels = kmeans1d(&s.soft, s.order, 25);
    s.residual_hz = mid as f64;
    let span = s.levels[s.levels.len() - 1] - s.levels[0];
    let mut ee = 0.0f64;
    for &q in &s.soft {
        let mut k = 0;
        for i in 1..s.order {
            if (q - s.levels[i]).abs() < (q - s.levels[k]).abs() {
                k = i;
            }
        }
        s.sym.push(k);
        ee += ((q - s.levels[k]) as f64).powi(2);
    }
    let rr = (span as f64).powi(2) / 4.0 * s.soft.len() as f64;
    s.evm = if rr > 0.0 { (ee / rr).sqrt() } else { 0.0 };
    s
}

/// Symbols to bits: PSK / QAM Gray, FSK / ASK natural or Gray by level
/// index, the MSB of each symbol first.
pub fn symbols_to_bits(s: &Symbols, m: Mod, g: bool) -> Vec<u8> {
    let mut b = Vec::with_capacity(s.sym.len() * 2);
    if m == Mod::Qam {
        for &k in &s.sym {
            let i = gray(k / 4);
            let q = gray(k % 4);
            b.extend_from_slice(&[
                ((i >> 1) & 1) as u8,
                (i & 1) as u8,
                ((q >> 1) & 1) as u8,
                (q & 1) as u8,
            ]);
        }
        return b;
    }
    let mut nb = 0;
    while (1usize << nb) < s.order {
        nb += 1;
    }
    let nb = nb.max(1);
    for &k in &s.sym {
        let v = if g || m == Mod::Psk { gray(k) } else { k };
        for i in (0..nb).rev() {
            b.push(((v >> i) & 1) as u8);
        }
    }
    b
}
