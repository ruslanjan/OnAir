// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The measurement: symbol timing, carrier recovery and the MER of one block.

use super::*;

pub(super) fn cpow(z: C32, m: i32) -> C32 {
    let mut r = z;
    for _ in 1..m {
        r *= z;
    }
    r
}

pub(super) fn name(m: i32) -> &'static str {
    match m {
        2 => "BPSK",
        4 => "QPSK",
        8 => "8-PSK",
        _ => "?",
    }
}

#[derive(Clone, Default)]
pub(super) struct Meas {
    pub(super) ok: bool,
    pub(super) m: i32,
    pub(super) mer: f64,
    pub(super) evm: f64,
    pub(super) baud: f64,
    pub(super) fc: f64,
    pub(super) alpha: f64,
    pub(super) n_sym: usize,
    pub(super) syms: Vec<C32>,
}

pub(super) fn median(v: &[f32]) -> f32 {
    if v.is_empty() {
        return 1e-30;
    }
    let mut s = v.to_vec();
    let m = s.len() / 2;
    s.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
    s[m].max(1e-30)
}

/// Fractional peak position with a parabola through the log power of three bins.
pub(super) fn refine(p: &[f32], k: usize) -> f64 {
    let n = p.len();
    let a = (p[(k + n - 1) % n] as f64 + 1e-30).ln();
    let b = (p[k] as f64 + 1e-30).ln();
    let c = (p[(k + 1) % n] as f64 + 1e-30).ln();
    let den = a - 2.0 * b + c;
    k as f64
        + if den < -1e-12 {
            0.5 * (a - c) / den
        } else {
            0.0
        }
}

/// Catmull-Rom cubic interpolation; `pos` must be at least 1 and at most len - 3.
pub(super) fn interp(y: &[C32], pos: f64) -> C32 {
    let i = pos.floor() as usize;
    let u = (pos - i as f64) as f32;
    let (p0, p1, p2, p3) = (y[i - 1], y[i], y[i + 1], y[i + 2]);
    let a1 = -p0 + p2;
    let a2 = p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3;
    let a3 = -p0 + p1 * 3.0 - p2 * 3.0 + p3;
    (p1 * 2.0 + a1 * u + a2 * (u * u) + a3 * (u * u * u)) * 0.5
}

/// Root-raised-cosine pulse at t symbols.
pub fn rrc(t: f64, alpha: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - alpha + 4.0 * alpha / PI;
    }
    if ((4.0 * alpha * t).abs() - 1.0).abs() < 1e-7 {
        return alpha / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * alpha)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * alpha)).cos());
    }
    ((PI * t * (1.0 - alpha)).sin() + 4.0 * alpha * t * (PI * t * (1.0 + alpha)).cos())
        / (PI * t * (1.0 - (4.0 * alpha * t).powi(2)))
}

pub(super) fn measure(r: &[C32], sps: f64, alpha: f64, m: i32) -> Meas {
    let mut res = Meas::default();
    let half = (3.0 * sps).ceil() as usize;
    let mut h: Vec<f32> = (0..=2 * half)
        .map(|i| rrc((i as f64 - half as f64) / sps, alpha) as f32)
        .collect();
    let en: f64 = h.iter().map(|v| (*v as f64).powi(2)).sum();
    h.iter_mut().for_each(|v| *v /= en.sqrt() as f32);
    let n = r.len();
    if n < 8 * half + 16 {
        return res;
    }
    let mut y = vec![C32::default(); n];
    for i in half..n - half {
        let mut a = C32::default();
        for (j, hv) in h.iter().enumerate() {
            a += r[i + j - half] * *hv;
        }
        y[i] = a;
    }
    let i0 = (2 * half) as f64;
    let i1 = (n - 2 * half - 4) as f64;
    let (mut best_e, mut tau0) = (-1.0, 0.0);
    for s in 0..16 {
        let tau = i0 + sps * s as f64 / 16.0;
        let (mut e, mut c) = (0.0, 0);
        let mut p = tau;
        while p < tau + 300.0 * sps && p < i1 {
            e += interp(&y, p).norm_sqr() as f64;
            c += 1;
            p += sps;
        }
        if c > 0 && e / c as f64 > best_e {
            best_e = e / c as f64;
            tau0 = tau;
        }
    }
    let mut sym = Vec::with_capacity((n as f64 / sps) as usize + 2);
    let (mut pos, mut integ, mut pw) = (tau0, 0.0, best_e);
    let (kp, ki) = (0.02, 0.0001);
    let mut prev = interp(&y, pos);
    pos += sps;
    while pos < i1 && pos > sps {
        let cur = interp(&y, pos);
        let mid = interp(&y, pos - sps / 2.0);
        pw = 0.99 * pw + 0.01 * cur.norm_sqr() as f64;
        let err = (mid.conj() * (cur - prev)).re as f64 / pw.max(1e-9);
        integ += ki * err;
        pos += (sps - kp * err - integ).clamp(0.5 * sps, 1.5 * sps);
        sym.push(cur);
        prev = cur;
    }
    let ns = sym.len();
    if ns < 400 {
        return res;
    }
    let mut acc = C32::default();
    for s in sym.iter().skip(ns / 8).take(300) {
        let a = s.norm();
        if a > 1e-9 {
            acc += cpow(s / a, m);
        }
    }
    let mut th = acc.arg() as f64 / m as f64;
    let mut fr = 0.0;
    let amp = sym.iter().map(|s| s.norm() as f64).sum::<f64>() / ns as f64;
    if !(amp > 0.0) {
        return res;
    }
    let (mu1, mu2) = (0.05, 0.0008);
    let mut z = vec![C32::default(); ns];
    let mut d = vec![C32::default(); ns];
    for k in 0..ns {
        let v = sym[k] / amp as f32 * C32::new((-th).cos() as f32, (-th).sin() as f32);
        let ph = v.arg() as f64;
        let kq = (ph * m as f64 / (2.0 * PI)).round();
        let id = kq * 2.0 * PI / m as f64;
        let ideal = C32::new(id.cos() as f32, id.sin() as f32);
        let e = (v * ideal.conj()).arg() as f64;
        fr += mu2 * e;
        th += mu1 * e + fr;
        z[k] = v;
        d[k] = ideal;
    }
    let (mut s_ideal, mut s_cross) = (0.0, 0.0);
    for k in ns / 4..ns {
        s_ideal += d[k].norm_sqr() as f64;
        s_cross += (z[k] * d[k].conj()).re as f64;
    }
    let used = ns - ns / 4;
    let g = s_cross / s_ideal.max(1e-12);
    let s_err: f64 = (ns / 4..ns)
        .map(|k| (z[k] - d[k] * g as f32).norm_sqr() as f64)
        .sum();
    if used < 200 || !(s_err > 0.0) {
        return res;
    }
    res.ok = true;
    res.mer = 10.0 * (g * g * s_ideal / s_err).log10();
    res.evm = 100.0 * (s_err / (g * g * s_ideal)).sqrt();
    res.n_sym = used;
    let keep = ns.saturating_sub(MER_SYMBOLS).max(ns / 4);
    res.syms = z[keep..].iter().map(|v| v / g.max(1e-9) as f32).collect();
    res
}
