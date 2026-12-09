// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Low-pass filter, symbol levels and the sync pattern search.

use super::*;

/// Windowed-sinc (Blackman) low-pass, cutoff `cut_hz` each side.
pub(super) fn lowpass(z: &[Complex32], rate: f64, cut_hz: f64) -> Vec<Complex32> {
    if z.is_empty() || cut_hz <= 0.0 || cut_hz >= rate * 0.45 {
        return z.to_vec();
    }
    let fc = cut_hz / rate;
    let taps = ((6.0 / fc) as usize | 1).clamp(31, 511);
    let mut h = vec![0f32; taps];
    let mut hs = 0.0;
    for (i, hv) in h.iter_mut().enumerate() {
        let t = i as f64 - (taps - 1) as f64 / 2.0;
        let sn = if t == 0.0 {
            2.0 * fc
        } else {
            (2.0 * PI * fc * t).sin() / (PI * t)
        };
        let x = i as f64 / (taps - 1) as f64;
        let w = 0.42 - 0.5 * (2.0 * PI * x).cos() + 0.08 * (4.0 * PI * x).cos();
        *hv = (sn * w) as f32;
        hs += sn * w;
    }
    for v in h.iter_mut() {
        *v = (f64::from(*v) / hs) as f32;
    }
    let mut y = vec![Complex32::new(0.0, 0.0); z.len()];
    let half = taps / 2;
    for i in half..z.len().saturating_sub(half) {
        let mut acc = Complex32::new(0.0, 0.0);
        for (j, &hv) in h.iter().enumerate() {
            acc += z[i - half + j] * hv;
        }
        y[i] = acc;
    }
    y
}

pub(super) fn quantile(v: &[f64], q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    s[((s.len() - 1) as f64 * q) as usize]
}

pub(super) struct Levels {
    pub(super) s: Vec<f32>,
    pub(super) unit_rad: f64,
    pub(super) eye: f64,
    pub(super) mid: f64,
}

#[allow(clippy::needless_range_loop)]
pub(super) fn levels(z: &[Complex32], rate: f64, baud: f64, two_level: bool) -> Option<Levels> {
    let n = z.len();
    let t = rate / baud;
    if n < 64 {
        return None;
    }
    let mut ph = vec![0f64; n];
    let mut cpw = vec![0f64; n + 1];
    cpw[1] = f64::from(z[0].norm_sqr());
    for i in 1..n {
        let d = z[i] * z[i - 1].conj();
        ph[i] = ph[i - 1] + f64::from(d.im).atan2(f64::from(d.re));
        cpw[i + 1] = cpw[i] + f64::from(z[i].norm_sqr());
    }
    let at = |x: f64| -> f64 {
        let i = x as usize;
        if i + 1 >= n {
            return ph[n - 1];
        }
        let f = x - i as f64;
        ph[i] * (1.0 - f) + ph[i + 1] * f
    };
    let nsym = ((n as f64 - 2.0 * t - 2.0) / t) as usize;
    if nsym < 64 {
        return None;
    }
    let sp: Vec<f64> = (0..nsym)
        .map(|k| {
            let a = (k as f64 * t) as usize;
            let b = (((k + 1) as f64 * t) as usize + 1).min(n);
            (cpw[b] - cpw[a]) / (b - a).max(1) as f64
        })
        .collect();
    let on = quantile(&sp, 0.9);
    let gate = 0.15 * on;
    let mut s = vec![f32::NAN; nsym];
    let (mut eye_num, mut eye_den) = (0.0, 0.0);
    let mut units = Vec::new();
    let mut b0 = 0;
    while b0 < nsym {
        let b1 = (b0 + BLOCK).min(nsym);
        let valid = (b0..b1).filter(|&k| sp[k] >= gate && sp[k] > 0.0).count();
        if valid < (b1 - b0) / 4 || valid == 0 {
            b0 = b1;
            continue;
        }
        let mut best = -1.0;
        let mut bp = 0;
        let mut mean_e = 0.0;
        for p in 0..PHASES {
            let off = t * p as f64 / PHASES as f64;
            let (mut s1, mut s2, mut c) = (0.0, 0.0, 0.0);
            for k in b0..b1 {
                if sp[k] < gate {
                    continue;
                }
                let x = k as f64 * t + off;
                let y = at(x + t) - at(x);
                s1 += y;
                s2 += y * y;
                c += 1.0;
            }
            let m = s1 / c;
            let e = s2 / c - m * m;
            mean_e += e / PHASES as f64;
            if e > best {
                best = e;
                bp = p;
            }
        }
        eye_num += best * valid as f64;
        eye_den += mean_e * valid as f64;
        let off = t * bp as f64 / PHASES as f64;
        let y: Vec<f64> = (b0..b1)
            .map(|k| at(k as f64 * t + off + t) - at(k as f64 * t + off))
            .collect();
        let on_k: Vec<usize> = (b0..b1).filter(|&k| sp[k] >= gate).collect();
        let dc = on_k.iter().map(|&k| y[k - b0]).sum::<f64>() / on_k.len() as f64;
        let a1 = on_k.iter().map(|&k| (y[k - b0] - dc).abs()).sum::<f64>() / on_k.len() as f64;
        let unit = if two_level { a1 } else { a1 / 2.0 };
        if unit > 1e-9 {
            units.push(unit);
            for &k in &on_k {
                s[k] = ((y[k - b0] - dc) / unit) as f32;
            }
        }
        b0 = b1;
    }
    let (mut nm, mut nv) = (0usize, 0usize);
    for v in s.iter().filter(|v| !v.is_nan()) {
        nv += 1;
        let a = v.abs();
        nm += usize::from(a > 1.5 && a < 2.5);
    }
    Some(Levels {
        s,
        unit_rad: quantile(&units, 0.5),
        eye: if eye_den > 0.0 {
            eye_num / eye_den
        } else {
            0.0
        },
        mid: if nv > 0 { nm as f64 / nv as f64 } else { 0.0 },
    })
}

pub(super) fn sym_err(
    s: &[f32],
    i: usize,
    p: &[i8],
    two_level: bool,
    pol: f32,
    strict: bool,
) -> usize {
    let (lo, hi) = if strict { (2.0, 2.0) } else { (1.3, 2.7) };
    let mut e = 0;
    for (j, &q) in p.iter().enumerate() {
        let v = s[i + j] * pol;
        if v.is_nan() || (v > 0.0) != (q > 0) {
            e += 1;
            continue;
        }
        if two_level {
            continue;
        }
        let a = v.abs();
        if if q.abs() == 3 { a < lo } else { a > hi } {
            e += 1;
        }
    }
    e
}

pub(super) struct Hits {
    pub(super) n: usize,
    pub(super) pol: f32,
    pub(super) errs: Vec<usize>,
}

pub(super) fn search(s: &[f32], pt: &Pattern) -> Hits {
    let mut best = Hits {
        n: 0,
        pol: 1.0,
        errs: Vec::new(),
    };
    let l = pt.p.len();
    if s.len() < l + 1 {
        return best;
    }
    let strict = l < 16;
    let max_err = if strict { usize::from(l >= 11) } else { l / 8 };
    for pol in [1.0f32, -1.0] {
        let mut at: Vec<i64> = Vec::new();
        let mut er: Vec<usize> = Vec::new();
        for i in 0..=s.len() - l {
            let e = sym_err(s, i, &pt.p, pt.two_level, pol, strict);
            if e > max_err {
                continue;
            }
            if let (Some(a), Some(r)) = (at.last_mut(), er.last_mut())
                && i as i64 - *a < l as i64
            {
                if e < *r {
                    *a = i as i64;
                    *r = e;
                }
                continue;
            }
            at.push(i as i64);
            er.push(e);
        }
        let mut h = Hits {
            n: 0,
            pol,
            errs: Vec::new(),
        };
        if pt.period > 0 {
            let tol = if strict { 1 } else { 2 };
            for a in 0..at.len() {
                let ok = (0..at.len()).any(|b| {
                    if a == b {
                        return false;
                    }
                    let d = (at[a] - at[b]).abs();
                    let q = (d + pt.period / 2) / pt.period;
                    (1..=16).contains(&q) && (d - q * pt.period).abs() <= tol
                });
                if ok {
                    h.n += 1;
                    h.errs.push(er[a]);
                }
            }
        } else {
            h.n = at.len();
            h.errs = er;
        }
        if h.n > best.n {
            best = h;
        }
    }
    best
}
