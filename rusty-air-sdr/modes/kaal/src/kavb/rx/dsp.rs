// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signal helpers of the receiver: interpolation, the matched filter and the pilot phase fit.

use super::*;

pub(super) fn cexpj(a: f64) -> Complex32 {
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

pub(super) fn interp(m: &[Complex32], x: f64) -> Complex32 {
    if !x.is_finite() {
        return Complex32::new(0.0, 0.0);
    }
    let i = x.floor() as i64;
    if i < 1 || i + 2 >= m.len() as i64 {
        return Complex32::new(0.0, 0.0);
    }
    let mu = (x - i as f64) as f32;
    let i = i as usize;
    let cm1 = -mu * (mu - 1.0) * (mu - 2.0) / 6.0;
    let c0 = (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0;
    let c1 = -(mu + 1.0) * mu * (mu - 2.0) / 2.0;
    let c2 = (mu + 1.0) * mu * (mu - 1.0) / 6.0;
    m[i - 1] * cm1 + m[i] * c0 + m[i + 1] * c1 + m[i + 2] * c2
}

fn mf_taps() -> &'static [f32] {
    static T: OnceLock<Vec<f32>> = OnceLock::new();
    T.get_or_init(|| rrc().iter().map(|v| v / (SPS as f32).sqrt()).collect())
}

pub(super) fn filter_range(x: &[Complex32], y: &mut [Complex32], from: usize, to: usize) {
    let h = mf_taps();
    let len = x.len();
    for n in from..to.min(y.len()) {
        let mut acc = Complex32::new(0.0, 0.0);
        let i0 = HALF.saturating_sub(n);
        let i1 = h.len().min(len + HALF - n);
        for i in i0..i1 {
            acc += x[n + i - HALF] * h[i];
        }
        y[n] = acc;
    }
}

pub(super) struct Fit {
    pub(super) a: f64,
    pub(super) phi0: f64,
    pub(super) w: f64,
    pub(super) res: f64,
}

impl Fit {
    pub(super) fn gain(&self, k: usize) -> Complex32 {
        cexpj(self.phi0 + self.w * k as f64) * self.a as f32
    }
}

pub(super) fn pilot_fit(s: &[Complex32], p: &Profile) -> Fit {
    let zc = preamble();
    let rm = region_map(p.data_syms);
    let base = PREAMBLE_SYMS + HEADER_CODED_BITS;
    let mut v: Vec<Complex64> = Vec::with_capacity(PREAMBLE_SYMS + rm.pilot.len());
    let mut pos: Vec<f64> = Vec::with_capacity(v.capacity());
    for k in 0..PREAMBLE_SYMS {
        let t = s[k] * zc[k].conj();
        v.push(Complex64::new(f64::from(t.re), f64::from(t.im)));
        pos.push(k as f64);
    }
    for (i, &j) in rm.pilot.iter().enumerate() {
        let t = s.get(base + j).copied().unwrap_or_default() * pilot_value(i);
        v.push(Complex64::new(f64::from(t.re), f64::from(t.im)));
        pos.push((base + j) as f64);
    }
    let mut dacc = Complex64::new(0.0, 0.0);
    for i in PREAMBLE_SYMS..v.len() - 1 {
        if pos[i + 1] - pos[i] == 16.0 {
            dacc += v[i + 1] * v[i].conj();
        }
    }
    let wc = dacc.arg() / 16.0;
    const STEP: f64 = 0.00025;
    const NSTEPS: i64 = 120;
    let nv = v.len();
    let mut a: Vec<Complex64> = (0..nv)
        .map(|t| v[t] * Complex64::from_polar(1.0, -(wc - NSTEPS as f64 * STEP) * pos[t]))
        .collect();
    let st: Vec<Complex64> = (0..nv)
        .map(|t| Complex64::from_polar(1.0, -STEP * pos[t]))
        .collect();
    let mut mets = vec![0f64; (2 * NSTEPS + 1) as usize];
    let (mut best_m, mut best_w, mut bi) = (-1.0, wc, 0usize);
    for i in -NSTEPS..=NSTEPS {
        let mut acc = Complex64::new(0.0, 0.0);
        for t in 0..nv {
            acc += a[t];
            a[t] *= st[t];
        }
        let m = acc.norm();
        let idx = (i + NSTEPS) as usize;
        mets[idx] = m;
        if m > best_m {
            best_m = m;
            best_w = wc + i as f64 * STEP;
            bi = idx;
        }
    }
    if bi > 0 && bi < mets.len() - 1 {
        let (m0, m1, m2) = (mets[bi - 1], mets[bi], mets[bi + 1]);
        let den = m0 - 2.0 * m1 + m2;
        if den < -1e-12 {
            best_w += STEP * 0.5 * (m0 - m2) / den;
        }
    }
    let acc: Complex64 = (0..nv)
        .map(|t| v[t] * Complex64::from_polar(1.0, -best_w * pos[t]))
        .sum();
    let mut f = Fit {
        a: (acc.norm() / nv as f64).max(1e-6),
        phi0: acc.arg(),
        w: best_w,
        res: 0.0,
    };
    let mut res = 0.0;
    for t in 0..nv {
        let g = f.gain(pos[t] as usize);
        res += (v[t] - Complex64::new(f64::from(g.re), f64::from(g.im))).norm_sqr();
    }
    f.res = res / nv as f64;
    f
}

pub(super) fn solve(
    mut a: Vec<Complex64>,
    mut b: Vec<Complex64>,
    n: usize,
) -> Option<Vec<Complex64>> {
    for c in 0..n {
        let mut piv = c;
        for r in c + 1..n {
            if a[r * n + c].norm() > a[piv * n + c].norm() {
                piv = r;
            }
        }
        if a[piv * n + c].norm() < 1e-12 {
            return None;
        }
        if piv != c {
            for k in 0..n {
                a.swap(c * n + k, piv * n + k);
            }
            b.swap(c, piv);
        }
        for r in c + 1..n {
            let m = a[r * n + c] / a[c * n + c];
            for k in c..n {
                let v = a[c * n + k];
                a[r * n + k] -= m * v;
            }
            let v = b[c];
            b[r] -= m * v;
        }
    }
    let mut x = vec![Complex64::new(0.0, 0.0); n];
    for r in (0..n).rev() {
        let mut acc = b[r];
        for k in r + 1..n {
            acc -= a[r * n + k] * x[k];
        }
        x[r] = acc / a[r * n + r];
    }
    Some(x)
}
