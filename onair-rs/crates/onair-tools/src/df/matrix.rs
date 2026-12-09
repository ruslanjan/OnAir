// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Array {
    pub fn n(&self) -> usize {
        self.pos.len()
    }
    /// Uniform circular array: `n` elements on a circle, element 0 at
    /// `orientation_deg` (clockwise from north).
    pub fn uca(n: usize, radius: f64, orientation_deg: f64) -> Array {
        let pos = (0..n)
            .map(|i| {
                let th = (orientation_deg + 360.0 * i as f64 / n as f64) * D2R;
                [radius * th.sin(), radius * th.cos()]
            })
            .collect();
        Array {
            pos,
            ..Default::default()
        }
    }
    /// Uniform linear array along an axis at `orientation_deg`.
    pub fn ula(n: usize, spacing: f64, orientation_deg: f64) -> Array {
        let o = orientation_deg * D2R;
        let pos = (0..n)
            .map(|i| {
                let d = (i as f64 - (n as f64 - 1.0) / 2.0) * spacing;
                [d * o.sin(), d * o.cos()]
            })
            .collect();
        Array {
            pos,
            is_ula: true,
            spacing,
        }
    }
    pub fn custom(pos: Vec<[f64; 2]>) -> Array {
        Array {
            pos,
            ..Default::default()
        }
    }
    /// The UCA radius that gives `spacing_wl` wavelengths between neighbours.
    pub fn uca_radius_for_spacing(n: usize, wavelength: f64, spacing_wl: f64) -> f64 {
        spacing_wl * wavelength / (2.0 * (PI / n.max(2) as f64).sin())
    }
}

impl CMat {
    pub fn new(n: usize) -> CMat {
        CMat {
            n,
            a: vec![Cd::default(); n * n],
        }
    }
    pub fn at(&self, r: usize, c: usize) -> Cd {
        self.a[r * self.n + c]
    }
    pub fn at_mut(&mut self, r: usize, c: usize) -> &mut Cd {
        &mut self.a[r * self.n + c]
    }
}

/// The steering vector for a plane wave from `bearing_deg`.
pub fn steering(arr: &Array, wavelength: f64, bearing_deg: f64) -> Vec<Cd> {
    let th = bearing_deg * D2R;
    let (ux, uy) = (th.sin(), th.cos());
    let k = 2.0 * PI / wavelength;
    arr.pos
        .iter()
        .map(|p| Cd::from_polar(1.0, k * (p[0] * ux + p[1] * uy)))
        .collect()
}

/// Snapshots x[channel][t] to the sample covariance X X^H / T.
pub fn covariance(x: &[Vec<Cd>]) -> CMat {
    let n = x.len();
    let mut r = CMat::new(n);
    let t = x.iter().map(|c| c.len()).min().unwrap_or(0);
    if n == 0 || t == 0 {
        return r;
    }
    for i in 0..n {
        for j in i..n {
            let mut s = Cd::default();
            for k in 0..t {
                s += x[i][k] * x[j][k].conj();
            }
            s /= t as f64;
            *r.at_mut(i, j) = s;
            *r.at_mut(j, i) = s.conj();
        }
    }
    r
}

/// (R + J R* J) / 2: decorrelates a coherent multipath pair.
pub fn forward_backward(r: &CMat) -> CMat {
    let n = r.n;
    let mut o = CMat::new(n);
    for i in 0..n {
        for j in 0..n {
            *o.at_mut(i, j) = 0.5 * (r.at(i, j) + r.at(n - 1 - i, n - 1 - j).conj());
        }
    }
    o
}

/// ULA only: the mean covariance of the sliding sub-arrays of size `m`.
pub fn spatial_smooth(r: &CMat, m: usize) -> CMat {
    let n = r.n;
    if m == 0 || m >= n {
        return r.clone();
    }
    let l = n - m + 1;
    let mut o = CMat::new(m);
    for s in 0..l {
        for i in 0..m {
            for j in 0..m {
                *o.at_mut(i, j) += r.at(s + i, s + j) / l as f64;
            }
        }
    }
    o
}

/// Hermitian eigen decomposition (complex Jacobi): eigenvalues descending,
/// `vecs[k]` the k-th unit eigenvector.
pub fn eigh(r: &CMat) -> (Vec<f64>, Vec<Vec<Cd>>) {
    let n = r.n;
    let mut a = r.clone();
    let mut v = CMat::new(n);
    for i in 0..n {
        *v.at_mut(i, i) = Cd::new(1.0, 0.0);
    }
    for _sweep in 0..60 {
        let (mut off, mut diag) = (0.0, 0.0);
        for i in 0..n {
            for j in 0..n {
                if i == j {
                    diag += a.at(i, j).norm_sqr();
                } else {
                    off += a.at(i, j).norm_sqr();
                }
            }
        }
        if !(off > 1e-26 * (diag + 1e-300)) {
            break;
        }
        for p in 0..n.saturating_sub(1) {
            for q in p + 1..n {
                let m = a.at(p, q).norm();
                if m < 1e-300 {
                    continue;
                }
                let e = a.at(p, q) / m;
                let th = 0.5 * (2.0 * m).atan2(a.at(p, p).re - a.at(q, q).re);
                let (c, s) = (th.cos(), th.sin());
                let ec = e.conj();
                // A J (columns p, q), then J^H A (rows p, q), then V J.
                for i in 0..n {
                    let (ap, aq) = (a.at(i, p), a.at(i, q));
                    *a.at_mut(i, p) = ap * c + aq * ec * s;
                    *a.at_mut(i, q) = -ap * s + aq * ec * c;
                    let (vp, vq) = (v.at(i, p), v.at(i, q));
                    *v.at_mut(i, p) = vp * c + vq * ec * s;
                    *v.at_mut(i, q) = -vp * s + vq * ec * c;
                }
                for j in 0..n {
                    let (ap, aq) = (a.at(p, j), a.at(q, j));
                    *a.at_mut(p, j) = ap * c + aq * e * s;
                    *a.at_mut(q, j) = -ap * s + aq * e * c;
                }
            }
        }
    }
    let mut idx: Vec<usize> = (0..n).collect();
    idx.sort_by(|&x, &y| a.at(y, y).re.total_cmp(&a.at(x, x).re));
    let vals = idx.iter().map(|&k| a.at(k, k).re).collect();
    let vecs = idx
        .iter()
        .map(|&k| (0..n).map(|i| v.at(i, k)).collect())
        .collect();
    (vals, vecs)
}

/// Solve A x = b (Gauss with partial pivots). None when singular.
pub fn solve(mut a: CMat, mut b: Vec<Cd>) -> Option<Vec<Cd>> {
    let n = a.n;
    if b.len() != n {
        return None;
    }
    for c in 0..n {
        let mut p = c;
        for i in c + 1..n {
            if a.at(i, c).norm() > a.at(p, c).norm() {
                p = i;
            }
        }
        if !(a.at(p, c).norm() >= 1e-300) {
            return None;
        }
        if p != c {
            for j in 0..n {
                a.a.swap(p * n + j, c * n + j);
            }
            b.swap(p, c);
        }
        for i in c + 1..n {
            let f = a.at(i, c) / a.at(c, c);
            for j in c..n {
                let v = a.at(c, j);
                *a.at_mut(i, j) -= f * v;
            }
            let bc = b[c];
            b[i] -= f * bc;
        }
    }
    let mut x = vec![Cd::default(); n];
    for i in (0..n).rev() {
        let mut s = b[i];
        for j in i + 1..n {
            s -= a.at(i, j) * x[j];
        }
        x[i] = s / a.at(i, i);
    }
    Some(x)
}

pub(super) fn inverse(a: &CMat) -> Option<CMat> {
    let n = a.n;
    let mut inv = CMat::new(n);
    for c in 0..n {
        let mut e = vec![Cd::default(); n];
        e[c] = Cd::new(1.0, 0.0);
        let x = solve(a.clone(), e)?;
        for i in 0..n {
            *inv.at_mut(i, c) = x[i];
        }
    }
    Some(inv)
}

// ------------------------------------------------------------------ circular statistics

pub fn wrap360(d: f64) -> f64 {
    if !d.is_finite() {
        return 0.0;
    }
    let mut d = d % 360.0;
    if d < 0.0 {
        d += 360.0;
    }
    if d >= 360.0 { 0.0 } else { d }
}

pub fn wrap180(d: f64) -> f64 {
    let d = wrap360(d);
    if d > 180.0 { d - 360.0 } else { d }
}

/// a - b in (-180, 180].
pub fn ang_diff(a: f64, b: f64) -> f64 {
    wrap180(a - b)
}

fn circ_sums(d: &[f64], w: Option<&[f64]>) -> (f64, f64, f64) {
    let (mut c, mut s, mut tw) = (0.0, 0.0, 0.0);
    for (i, x) in d.iter().enumerate() {
        let ww = w.and_then(|w| w.get(i).copied()).unwrap_or(1.0);
        c += ww * (x * D2R).cos();
        s += ww * (x * D2R).sin();
        tw += ww;
    }
    (c, s, tw)
}

/// The mean resultant length, 0..1.
pub fn circ_resultant(d: &[f64], w: Option<&[f64]>) -> f64 {
    let (c, s, tw) = circ_sums(d, w);
    if tw > 0.0 { c.hypot(s) / tw } else { 0.0 }
}

pub fn circ_mean(d: &[f64], w: Option<&[f64]>) -> f64 {
    let (c, s, _) = circ_sums(d, w);
    wrap360(s.atan2(c) / D2R)
}

/// Degrees, sqrt(-2 ln R).
pub fn circ_std(d: &[f64]) -> f64 {
    let r = circ_resultant(d, None).clamp(1e-12, 1.0);
    (-2.0 * r.ln()).sqrt() / D2R
}

impl BearingAverager {
    pub fn new(window: usize) -> BearingAverager {
        BearingAverager {
            win: window.max(1),
            b: Default::default(),
            w: Default::default(),
        }
    }
    pub fn add(&mut self, bearing: f64, weight: f64) {
        if !bearing.is_finite() {
            return;
        }
        self.b.push_back(wrap360(bearing));
        self.w.push_back(if weight > 0.0 { weight } else { 1e-6 });
        while self.b.len() > self.win {
            self.b.pop_front();
            self.w.pop_front();
        }
    }
    pub fn is_empty(&self) -> bool {
        self.b.is_empty()
    }
    pub fn len(&self) -> usize {
        self.b.len()
    }
    pub fn clear(&mut self) {
        self.b.clear();
        self.w.clear();
    }
    pub fn mean(&self) -> f64 {
        let b: Vec<f64> = self.b.iter().copied().collect();
        let w: Vec<f64> = self.w.iter().copied().collect();
        circ_mean(&b, Some(&w))
    }
    pub fn std_deg(&self) -> f64 {
        if self.b.len() < 2 {
            return 0.0;
        }
        let b: Vec<f64> = self.b.iter().copied().collect();
        circ_std(&b)
    }
}

impl Default for Options {
    fn default() -> Self {
        Options {
            method: Method::Music,
            sources: 1,
            forward_backward: false,
            smoothing: 0,
            grid_step_deg: 1.0,
            loading: 1e-3,
            compass_offset_deg: 0.0,
        }
    }
}
