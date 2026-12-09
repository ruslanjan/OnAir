// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Direction finding with a coherent receiver of several channels (as the
//! KrakenSDR): array shapes, snapshot covariance, bearing estimators
//! (Bartlett, Capon, MUSIC, root-MUSIC, correlative interferometer), element
//! calibration, beamforming, confidence and circular statistics.
//!
//! The algorithms are the textbook ones (Bartlett 1948, Capon 1969, Schmidt
//! 1986 MUSIC, Barabell 1983 root-MUSIC, Shan / Wax / Kailath 1985 spatial
//! smoothing, forward-backward averaging), written from the start.
//! Bearings are degrees clockwise from the north of the array (x = east,
//! y = north, metres).
//!
//! [`position`]: position fixes from bearing lines.

pub mod position;

use num_complex::Complex64 as Cd;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

pub const C: f64 = 299_792_458.0;
const D2R: f64 = PI / 180.0;

/// An antenna array.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Array {
    /// Element positions (m): x east, y north.
    pub pos: Vec<[f64; 2]>,
    /// A uniform linear array (root-MUSIC and spatial smoothing need it).
    pub is_ula: bool,
    pub spacing: f64,
}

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

/// A square complex matrix, row major.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CMat {
    pub n: usize,
    pub a: Vec<Cd>,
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

fn inverse(a: &CMat) -> Option<CMat> {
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

/// The mean of the last `window` bearings, with weights.
#[derive(Debug, Clone)]
pub struct BearingAverager {
    win: usize,
    b: std::collections::VecDeque<f64>,
    w: std::collections::VecDeque<f64>,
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

// ------------------------------------------------------------------ estimators

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Method {
    Bartlett,
    Capon,
    Music,
    Interferometer,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Options {
    pub method: Method,
    /// MUSIC signal subspace size (0: estimate with MDL).
    pub sources: usize,
    pub forward_backward: bool,
    /// ULA sub-array size for spatial smoothing (0: none).
    pub smoothing: usize,
    pub grid_step_deg: f64,
    /// Diagonal loading for Capon (fraction of the mean eigenvalue).
    pub loading: f64,
    /// Added to each result (north of the array against true north).
    pub compass_offset_deg: f64,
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

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Peak {
    pub bearing_deg: f64,
    pub value: f64,
}

#[derive(Debug, Clone, Default)]
pub struct DfResult {
    pub bearings: Vec<f64>,
    /// Normalised to a maximum of 1.
    pub spectrum: Vec<f64>,
    /// Strongest first, interpolated between grid points.
    pub peaks: Vec<Peak>,
    pub bearing_deg: f64,
    /// Strongest peak against the second (dB, at most 40).
    pub psl_db: f64,
    /// Largest eigenvalue / trace: 1 for one clean source, 1/N for noise.
    pub coherence: f64,
    /// 0..1, from the coherence and the PSL.
    pub confidence: f64,
    pub eigenvalues: Vec<f64>,
    pub sources_used: usize,
}

/// The number of sources from the eigenvalues (MDL, `t` snapshots).
pub fn estimate_sources(eig: &[f64], t: usize) -> usize {
    let n = eig.len();
    let t = t.max(1) as f64;
    let (mut best, mut best_v) = (1, f64::INFINITY);
    for k in 0..n.saturating_sub(1) {
        let m = (n - k) as f64;
        let (mut lg, mut am) = (0.0, 0.0);
        for e in &eig[k..] {
            let e = e.max(1e-300);
            lg += e.ln();
            am += e;
        }
        lg /= m;
        am /= m;
        let mdl = -t * m * (lg - am.ln()) + 0.5 * k as f64 * (2.0 * n as f64 - k as f64) * t.ln();
        if mdl < best_v {
            best_v = mdl;
            best = k;
        }
    }
    best.max(1)
}

fn find_peaks(res: &mut DfResult) {
    let g = res.spectrum.len();
    let step = if res.bearings.len() > 1 {
        res.bearings[1] - res.bearings[0]
    } else {
        1.0
    };
    let mut pk = Vec::new();
    for i in 0..g {
        let (l, c, r) = (
            res.spectrum[(i + g - 1) % g],
            res.spectrum[i],
            res.spectrum[(i + 1) % g],
        );
        if c > l && c >= r {
            let (ll, lc, lr) = (l.max(1e-30).ln(), c.max(1e-30).ln(), r.max(1e-30).ln());
            let den = ll - 2.0 * lc + lr;
            let off = if den != 0.0 {
                0.5 * (ll - lr) / den
            } else {
                0.0
            };
            pk.push(Peak {
                bearing_deg: wrap360(res.bearings[i] + off * step),
                value: c,
            });
        }
    }
    pk.sort_by(|a, b| b.value.total_cmp(&a.value));
    res.peaks = pk;
}

/// A bearing spectrum from a covariance.
pub fn estimate(r0: &CMat, arr0: &Array, lambda: f64, opt: &Options) -> DfResult {
    let mut res = DfResult::default();
    let mut r = r0.clone();
    let mut arr = arr0.clone();
    if r.n < 2
        || arr.n() != r.n
        || !(lambda > 0.0)
        || r.a.iter().any(|v| !v.re.is_finite() || !v.im.is_finite())
    {
        return res;
    }
    if opt.forward_backward {
        r = forward_backward(&r);
    }
    if opt.smoothing > 1 && arr.is_ula && opt.smoothing < r.n {
        r = spatial_smooth(&r, opt.smoothing);
        arr.pos.truncate(opt.smoothing);
    }
    let n = r.n;
    let (ev, vec) = eigh(&r);
    let tr: f64 = ev.iter().map(|e| e.max(0.0)).sum();
    res.coherence = if tr > 0.0 { ev[0] / tr } else { 0.0 };
    res.eigenvalues = ev.clone();
    let m = if opt.sources > 0 {
        opt.sources
    } else {
        estimate_sources(&ev, 100)
    }
    .clamp(1, n - 1);
    res.sources_used = m;
    let rinv = if opt.method == Method::Capon {
        let mut rl = r.clone();
        for i in 0..n {
            *rl.at_mut(i, i) += opt.loading * tr / n as f64 + 1e-300;
        }
        inverse(&rl).unwrap_or_else(|| CMat::new(n))
    } else {
        CMat::new(0)
    };
    let vphase: Vec<Cd> = vec[0]
        .iter()
        .map(|z| {
            if z.norm() > 1e-30 {
                z / z.norm()
            } else {
                Cd::new(1.0, 0.0)
            }
        })
        .collect();
    let step_deg = if opt.grid_step_deg > 0.01 {
        opt.grid_step_deg
    } else {
        1.0
    };
    let grid = ((360.0 / step_deg).round() as usize).clamp(8, 36_000);
    let step = 360.0 / grid as f64;
    res.bearings = Vec::with_capacity(grid);
    res.spectrum = Vec::with_capacity(grid);
    let mut mx: f64 = 0.0;
    for g in 0..grid {
        let b = g as f64 * step;
        let a = steering(&arr, lambda, b);
        let quad = |mm: &CMat| {
            let mut s = Cd::default();
            for i in 0..n {
                for j in 0..n {
                    s += a[i].conj() * mm.at(i, j) * a[j];
                }
            }
            s.re
        };
        let p = match opt.method {
            Method::Bartlett => quad(&r) / (n * n) as f64,
            Method::Capon => {
                let s = quad(&rinv);
                if s > 1e-300 { 1.0 / s } else { 0.0 }
            }
            Method::Music => {
                let mut proj = 0.0;
                for v in vec.iter().take(m) {
                    let d: Cd = v.iter().zip(&a).map(|(vi, ai)| vi.conj() * ai).sum();
                    proj += d.norm_sqr();
                }
                1.0 / (n as f64 - proj).max(1e-9 * n as f64)
            }
            Method::Interferometer => {
                let d: Cd = a.iter().zip(&vphase).map(|(ai, vi)| ai.conj() * vi).sum();
                d.norm_sqr() / (n * n) as f64
            }
        };
        res.bearings.push(b);
        res.spectrum.push(p);
        mx = mx.max(p);
    }
    if mx > 0.0 {
        res.spectrum.iter_mut().for_each(|s| *s /= mx);
    }
    find_peaks(&mut res);
    if !res.peaks.is_empty() {
        for p in &mut res.peaks {
            p.bearing_deg = wrap360(p.bearing_deg + opt.compass_offset_deg);
        }
        res.bearing_deg = res.peaks[0].bearing_deg;
        let second = res.peaks.get(1).map(|p| p.value).unwrap_or(0.0);
        res.psl_db = if second > 1e-4 {
            (10.0 * (res.peaks[0].value / second).log10()).min(40.0)
        } else {
            40.0
        };
    }
    let coh_n = ((res.coherence - 1.0 / n as f64) / (1.0 - 1.0 / n as f64)).clamp(0.0, 1.0);
    res.confidence = coh_n * (1.0 - (-res.psl_db / 6.0).exp());
    res
}

/// Root-MUSIC for a ULA: the bearings of `sources` signals. A ULA cannot
/// tell the two sides of its axis apart: the side counter-clockwise of the
/// axis is given.
pub fn root_music(r: &CMat, arr: &Array, lambda: f64, sources: usize) -> Vec<f64> {
    let mut out = Vec::new();
    let n = r.n;
    if !arr.is_ula || n < 3 || arr.n() != n || sources < 1 || sources >= n || !(lambda > 0.0) {
        return out;
    }
    let ax = arr.pos[n - 1][0] - arr.pos[0][0];
    let ay = arr.pos[n - 1][1] - arr.pos[0][1];
    let o = ax.atan2(ay);
    let (_, vec) = eigh(r);
    let mut c = CMat::new(n);
    for v in vec.iter().skip(sources) {
        for i in 0..n {
            for j in 0..n {
                *c.at_mut(i, j) += v[i] * v[j].conj();
            }
        }
    }
    let deg = 2 * (n - 1);
    let mut p = vec![Cd::default(); deg + 1];
    for i in 0..n {
        for j in 0..n {
            p[n - 1 + j - i] += c.at(i, j);
        }
    }
    let lead = p[deg];
    if lead.norm() < 1e-300 {
        return out;
    }
    let q: Vec<Cd> = p.iter().map(|v| v / lead).collect();
    // Durand-Kerner.
    let mut rt: Vec<Cd> = (0..deg).map(|i| Cd::new(0.4, 0.9).powu(i as u32)).collect();
    for _ in 0..500 {
        let mut ch: f64 = 0.0;
        for i in 0..deg {
            let mut f = Cd::default();
            for d in (0..=deg).rev() {
                f = f * rt[i] + q[d];
            }
            let mut den = Cd::new(1.0, 0.0);
            for j in 0..deg {
                if j != i {
                    den *= rt[i] - rt[j];
                }
            }
            if den.norm() < 1e-300 {
                den = Cd::new(1e-300, 0.0);
            }
            let dz = f / den;
            rt[i] -= dz;
            ch = ch.max(dz.norm());
        }
        if ch < 1e-13 {
            break;
        }
    }
    let mut inside: Vec<Cd> = rt
        .into_iter()
        .filter(|z| z.norm() <= 1.0 + 1e-9 && z.norm() > 1e-6)
        .collect();
    inside.sort_by(|a, b| b.norm().total_cmp(&a.norm()));
    let k = 2.0 * PI / lambda;
    for z in inside {
        if out.len() >= sources {
            break;
        }
        let cs = z.arg() / (k * arr.spacing);
        if cs.abs() > 1.0 {
            continue;
        }
        out.push(wrap360((o - cs.acos()) / D2R));
    }
    out
}

// ------------------------------------------------------------------ calibration and beams

/// Complex gain of each element from a covariance recorded while a
/// calibration source was on. `known_bearing_deg` None: one noise source
/// feeds all elements equally.
pub fn estimate_calibration(
    r: &CMat,
    arr: &Array,
    lambda: f64,
    known_bearing_deg: Option<f64>,
) -> Vec<Cd> {
    let n = r.n;
    if n == 0 {
        return Vec::new();
    }
    let (_, vec) = eigh(r);
    let a = match known_bearing_deg {
        Some(b) if b.is_finite() && arr.n() == n => steering(arr, lambda, b),
        _ => vec![Cd::new(1.0, 0.0); n],
    };
    let mut g: Vec<Cd> = vec[0].iter().zip(&a).map(|(v, a)| v / a).collect();
    let amean = g.iter().map(|z| z.norm()).sum::<f64>() / n as f64;
    if !(amean > 0.0) {
        return vec![Cd::new(1.0, 0.0); n];
    }
    let ph = Cd::from_polar(1.0, g[0].arg());
    g.iter_mut().for_each(|z| *z = *z / ph / amean);
    g
}

/// Remove the gains from a covariance.
pub fn apply_calibration(r: &CMat, g: &[Cd]) -> CMat {
    let mut o = CMat::new(r.n);
    if g.len() != r.n {
        return r.clone();
    }
    for i in 0..r.n {
        for j in 0..r.n {
            *o.at_mut(i, j) = r.at(i, j) / (g[i] * g[j].conj());
        }
    }
    o
}

/// Remove the gains from raw samples.
pub fn apply_calibration_samples(x: &mut [Vec<Cd>], g: &[Cd]) {
    for (ch, gi) in x.iter_mut().zip(g) {
        ch.iter_mut().for_each(|z| *z /= gi);
    }
}

/// Weights that listen in `look_deg` with nulls at `nulls` (LCMV on white
/// noise). Use with [`beamform`].
pub fn beam_weights(arr: &Array, lambda: f64, look_deg: f64, nulls: &[f64]) -> Vec<Cd> {
    let n = arr.n();
    let mut c = vec![steering(arr, lambda, look_deg)];
    c.extend(nulls.iter().map(|&b| steering(arr, lambda, b)));
    let m = c.len();
    let mut g = CMat::new(m);
    for i in 0..m {
        for j in 0..m {
            *g.at_mut(i, j) = (0..n).map(|k| c[i][k].conj() * c[j][k]).sum();
        }
    }
    let mut f = vec![Cd::default(); m];
    f[0] = Cd::new(1.0, 0.0);
    match solve(g, f) {
        Some(y) => (0..n)
            .map(|k| (0..m).map(|i| c[i][k] * y[i]).sum())
            .collect(),
        None => c[0].iter().map(|v| v / n as f64).collect(),
    }
}

pub fn beamform(x: &[Vec<Cd>], w: &[Cd]) -> Vec<Cd> {
    let t = x.iter().map(|c| c.len()).min().unwrap_or(0);
    let mut y = vec![Cd::default(); t];
    for (ch, wi) in x.iter().zip(w) {
        for (yt, v) in y.iter_mut().zip(ch) {
            *yt += wi.conj() * v;
        }
    }
    y
}

/// Test helper: snapshots of plane waves from `bearings` (with powers) on
/// an array, plus white noise of power `noise`.
pub fn simulate(
    arr: &Array,
    lambda: f64,
    sources: &[(f64, f64)],
    noise: f64,
    t: usize,
    seed: u64,
) -> Vec<Vec<Cd>> {
    let mut rng = crate::util::Rng::new(seed);
    let n = arr.n();
    let mut x = vec![vec![Cd::default(); t]; n];
    for &(b, p) in sources {
        let a = steering(arr, lambda, b);
        for k in 0..t {
            let s = Cd::from_polar(p.sqrt(), 2.0 * PI * rng.u01());
            for i in 0..n {
                x[i][k] += a[i] * s;
            }
        }
    }
    let sn = (noise / 2.0).sqrt();
    for ch in x.iter_mut() {
        for v in ch.iter_mut() {
            *v += Cd::new(rng.gauss() * sn, rng.gauss() * sn);
        }
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    const LAMBDA: f64 = 0.7; // about 430 MHz

    fn uca5() -> Array {
        Array::uca(5, Array::uca_radius_for_spacing(5, LAMBDA, 0.5), 0.0)
    }

    #[test]
    fn eigh_known_matrix() {
        // [[2, i], [-i, 2]]: eigenvalues 3 and 1.
        let mut m = CMat::new(2);
        *m.at_mut(0, 0) = Cd::new(2.0, 0.0);
        *m.at_mut(0, 1) = Cd::new(0.0, 1.0);
        *m.at_mut(1, 0) = Cd::new(0.0, -1.0);
        *m.at_mut(1, 1) = Cd::new(2.0, 0.0);
        let (v, vec) = eigh(&m);
        assert!((v[0] - 3.0).abs() < 1e-9 && (v[1] - 1.0).abs() < 1e-9);
        // M v = 3 v
        let mv0 = m.at(0, 0) * vec[0][0] + m.at(0, 1) * vec[0][1];
        assert!((mv0 - 3.0 * vec[0][0]).norm() < 1e-9);
    }

    #[test]
    fn all_methods_find_one_source() {
        let arr = uca5();
        for truth in [0.0, 37.0, 123.4, 250.0, 359.0] {
            let x = simulate(&arr, LAMBDA, &[(truth, 1.0)], 0.05, 512, 9);
            let r = covariance(&x);
            for m in [
                Method::Bartlett,
                Method::Capon,
                Method::Music,
                Method::Interferometer,
            ] {
                let res = estimate(
                    &r,
                    &arr,
                    LAMBDA,
                    &Options {
                        method: m,
                        ..Default::default()
                    },
                );
                assert!(
                    ang_diff(res.bearing_deg, truth).abs() < 1.5,
                    "{m:?} {truth} -> {}",
                    res.bearing_deg
                );
                assert!(res.confidence > 0.3, "{m:?} {}", res.confidence);
            }
        }
    }

    #[test]
    fn music_separates_two_sources_and_mdl_counts_them() {
        let arr = Array::uca(8, Array::uca_radius_for_spacing(8, LAMBDA, 0.5), 0.0);
        let x = simulate(&arr, LAMBDA, &[(40.0, 1.0), (200.0, 1.0)], 0.01, 1000, 4);
        let r = covariance(&x);
        let res = estimate(
            &r,
            &arr,
            LAMBDA,
            &Options {
                sources: 0,
                ..Default::default()
            },
        );
        assert_eq!(res.sources_used, 2);
        let mut b: Vec<f64> = res.peaks[..2].iter().map(|p| p.bearing_deg).collect();
        b.sort_by(f64::total_cmp);
        assert!(
            (b[0] - 40.0).abs() < 1.0 && (b[1] - 200.0).abs() < 1.0,
            "{b:?}"
        );
    }

    #[test]
    fn root_music_on_a_ula() {
        // Axis north-south (orientation 0): the side counter-clockwise of
        // the axis is west, so a source at 290 deg.
        let arr = Array::ula(6, LAMBDA / 2.0, 0.0);
        let x = simulate(&arr, LAMBDA, &[(290.0, 1.0)], 0.01, 800, 2);
        let b = root_music(&covariance(&x), &arr, LAMBDA, 1);
        assert_eq!(b.len(), 1);
        assert!(ang_diff(b[0], 290.0).abs() < 0.5, "{b:?}");
        // Spatial smoothing and FB keep the answer.
        let res = estimate(
            &covariance(&x),
            &arr,
            LAMBDA,
            &Options {
                smoothing: 4,
                forward_backward: true,
                ..Default::default()
            },
        );
        let near = res
            .peaks
            .iter()
            .take(2)
            .any(|p| ang_diff(p.bearing_deg, 290.0).abs() < 2.0);
        assert!(near, "{:?}", &res.peaks[..2]);
    }

    #[test]
    fn calibration_removes_element_gains() {
        let arr = uca5();
        let gains: Vec<Cd> = (0..5)
            .map(|i| Cd::from_polar(1.0 + 0.1 * i as f64, 0.7 * i as f64))
            .collect();
        // Noise source: same signal on all elements.
        let mut cal = simulate(
            &Array::custom(vec![[0.0, 0.0]; 5]),
            LAMBDA,
            &[(0.0, 1.0)],
            0.001,
            500,
            1,
        );
        cal.iter_mut()
            .zip(&gains)
            .for_each(|(c, g)| c.iter_mut().for_each(|v| *v *= g));
        let g = estimate_calibration(&covariance(&cal), &arr, LAMBDA, None);
        // The gains are found up to one common complex factor.
        let k = g[0] / gains[0];
        for i in 0..5 {
            assert!((g[i] / gains[i] - k).norm() < 0.02 * k.norm());
        }
        let mut x = simulate(&arr, LAMBDA, &[(77.0, 1.0)], 0.02, 500, 5);
        x.iter_mut()
            .zip(&gains)
            .for_each(|(c, gg)| c.iter_mut().for_each(|v| *v *= gg));
        let r = apply_calibration(&covariance(&x), &g);
        let res = estimate(&r, &arr, LAMBDA, &Options::default());
        assert!(
            ang_diff(res.bearing_deg, 77.0).abs() < 1.5,
            "{}",
            res.bearing_deg
        );
    }

    #[test]
    fn beam_has_unit_gain_and_nulls() {
        let arr = uca5();
        let w = beam_weights(&arr, LAMBDA, 30.0, &[150.0]);
        let g = |b: f64| {
            steering(&arr, LAMBDA, b)
                .iter()
                .zip(&w)
                .map(|(a, w)| w.conj() * a)
                .sum::<Cd>()
                .norm()
        };
        assert!((g(30.0) - 1.0).abs() < 1e-9);
        assert!(g(150.0) < 1e-9);
        let x = simulate(&arr, LAMBDA, &[(30.0, 1.0)], 0.0, 10, 1);
        assert_eq!(beamform(&x, &w).len(), 10);
    }

    #[test]
    fn circular_statistics() {
        assert!(
            (circ_mean(&[350.0, 10.0], None) - 0.0).abs() < 1e-9
                || (circ_mean(&[350.0, 10.0], None) - 360.0).abs() < 1e-9
        );
        assert_eq!(ang_diff(10.0, 350.0), 20.0);
        assert_eq!(wrap360(-90.0), 270.0);
        assert!(circ_std(&[5.0, 5.0, 5.0]) < 1e-3);
        let mut a = BearingAverager::new(3);
        for b in [100.0, 350.0, 10.0, 0.0] {
            a.add(b, 1.0);
        }
        assert_eq!(a.len(), 3);
        assert!(ang_diff(a.mean(), 0.0).abs() < 1e-6);
        assert_eq!(estimate_sources(&[10.0, 0.01, 0.011, 0.0099], 100), 1);
    }

    #[test]
    fn bad_input_does_not_panic() {
        let arr = uca5();
        let r = CMat::new(5);
        let res = estimate(&r, &arr, LAMBDA, &Options::default());
        assert!(res.confidence <= 1.0);
        let mut nan = CMat::new(5);
        nan.a[3] = Cd::new(f64::NAN, 0.0);
        assert!(
            estimate(&nan, &arr, LAMBDA, &Options::default())
                .peaks
                .is_empty()
        );
        assert!(
            estimate(&CMat::new(0), &arr, LAMBDA, &Options::default())
                .peaks
                .is_empty()
        );
        assert!(root_music(&r, &arr, LAMBDA, 1).is_empty());
        assert!(covariance(&[]).n == 0);
        assert!(solve(CMat::new(3), vec![Cd::default(); 3]).is_none());
    }
}
