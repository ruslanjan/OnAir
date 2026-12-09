// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
