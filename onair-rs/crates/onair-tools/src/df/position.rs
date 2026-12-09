// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Position fixes from bearing lines (several stations, or one station that
//! moves): Stansfield and maximum-likelihood estimators, the error ellipse,
//! RANSAC rejection of bad lines, WGS-84 geodesics (Vincenty), and a fix
//! from one station with a range prior.

use super::{ang_diff, wrap180, wrap360};
use crate::util::Rng;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

const D2R: f64 = PI / 180.0;
const WA: f64 = 6_378_137.0;
const WF: f64 = 1.0 / 298.257_223_563;
const WB: f64 = WA * (1.0 - WF);
const WE2: f64 = WF * (2.0 - WF);

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BearingLine {
    pub lat: f64,
    pub lon: f64,
    /// True bearing to the transmitter.
    pub bearing_deg: f64,
    /// 1-sigma bearing error.
    pub sigma_deg: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Ellipse {
    pub semi_major_m: f64,
    pub semi_minor_m: f64,
    /// The major axis, degrees clockwise from north (0..180).
    pub orientation_deg: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Fix {
    pub ok: bool,
    pub lat: f64,
    pub lon: f64,
    /// The 95 % ellipse (chi-square, 2 degrees of freedom).
    pub e95: Ellipse,
    /// Radius of the circle with 50 % of the probability (approximate).
    pub cep50_m: f64,
    /// Weighted rms bearing residual of the lines used.
    pub rms_residual_deg: f64,
    /// Per input line: used or not.
    pub inlier: Vec<bool>,
    pub inliers: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FixMethod {
    Stansfield,
    MaxLikelihood,
}

/// Distance (m) and the azimuths at both ends (degrees). The bool is false
/// when the iteration did not converge (nearly antipodal points); then a
/// sphere gives the answer.
pub fn geod_inverse(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> (f64, f64, f64, bool) {
    let u1 = ((1.0 - WF) * (lat1 * D2R).tan()).atan();
    let u2 = ((1.0 - WF) * (lat2 * D2R).tan()).atan();
    let l = (lon2 - lon1) * D2R;
    let mut lam = l;
    let (su1, cu1, su2, cu2) = (u1.sin(), u1.cos(), u2.sin(), u2.cos());
    let (mut sin_s, mut cos_s, mut sig, mut cos_sq_a, mut cos2sm) = (0.0, 1.0, 0.0, 1.0, 0.0);
    let mut conv = false;
    for _ in 0..200 {
        let (sl, cl) = (lam.sin(), lam.cos());
        sin_s = (cu2 * sl).hypot(cu1 * su2 - su1 * cu2 * cl);
        if sin_s == 0.0 {
            return (0.0, 0.0, 0.0, true);
        }
        cos_s = su1 * su2 + cu1 * cu2 * cl;
        sig = sin_s.atan2(cos_s);
        let sin_a = cu1 * cu2 * sl / sin_s;
        cos_sq_a = 1.0 - sin_a * sin_a;
        cos2sm = if cos_sq_a != 0.0 {
            cos_s - 2.0 * su1 * su2 / cos_sq_a
        } else {
            0.0
        };
        let c = WF / 16.0 * cos_sq_a * (4.0 + WF * (4.0 - 3.0 * cos_sq_a));
        let lp = lam;
        lam = l
            + (1.0 - c)
                * WF
                * sin_a
                * (sig + c * sin_s * (cos2sm + c * cos_s * (-1.0 + 2.0 * cos2sm * cos2sm)));
        if (lam - lp).abs() < 1e-12 {
            conv = true;
            break;
        }
        if !lam.is_finite() {
            break;
        }
    }
    if !conv {
        let (p1, p2) = (lat1 * D2R, lat2 * D2R);
        let h = ((p2 - p1) / 2.0).sin();
        let k = (l / 2.0).sin();
        let d = 2.0
            * (h * h + p1.cos() * p2.cos() * k * k)
                .sqrt()
                .clamp(0.0, 1.0)
                .asin();
        let a1 = wrap360(
            (l.sin() * p2.cos()).atan2(p1.cos() * p2.sin() - p1.sin() * p2.cos() * l.cos()) / D2R,
        );
        return (6_371_008.8 * d, a1, wrap360(a1 + 180.0), false);
    }
    let usq = cos_sq_a * (WA * WA - WB * WB) / (WB * WB);
    let a = 1.0 + usq / 16384.0 * (4096.0 + usq * (-768.0 + usq * (320.0 - 175.0 * usq)));
    let b = usq / 1024.0 * (256.0 + usq * (-128.0 + usq * (74.0 - 47.0 * usq)));
    let ds = b
        * sin_s
        * (cos2sm
            + b / 4.0
                * (cos_s * (-1.0 + 2.0 * cos2sm * cos2sm)
                    - b / 6.0
                        * cos2sm
                        * (-3.0 + 4.0 * sin_s * sin_s)
                        * (-3.0 + 4.0 * cos2sm * cos2sm)));
    let dist = WB * a * (sig - ds);
    let a1 = wrap360((cu2 * lam.sin()).atan2(cu1 * su2 - su1 * cu2 * lam.cos()) / D2R);
    let a2 = wrap360((cu1 * lam.sin()).atan2(-su1 * cu2 + cu1 * su2 * lam.cos()) / D2R);
    (dist, a1, a2, true)
}

/// The point at `dist` metres from (lat1, lon1) on azimuth `az1`.
pub fn geod_direct(lat1: f64, lon1: f64, az1: f64, s: f64) -> (f64, f64) {
    let a = az1 * D2R;
    let (sa, ca) = (a.sin(), a.cos());
    let tan_u1 = (1.0 - WF) * (lat1 * D2R).tan();
    let cu1 = 1.0 / (1.0 + tan_u1 * tan_u1).sqrt();
    let su1 = tan_u1 * cu1;
    let sig1 = tan_u1.atan2(ca);
    let sin_al = cu1 * sa;
    let cos_sq_al = 1.0 - sin_al * sin_al;
    let usq = cos_sq_al * (WA * WA - WB * WB) / (WB * WB);
    let aa = 1.0 + usq / 16384.0 * (4096.0 + usq * (-768.0 + usq * (320.0 - 175.0 * usq)));
    let bb = usq / 1024.0 * (256.0 + usq * (-128.0 + usq * (74.0 - 47.0 * usq)));
    let mut sig = s / (WB * aa);
    let (mut cos2sm, mut ss, mut cs) = (0.0, 0.0, 1.0);
    for _ in 0..100 {
        cos2sm = (2.0 * sig1 + sig).cos();
        ss = sig.sin();
        cs = sig.cos();
        let ds = bb
            * ss
            * (cos2sm
                + bb / 4.0
                    * (cs * (-1.0 + 2.0 * cos2sm * cos2sm)
                        - bb / 6.0
                            * cos2sm
                            * (-3.0 + 4.0 * ss * ss)
                            * (-3.0 + 4.0 * cos2sm * cos2sm)));
        let sp = sig;
        sig = s / (WB * aa) + ds;
        if (sig - sp).abs() < 1e-12 {
            break;
        }
    }
    let _ = (cos2sm, ss, cs);
    let cos2sm = (2.0 * sig1 + sig).cos();
    let ss = sig.sin();
    let cs = sig.cos();
    let tmp = su1 * ss - cu1 * cs * ca;
    let p2 = (su1 * cs + cu1 * ss * ca).atan2((1.0 - WF) * (sin_al * sin_al + tmp * tmp).sqrt());
    let lam = (ss * sa).atan2(cu1 * cs - su1 * ss * ca);
    let c = WF / 16.0 * cos_sq_al * (4.0 + WF * (4.0 - 3.0 * cos_sq_al));
    let l = lam
        - (1.0 - c)
            * WF
            * sin_al
            * (sig + c * ss * (cos2sm + c * cs * (-1.0 + 2.0 * cos2sm * cos2sm)));
    let lon2 = (lon1 + l / D2R + 540.0).rem_euclid(360.0) - 180.0;
    (p2 / D2R, lon2)
}

/// A local east-north frame (metres) around a point.
struct Frame2 {
    lat0: f64,
    lon0: f64,
    me: f64,
    mn: f64,
}

impl Frame2 {
    fn new(la: f64, lo: f64) -> Frame2 {
        let s = (la * D2R).sin();
        let w = 1.0 - WE2 * s * s;
        Frame2 {
            lat0: la,
            lon0: lo,
            mn: WA * (1.0 - WE2) / w.powf(1.5) * D2R,
            me: (WA * (la * D2R).cos() / w.sqrt() * D2R).max(1e-6),
        }
    }
    fn to_en(&self, la: f64, lo: f64) -> (f64, f64) {
        (
            ((lo - self.lon0 + 540.0).rem_euclid(360.0) - 180.0) * self.me,
            (la - self.lat0) * self.mn,
        )
    }
    fn to_ll(&self, e: f64, n: f64) -> (f64, f64) {
        let lo = self.lon0 + e / self.me;
        (
            self.lat0 + n / self.mn,
            (lo + 540.0).rem_euclid(360.0) - 180.0,
        )
    }
}

fn azimuth_to(l: &BearingLine, lat: f64, lon: f64) -> f64 {
    geod_inverse(l.lat, l.lon, lat, lon).1
}

fn ellipse_from_cov(pee: f64, pen: f64, pnn: f64, scale: f64) -> Ellipse {
    let tr = pee + pnn;
    let det = pee * pnn - pen * pen;
    let disc = (tr * tr / 4.0 - det).max(0.0).sqrt();
    let l1 = tr / 2.0 + disc;
    let l2 = (tr / 2.0 - disc).max(0.0);
    let ang = 0.5 * (2.0 * pen).atan2(pnn - pee);
    Ellipse {
        semi_major_m: scale * l1.max(0.0).sqrt(),
        semi_minor_m: scale * l2.sqrt(),
        orientation_deg: (ang / D2R + 180.0).rem_euclid(180.0),
    }
}

fn finish_ellipse(f: &mut Fix, pee: f64, pen: f64, pnn: f64) {
    f.e95 = ellipse_from_cov(pee, pen, pnn, 5.991f64.sqrt());
    let s = ellipse_from_cov(pee, pen, pnn, 1.0);
    f.cep50_m = 0.589 * (s.semi_major_m + s.semi_minor_m);
}

fn intersect_pair(a: &BearingLine, b: &BearingLine) -> Option<(f64, f64)> {
    let fr = Frame2::new(0.5 * (a.lat + b.lat), a.lon + 0.5 * wrap180(b.lon - a.lon));
    let (ea, na) = fr.to_en(a.lat, a.lon);
    let (eb, nb) = fr.to_en(b.lat, b.lon);
    let (ua, va) = ((a.bearing_deg * D2R).sin(), (a.bearing_deg * D2R).cos());
    let (ub, vb) = ((b.bearing_deg * D2R).sin(), (b.bearing_deg * D2R).cos());
    let den = ua * vb - va * ub;
    if den.abs() < 1e-6 {
        return None;
    }
    let t = ((eb - ea) * vb - (nb - na) * ub) / den;
    let s = ((eb - ea) * va - (nb - na) * ua) / den;
    if t <= 0.0 || s <= 0.0 {
        return None; // the lines meet behind a station
    }
    Some(fr.to_ll(ea + t * ua, na + t * va))
}

fn stansfield(l: &[BearingLine], use_: &[usize], passes: usize) -> Option<(f64, f64)> {
    if use_.len() < 2 {
        return None;
    }
    let k = use_.len() as f64;
    let slat: f64 = use_.iter().map(|&i| l[i].lat).sum();
    let dlon: f64 = use_
        .iter()
        .map(|&i| wrap180(l[i].lon - l[use_[0]].lon))
        .sum();
    let fr = Frame2::new(slat / k, wrap180(l[use_[0]].lon + dlon / k));
    let mut range = vec![1.0; use_.len()];
    let (mut e, mut n) = (0.0, 0.0);
    for _ in 0..passes {
        let (mut a11, mut a12, mut a22, mut b1, mut b2) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for (k, &i) in use_.iter().enumerate() {
            let ln = &l[i];
            let (se, sn) = fr.to_en(ln.lat, ln.lon);
            let (u, v) = ((ln.bearing_deg * D2R).sin(), (ln.bearing_deg * D2R).cos());
            let sg = ln.sigma_deg.max(0.01) * D2R;
            let w = 1.0 / (range[k] * sg * range[k] * sg);
            a11 += w * v * v;
            a12 += w * v * (-u);
            a22 += w * u * u;
            let c = v * se - u * sn;
            b1 += w * v * c;
            b2 += w * (-u) * c;
        }
        let det = a11 * a22 - a12 * a12;
        if !(det.abs() >= 1e-30) {
            return None;
        }
        e = (a22 * b1 - a12 * b2) / det;
        n = (-a12 * b1 + a11 * b2) / det;
        for (k, &i) in use_.iter().enumerate() {
            let (se, sn) = fr.to_en(l[i].lat, l[i].lon);
            range[k] = (e - se).hypot(n - sn).max(1.0);
        }
    }
    Some(fr.to_ll(e, n))
}

fn ml_fit(l: &[BearingLine], use_: &[usize], lat: f64, lon: f64, gauss_newton: bool) -> Fix {
    let mut f = Fix {
        lat,
        lon,
        ..Default::default()
    };
    let mut last_cost = f64::INFINITY;
    for _ in 0..(if gauss_newton { 30 } else { 0 }) {
        let fr = Frame2::new(f.lat, f.lon);
        let (mut a11, mut a12, mut a22, mut g1, mut g2, mut cost) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        for &i in use_ {
            let ln = &l[i];
            let (se, sn) = fr.to_en(ln.lat, ln.lon);
            let (de, dn) = (-se, -sn);
            let r2 = (de * de + dn * dn).max(1.0);
            let sg = ln.sigma_deg.max(0.01) * D2R;
            let res = ang_diff(ln.bearing_deg, azimuth_to(ln, f.lat, f.lon)) * D2R;
            let (je, jn, w) = (dn / r2, -de / r2, 1.0 / (sg * sg));
            a11 += w * je * je;
            a12 += w * je * jn;
            a22 += w * jn * jn;
            g1 += w * je * res;
            g2 += w * jn * res;
            cost += w * res * res;
        }
        let det = a11 * a22 - a12 * a12;
        if !(det.abs() >= 1e-30) || !det.is_finite() {
            return f;
        }
        let (pee, pen, pnn) = (a22 / det, -a12 / det, a11 / det);
        let de = pee * g1 + pen * g2;
        let dn = pen * g1 + pnn * g2;
        let (la2, lo2) = fr.to_ll(de, dn);
        f.lat = la2;
        f.lon = lo2;
        if de.hypot(dn) < 0.01 || (last_cost - cost).abs() < 1e-12 * (1.0 + cost) {
            break;
        }
        last_cost = cost;
    }
    let fr = Frame2::new(f.lat, f.lon);
    let (mut a11, mut a12, mut a22, mut rss, mut wsum) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for &i in use_ {
        let ln = &l[i];
        let (se, sn) = fr.to_en(ln.lat, ln.lon);
        let r2 = (se * se + sn * sn).max(1.0);
        let sg = ln.sigma_deg.max(0.01) * D2R;
        let (je, jn, w) = (-sn / r2, se / r2, 1.0 / (sg * sg));
        a11 += w * je * je;
        a12 += w * je * jn;
        a22 += w * jn * jn;
        let res = ang_diff(ln.bearing_deg, azimuth_to(ln, f.lat, f.lon));
        rss += res * res * w;
        wsum += w;
    }
    let det = a11 * a22 - a12 * a12;
    if !(det.abs() >= 1e-30) || !det.is_finite() {
        return f;
    }
    finish_ellipse(&mut f, a22 / det, -a12 / det, a11 / det);
    f.rms_residual_deg = (rss / wsum).sqrt();
    f.ok = f.lat.is_finite() && f.lon.is_finite();
    f
}

fn fit_subset(l: &[BearingLine], use_: &[usize], m: FixMethod) -> Fix {
    let start = stansfield(l, use_, if m == FixMethod::Stansfield { 4 } else { 2 }).or_else(|| {
        (use_.len() >= 2)
            .then(|| intersect_pair(&l[use_[0]], &l[use_[1]]))
            .flatten()
    });
    match start {
        Some((lat, lon)) => ml_fit(l, use_, lat, lon, m == FixMethod::MaxLikelihood),
        None => Fix::default(),
    }
}

fn valid(l: &BearingLine) -> bool {
    l.lat.is_finite() && l.lon.is_finite() && l.bearing_deg.is_finite() && l.sigma_deg.is_finite()
}

/// All lines as given. At least two lines that are not parallel.
pub fn fix_position(lines: &[BearingLine], method: FixMethod) -> Fix {
    if lines.iter().any(|l| !valid(l)) {
        return Fix::default();
    }
    let all: Vec<usize> = (0..lines.len()).collect();
    let mut f = fit_subset(lines, &all, method);
    f.inlier = vec![true; lines.len()];
    f.inliers = lines.len();
    f
}

/// Lines that disagree with the consensus by more than
/// max(n_sig sigma, min_gate) are dropped (RANSAC over pairs of lines).
pub fn fix_position_robust(
    lines: &[BearingLine],
    method: FixMethod,
    n_sig: f64,
    min_gate: f64,
) -> Fix {
    let n = lines.len();
    let mut best = Fix {
        inlier: vec![false; n],
        ..Default::default()
    };
    if n < 2 || lines.iter().any(|l| !valid(l)) {
        return best;
    }
    let mut pairs: Vec<(usize, usize)> = Vec::new();
    for i in 0..n {
        for j in i + 1..n {
            pairs.push((i, j));
        }
    }
    if pairs.len() > 400 {
        let mut r = Rng::new(12345);
        pairs = (0..400)
            .map(|_| pairs[((r.u01() * pairs.len() as f64) as usize).min(pairs.len() - 1)])
            .collect();
    }
    let gate = |k: usize| (n_sig * lines[k].sigma_deg).max(min_gate);
    let (mut best_count, mut best_score, mut best_mask) = (0, f64::INFINITY, vec![false; n]);
    for (i, j) in pairs {
        let Some((lat, lon)) = intersect_pair(&lines[i], &lines[j]) else {
            continue;
        };
        let mut mask = vec![false; n];
        let (mut cnt, mut score) = (0, 0.0);
        for k in 0..n {
            let res = ang_diff(lines[k].bearing_deg, azimuth_to(&lines[k], lat, lon)).abs();
            if res <= gate(k) {
                mask[k] = true;
                cnt += 1;
                let z = res / lines[k].sigma_deg.max(0.01);
                score += z * z;
            }
        }
        if cnt > best_count || (cnt == best_count && score < best_score) {
            best_count = cnt;
            best_score = score;
            best_mask = mask;
        }
    }
    if best_count < 2 {
        return best;
    }
    let use_: Vec<usize> = (0..n).filter(|&k| best_mask[k]).collect();
    best = fit_subset(lines, &use_, method);
    best.inlier = best_mask;
    best.inliers = best_count;
    if best.ok {
        let use2: Vec<usize> = (0..n)
            .filter(|&k| {
                ang_diff(
                    lines[k].bearing_deg,
                    azimuth_to(&lines[k], best.lat, best.lon),
                )
                .abs()
                    <= gate(k)
            })
            .collect();
        if use2.len() >= 2 && use2 != use_ {
            let mut f2 = fit_subset(lines, &use2, method);
            if f2.ok {
                f2.inlier = (0..n).map(|k| use2.contains(&k)).collect();
                f2.inliers = use2.len();
                best = f2;
            }
        }
    }
    best
}

/// One station and a range prior (for example 20 +- 5 km).
pub fn fix_with_range_prior(l: &BearingLine, range: f64, range_sigma: f64) -> Fix {
    let mut f = Fix::default();
    if !valid(l) || !range.is_finite() || !range_sigma.is_finite() {
        return f;
    }
    let (la, lo) = geod_direct(l.lat, l.lon, l.bearing_deg, range);
    f.lat = la;
    f.lon = lo;
    let cross = range * l.sigma_deg * D2R;
    let th = l.bearing_deg * D2R;
    let (u, v) = (th.sin(), th.cos());
    let (pa, pc) = (range_sigma * range_sigma, cross * cross);
    finish_ellipse(
        &mut f,
        pa * u * u + pc * v * v,
        (pa - pc) * u * v,
        pa * v * v + pc * u * u,
    );
    f.inlier = vec![true];
    f.inliers = 1;
    f.ok = true;
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geodesics_known_values() {
        // Flinders Peak to Buninyong (Vincenty's test): 54 972.271 m.
        let (lat1, lon1) = (
            -(37.0 + 57.0 / 60.0 + 3.72030 / 3600.0),
            144.0 + 25.0 / 60.0 + 29.52440 / 3600.0,
        );
        let (lat2, lon2) = (
            -(37.0 + 39.0 / 60.0 + 10.15610 / 3600.0),
            143.0 + 55.0 / 60.0 + 35.38390 / 3600.0,
        );
        let (d, a1, _, ok) = geod_inverse(lat1, lon1, lat2, lon2);
        assert!(ok);
        assert!((d - 54_972.271).abs() < 0.01, "{d}");
        assert!(
            (a1 - (306.0 + 52.0 / 60.0 + 5.37 / 3600.0)).abs() < 1e-3,
            "{a1}"
        );
        let (la, lo) = geod_direct(lat1, lon1, a1, d);
        assert!((la - lat2).abs() < 1e-8 && (lo - lon2).abs() < 1e-8);
    }

    fn lines_to(t: (f64, f64), st: &[(f64, f64)], err: &[f64]) -> Vec<BearingLine> {
        st.iter()
            .zip(err)
            .map(|(&(la, lo), e)| BearingLine {
                lat: la,
                lon: lo,
                bearing_deg: geod_inverse(la, lo, t.0, t.1).1 + e,
                sigma_deg: 2.0,
            })
            .collect()
    }

    #[test]
    fn three_stations_fix() {
        let t = (54.70, 25.30);
        let st = [(54.60, 25.10), (54.80, 25.10), (54.65, 25.60)];
        for m in [FixMethod::Stansfield, FixMethod::MaxLikelihood] {
            let f = fix_position(&lines_to(t, &st, &[0.0; 3]), m);
            assert!(f.ok);
            let (d, _, _, _) = geod_inverse(f.lat, f.lon, t.0, t.1);
            // Stansfield works in a flat local frame: tens of metres here.
            assert!(
                d < if m == FixMethod::Stansfield {
                    100.0
                } else {
                    5.0
                },
                "{m:?} {d}"
            );
            assert!(f.e95.semi_major_m > f.e95.semi_minor_m && f.cep50_m > 0.0);
        }
        // A bad line is rejected.
        let st4 = [
            (54.60, 25.10),
            (54.80, 25.10),
            (54.65, 25.60),
            (54.90, 25.40),
        ];
        let f = fix_position_robust(
            &lines_to(t, &st4, &[0.5, -0.5, 0.3, 40.0]),
            FixMethod::MaxLikelihood,
            3.0,
            6.0,
        );
        assert!(f.ok && f.inliers == 3 && !f.inlier[3], "{f:?}");
        let (d, _, _, _) = geod_inverse(f.lat, f.lon, t.0, t.1);
        assert!(d < 500.0, "{d}");
    }

    #[test]
    fn range_prior_and_bad_input() {
        let l = BearingLine {
            lat: 50.0,
            lon: 10.0,
            bearing_deg: 90.0,
            sigma_deg: 2.0,
        };
        let f = fix_with_range_prior(&l, 20_000.0, 5_000.0);
        assert!(f.ok && f.lon > 10.2);
        assert!((f.e95.orientation_deg - 90.0).abs() < 1e-6);
        let mut bad = l;
        bad.lat = f64::NAN;
        assert!(!fix_position(&[bad, l], FixMethod::MaxLikelihood).ok);
        assert!(!fix_position(&[l, l], FixMethod::MaxLikelihood).ok); // parallel
        assert!(!fix_position_robust(&[l], FixMethod::Stansfield, 3.0, 6.0).ok);
    }
}
