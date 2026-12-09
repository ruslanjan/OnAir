// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Lightning position: WGS-84 geodesics (Vincenty), the propagation models, the robust TDOA least squares with its
//! error ellipse, and the server's matching of detections into strikes. Port of core/src/sferics/ltpos_solve.cpp.

use super::time::{C, TimeSrc};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::f64::consts::PI;

const DEG: f64 = PI / 180.0;
const A: f64 = 6_378_137.0;
const F: f64 = 1.0 / 298.257_223_563;
const B: f64 = A * (1.0 - F);
const E2: f64 = F * (2.0 - F);
const R_MEAN: f64 = 6_371_008.8;

fn sphere_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let (p1, p2, dl) = (lat1 * DEG, lat2 * DEG, (lon2 - lon1) * DEG);
    let h = ((p2 - p1) / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * R_MEAN * h.sqrt().min(1.0).asin()
}

fn norm_lon(l: f64) -> f64 {
    if !l.is_finite() {
        return 0.0;
    }
    let mut r = (l + 180.0).rem_euclid(360.0) - 180.0;
    if r <= -180.0 {
        r += 360.0;
    }
    r
}

/// WGS-84 distance (Vincenty), metres, and the azimuth at point 1, degrees.
pub fn geodesic_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> (f64, f64) {
    if !(lat1.is_finite() && lon1.is_finite() && lat2.is_finite() && lon2.is_finite()) {
        return (0.0, 0.0);
    }
    let l = norm_lon(lon2 - lon1) * DEG;
    let u1 = ((1.0 - F) * (lat1 * DEG).tan()).atan();
    let u2 = ((1.0 - F) * (lat2 * DEG).tan()).atan();
    let (su1, cu1, su2, cu2) = (u1.sin(), u1.cos(), u2.sin(), u2.cos());
    let mut lam = l;
    let (mut ss, mut cs, mut sig, mut ca2, mut c2sm, mut sl, mut cl);
    let mut it = 0;
    loop {
        sl = lam.sin();
        cl = lam.cos();
        ss = ((cu2 * sl).powi(2) + (cu1 * su2 - su1 * cu2 * cl).powi(2)).sqrt();
        if ss == 0.0 {
            return (0.0, 0.0);
        }
        cs = su1 * su2 + cu1 * cu2 * cl;
        sig = ss.atan2(cs);
        let sa = cu1 * cu2 * sl / ss;
        ca2 = 1.0 - sa * sa;
        c2sm = if ca2 != 0.0 {
            cs - 2.0 * su1 * su2 / ca2
        } else {
            0.0
        };
        let c = F / 16.0 * ca2 * (4.0 + F * (4.0 - 3.0 * ca2));
        let lam_p = lam;
        lam =
            l + (1.0 - c) * F * sa * (sig + c * ss * (c2sm + c * cs * (-1.0 + 2.0 * c2sm * c2sm)));
        it += 1;
        if (lam - lam_p).abs() <= 1e-12 || it >= 200 {
            break;
        }
    }
    if it >= 200 {
        return (sphere_m(lat1, lon1, lat2, lon2), 0.0);
    }
    let u2s = ca2 * (A * A - B * B) / (B * B);
    let aa = 1.0 + u2s / 16384.0 * (4096.0 + u2s * (-768.0 + u2s * (320.0 - 175.0 * u2s)));
    let bb = u2s / 1024.0 * (256.0 + u2s * (-128.0 + u2s * (74.0 - 47.0 * u2s)));
    let ds = bb
        * ss
        * (c2sm
            + bb / 4.0
                * (cs * (-1.0 + 2.0 * c2sm * c2sm)
                    - bb / 6.0 * c2sm * (-3.0 + 4.0 * ss * ss) * (-3.0 + 4.0 * c2sm * c2sm)));
    let mut az = (cu2 * sl).atan2(cu1 * su2 - su1 * cu2 * cl) / DEG;
    if az < 0.0 {
        az += 360.0;
    }
    (B * aa * (sig - ds), az)
}

/// The point at this azimuth and distance from (lat, lon), WGS-84.
pub fn geodesic_direct(lat: f64, lon: f64, az_deg: f64, dist_m: f64) -> (f64, f64) {
    let a1 = az_deg * DEG;
    let (sa1, ca1) = (a1.sin(), a1.cos());
    let tu1 = (1.0 - F) * (lat * DEG).tan();
    let cu1 = 1.0 / (1.0 + tu1 * tu1).sqrt();
    let su1 = tu1 * cu1;
    let s1 = tu1.atan2(ca1);
    let sa = cu1 * sa1;
    let ca2 = 1.0 - sa * sa;
    let u2 = ca2 * (A * A - B * B) / (B * B);
    let aa = 1.0 + u2 / 16384.0 * (4096.0 + u2 * (-768.0 + u2 * (320.0 - 175.0 * u2)));
    let bb = u2 / 1024.0 * (256.0 + u2 * (-128.0 + u2 * (74.0 - 47.0 * u2)));
    let mut sig = dist_m / (B * aa);
    let (mut c2sm, mut ss, mut cs);
    let mut it = 0;
    loop {
        c2sm = (2.0 * s1 + sig).cos();
        ss = sig.sin();
        cs = sig.cos();
        let ds = bb
            * ss
            * (c2sm
                + bb / 4.0
                    * (cs * (-1.0 + 2.0 * c2sm * c2sm)
                        - bb / 6.0 * c2sm * (-3.0 + 4.0 * ss * ss) * (-3.0 + 4.0 * c2sm * c2sm)));
        let sig_p = sig;
        sig = dist_m / (B * aa) + ds;
        it += 1;
        if (sig - sig_p).abs() <= 1e-12 || it >= 200 {
            break;
        }
    }
    let tmp = su1 * ss - cu1 * cs * ca1;
    let lat2 = (su1 * cs + cu1 * ss * ca1).atan2((1.0 - F) * (sa * sa + tmp * tmp).sqrt()) / DEG;
    let lam = (ss * sa1).atan2(cu1 * cs - su1 * ss * ca1);
    let c = F / 16.0 * ca2 * (4.0 + F * (4.0 - 3.0 * ca2));
    let l =
        lam - (1.0 - c) * F * sa * (sig + c * ss * (c2sm + c * cs * (-1.0 + 2.0 * c2sm * c2sm)));
    (lat2, norm_lon(lon + l / DEG))
}

#[derive(Clone, Copy, Debug)]
pub struct PropModel {
    /// Ground-wave group velocity over c.
    pub velocity_factor: f64,
    /// Long paths by ionosphere hops instead of the ground wave.
    pub hops: bool,
    pub hop_height_km: f64,
    pub hop_from_km: f64,
    pub hop_max_km: f64,
}

impl Default for PropModel {
    fn default() -> Self {
        PropModel {
            velocity_factor: 0.9993,
            hops: false,
            hop_height_km: 80.0,
            hop_from_km: 1500.0,
            hop_max_km: 3000.0,
        }
    }
}

/// Travel time over a path of this ground length, seconds.
pub fn propagation_s(pm: &PropModel, dist_m: f64) -> f64 {
    let vf = if pm.velocity_factor > 0.5 {
        pm.velocity_factor
    } else {
        0.9993
    };
    if !pm.hops || dist_m < pm.hop_from_km * 1e3 {
        return dist_m / (C * vf);
    }
    let h = pm.hop_height_km * 1e3;
    let n = ((dist_m / (pm.hop_max_km.max(500.0) * 1e3)).ceil() as i32).clamp(1, 100);
    let half = dist_m / R_MEAN / n as f64 / 2.0;
    let l =
        (R_MEAN * R_MEAN + (R_MEAN + h).powi(2) - 2.0 * R_MEAN * (R_MEAN + h) * half.cos()).sqrt();
    2.0 * n as f64 * l / C
}

/// Chi-square quantile (Wilson-Hilferty).
pub fn chi2_quantile(p: f64, dof: i32) -> f64 {
    if dof <= 0 {
        return 0.0;
    }
    let pp = p.clamp(0.5, 0.999_999);
    let t = (-2.0 * (1.0 - pp).ln()).sqrt();
    let z = t
        - (2.515517 + 0.802853 * t + 0.010328 * t * t)
            / (1.0 + 1.432788 * t + 0.189269 * t * t + 0.001308 * t * t * t);
    let k = dof as f64;
    let a = 2.0 / (9.0 * k);
    let c = 1.0 - a + z * a.sqrt();
    k * c * c * c
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Obs {
    pub station: u32,
    pub lat: f64,
    pub lon: f64,
    /// Arrival, seconds from the group's reference time.
    pub t_s: f64,
    pub sigma_s: f64,
    /// Clock group: 0 = UTC; others: common view without a UTC tie, one offset each.
    pub group: i32,
    /// > 0: known only modulo this (s).
    pub amb_s: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct SolveOpts {
    pub max_iter: i32,
    pub huber_k: f64,
    pub outlier_sigma: f64,
    pub chi2_prob: f64,
    pub search_km: f64,
    pub allow_three: bool,
}

impl Default for SolveOpts {
    fn default() -> Self {
        SolveOpts {
            max_iter: 30,
            huber_k: 2.5,
            outlier_sigma: 4.0,
            chi2_prob: 0.999,
            search_km: 4000.0,
            allow_three: true,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Fix {
    pub ok: bool,
    pub lat: f64,
    pub lon: f64,
    pub t0_s: f64,
    /// 95 % error ellipse.
    pub semi_major_m: f64,
    pub semi_minor_m: f64,
    pub major_az_deg: f64,
    pub sigma_north_m: f64,
    pub sigma_east_m: f64,
    pub chi2: f64,
    pub rms_s: f64,
    pub dof: i32,
    pub used: i32,
    pub unchecked: bool,
    pub ambiguous: bool,
    pub dropped: Vec<u32>,
    pub residual_s: Vec<f64>,
    pub why: String,
}

struct Ctx<'a> {
    obs: &'a [Obs],
    pm: &'a PropModel,
    used: Vec<bool>,
    hop: Vec<bool>,
    gi: Vec<usize>,
    g: usize,
}

fn travel(c: &Ctx, i: usize, lat: f64, lon: f64) -> f64 {
    let o = &c.obs[i];
    let mut pm = *c.pm;
    pm.hops = c.hop[i];
    if pm.hops {
        pm.hop_from_km = 0.0;
    }
    propagation_s(&pm, geodesic_m(lat, lon, o.lat, o.lon).0)
}

#[derive(Clone, Default)]
struct Eval {
    tt: Vec<f64>,
    r: Vec<f64>,
    t0: Vec<f64>,
    chi2: f64,
}

fn evaluate(c: &Ctx, lat: f64, lon: f64, weights: Option<&[f64]>) -> Eval {
    let ob = c.obs;
    let n = ob.len();
    let mut tt = vec![0.0; n];
    let mut t = vec![0.0; n];
    let mut r = vec![f64::NAN; n];
    let mut t0 = vec![0.0; c.g];
    for i in 0..n {
        if c.used[i] {
            tt[i] = travel(c, i, lat, lon);
            t[i] = ob[i].t_s;
        }
    }
    for g in 0..c.g {
        let mut a: Option<usize> = None;
        for i in 0..n {
            if !c.used[i] || c.gi[i] != g {
                continue;
            }
            let better = match a {
                None => true,
                Some(a) => {
                    let (x, y) = (&ob[i], &ob[a]);
                    if (x.amb_s > 0.0) != (y.amb_s > 0.0) {
                        x.amb_s <= 0.0
                    } else {
                        x.sigma_s < y.sigma_s
                    }
                }
            };
            if better {
                a = Some(i);
            }
        }
        let Some(a) = a else { continue };
        let v0 = t[a] - tt[a];
        let (mut sw, mut sv) = (0.0, 0.0);
        for i in 0..n {
            if !c.used[i] || c.gi[i] != g {
                continue;
            }
            if ob[i].amb_s > 0.0 {
                let v = t[i] - tt[i];
                t[i] -= ((v - v0) / ob[i].amb_s).round() * ob[i].amb_s;
            }
            let w = weights.map(|w| w[i]).unwrap_or(1.0) / (ob[i].sigma_s * ob[i].sigma_s);
            sw += w;
            sv += w * (t[i] - tt[i]);
        }
        t0[g] = if sw > 0.0 { sv / sw } else { 0.0 };
    }
    let mut chi2 = 0.0;
    for i in 0..n {
        if !c.used[i] {
            continue;
        }
        r[i] = t[i] - tt[i] - t0[c.gi[i]];
        chi2 += (r[i] / ob[i].sigma_s).powi(2);
    }
    Eval { tt, r, t0, chi2 }
}

fn solve_linear(a: &mut [f64], b: &mut [f64], n: usize) -> bool {
    for c in 0..n {
        let mut p = c;
        for r in c + 1..n {
            if a[r * n + c].abs() > a[p * n + c].abs() {
                p = r;
            }
        }
        if !(a[p * n + c].abs() >= 1e-300) {
            return false;
        }
        if p != c {
            for k in 0..n {
                a.swap(p * n + k, c * n + k);
            }
            b.swap(p, c);
        }
        for r in 0..n {
            if r == c {
                continue;
            }
            let f = a[r * n + c] / a[c * n + c];
            if f == 0.0 {
                continue;
            }
            for k in c..n {
                a[r * n + k] -= f * a[c * n + k];
            }
            b[r] -= f * b[c];
        }
    }
    for c in 0..n {
        b[c] /= a[c * n + c];
    }
    true
}

fn invert(a: &[f64], n: usize) -> Option<Vec<f64>> {
    let mut inv = vec![0.0; n * n];
    for col in 0..n {
        let mut aa = a.to_vec();
        let mut b = vec![0.0; n];
        b[col] = 1.0;
        if !solve_linear(&mut aa, &mut b, n) {
            return None;
        }
        for r in 0..n {
            inv[r * n + col] = b[r];
        }
    }
    Some(inv)
}

/// Metres per degree north and east.
fn metres(lat: f64) -> (f64, f64) {
    let s = (lat * DEG).sin();
    let w = (1.0 - E2 * s * s).sqrt();
    let mn = A * (1.0 - E2) / (w * w * w) * DEG;
    let mut me = A / w * (lat * DEG).cos() * DEG;
    if me.abs() < 1.0 {
        me = 1.0;
    }
    (mn, me)
}

#[derive(Clone, Default)]
struct Descent {
    lat: f64,
    lon: f64,
    chi2: f64,
    ok: bool,
    nm: Vec<f64>,
    ev: Eval,
}

fn normal_matrix(
    c: &Ctx,
    lat: f64,
    lon: f64,
    e: &Eval,
    hw: Option<&mut [f64]>,
    so: &SolveOpts,
) -> (Vec<f64>, Vec<f64>) {
    let ob = c.obs;
    let p_n = 2 + c.g;
    let (mn, me) = metres(lat);
    let h = 2.0;
    let mut a = vec![0.0; p_n * p_n];
    let mut b = vec![0.0; p_n];
    let mut hw = hw;
    for i in 0..ob.len() {
        if !c.used[i] {
            continue;
        }
        let dtn = (travel(c, i, lat + h / mn, lon) - e.tt[i]) / h;
        let dte = (travel(c, i, lat, lon + h / me) - e.tt[i]) / h;
        let mut j = vec![0.0; p_n];
        j[0] = dtn;
        j[1] = dte;
        j[2 + c.gi[i]] = 1.0;
        let w = match hw.as_deref_mut() {
            Some(hw) => {
                let z = (e.r[i] / ob[i].sigma_s).abs();
                hw[i] = if z > so.huber_k { so.huber_k / z } else { 1.0 };
                hw[i] / (ob[i].sigma_s * ob[i].sigma_s)
            }
            None => 1.0 / (ob[i].sigma_s * ob[i].sigma_s),
        };
        for p in 0..p_n {
            b[p] += w * j[p] * e.r[i];
            for q in 0..p_n {
                a[p * p_n + q] += w * j[p] * j[q];
            }
        }
    }
    (a, b)
}

fn set_hops(c: &mut Ctx, lat: f64, lon: f64) {
    for i in 0..c.obs.len() {
        c.hop[i] = c.pm.hops
            && geodesic_m(lat, lon, c.obs[i].lat, c.obs[i].lon).0 >= c.pm.hop_from_km * 1e3;
    }
}

fn descend(c: &mut Ctx, mut lat: f64, mut lon: f64, so: &SolveOpts) -> Descent {
    let n = c.obs.len();
    let p_n = 2 + c.g;
    set_hops(c, lat, lon);
    let mut hw = vec![1.0; n];
    for _ in 0..so.max_iter.clamp(1, 200) {
        let e = evaluate(c, lat, lon, Some(&hw));
        let (mn, me) = metres(lat);
        let (mut a, mut b) = normal_matrix(c, lat, lon, &e, Some(&mut hw), so);
        for p in 0..2 {
            a[p * p_n + p] *= 1.0 + 1e-9;
        }
        if !solve_linear(&mut a, &mut b, p_n) {
            return Descent::default();
        }
        let (mut dn, mut de) = (b[0], b[1]);
        let step = dn.hypot(de);
        if !step.is_finite() {
            return Descent::default();
        }
        if step > 500e3 {
            dn *= 500e3 / step;
            de *= 500e3 / step;
        }
        lat += dn / mn;
        lon = norm_lon(lon + de / me);
        lat = lat.clamp(-89.9, 89.9);
        if step < 0.05 {
            break;
        }
    }
    let e = evaluate(c, lat, lon, None);
    let (a, _) = normal_matrix(c, lat, lon, &e, None, so);
    Descent {
        lat,
        lon,
        chi2: e.chi2,
        ok: e.chi2.is_finite(),
        nm: a,
        ev: e,
    }
}

fn centroid(ob: &[Obs], used: &[bool]) -> (f64, f64) {
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    for (o, _) in ob.iter().zip(used).filter(|(_, u)| **u) {
        let (p, l) = (o.lat * DEG, o.lon * DEG);
        x += p.cos() * l.cos();
        y += p.cos() * l.sin();
        z += p.sin();
    }
    (z.atan2(x.hypot(y)) / DEG, y.atan2(x) / DEG)
}

fn dof_of(c: &Ctx) -> i32 {
    let mut n = 0;
    let mut g = BTreeSet::new();
    for i in 0..c.used.len() {
        if c.used[i] {
            n += 1;
            g.insert(c.gi[i]);
        }
    }
    n - 2 - g.len() as i32
}

#[derive(Clone, Copy)]
struct Cand {
    cost: f64,
    lat: f64,
    lon: f64,
}

/// The robust TDOA fix of a set of arrival times.
pub fn solve_tdoa(obs: &[Obs], pm: &PropModel, so: &SolveOpts) -> Fix {
    let mut f = Fix::default();
    let n = obs.len();
    if n > 256 {
        f.why = "too many stations".into();
        return f;
    }
    let mut gmap: BTreeMap<i32, usize> = BTreeMap::new();
    let mut gi = Vec::with_capacity(n);
    for o in obs {
        let k = gmap.len();
        gi.push(*gmap.entry(o.group).or_insert(k));
    }
    let mut c = Ctx {
        obs,
        pm,
        used: obs
            .iter()
            .map(|o| {
                o.sigma_s > 0.0
                    && o.sigma_s.is_finite()
                    && o.t_s.is_finite()
                    && o.lat.is_finite()
                    && o.lon.is_finite()
                    && o.amb_s.is_finite()
            })
            .collect(),
        hop: vec![false; n],
        gi,
        g: gmap.len(),
    };
    for g in 0..c.g {
        let k = (0..n).filter(|&i| c.used[i] && c.gi[i] == g).count();
        if k < 2 {
            for i in 0..n {
                if c.gi[i] == g {
                    c.used[i] = false;
                }
            }
        }
    }
    if dof_of(&c) < if so.allow_three { 0 } else { 1 } {
        f.why = "too few stations".into();
        return f;
    }
    let (cl, co) = centroid(obs, &c.used);
    const RADII_KM: [f64; 16] = [
        0.0, 30.0, 80.0, 150.0, 250.0, 400.0, 600.0, 900.0, 1300.0, 1800.0, 2500.0, 3200.0, 4000.0,
        5000.0, 6500.0, 8000.0,
    ];
    let mut cands = Vec::new();
    for &rk in RADII_KM.iter() {
        if rk > so.search_km {
            break;
        }
        let nb = if rk == 0.0 { 1 } else { 24 };
        for k in 0..nb {
            let (la, lo) = if rk > 0.0 {
                geodesic_direct(
                    cl,
                    co,
                    k as f64 * 15.0 + if rk > 1000.0 { 7.5 } else { 0.0 },
                    rk * 1e3,
                )
            } else {
                (cl, co)
            };
            set_hops(&mut c, la, lo);
            let e = evaluate(&c, la, lo, None);
            cands.push(Cand {
                cost: e.chi2,
                lat: la,
                lon: lo,
            });
        }
    }
    cands.sort_by(|a, b| a.cost.total_cmp(&b.cost));
    let mut starts: Vec<Cand> = Vec::new();
    for k in &cands {
        if starts
            .iter()
            .all(|s| geodesic_m(k.lat, k.lon, s.lat, s.lon).0 >= 150e3)
        {
            starts.push(*k);
        }
        if starts.len() >= 5 {
            break;
        }
    }
    let run_all = |c: &mut Ctx, starts: &[Cand]| -> Vec<Descent> {
        let mut all: Vec<Descent> = starts
            .iter()
            .map(|s| descend(c, s.lat, s.lon, so))
            .filter(|d| d.ok)
            .collect();
        all.sort_by(|a, b| a.chi2.total_cmp(&b.chi2));
        all
    };
    let mut all = run_all(&mut c, &starts);
    if all.is_empty() {
        f.why = "no convergence".into();
        return f;
    }
    loop {
        let b = &all[0];
        if dof_of(&c) < 2 {
            break;
        }
        let mut worst = n;
        let mut wz = 0.0;
        for i in 0..n {
            if c.used[i] && b.ev.r[i].is_finite() {
                let z = (b.ev.r[i] / obs[i].sigma_s).abs();
                if z > wz {
                    wz = z;
                    worst = i;
                }
            }
        }
        if worst == n || wz <= so.outlier_sigma {
            break;
        }
        c.used[worst] = false;
        f.dropped.push(obs[worst].station);
        starts.insert(
            0,
            Cand {
                cost: 0.0,
                lat: b.lat,
                lon: b.lon,
            },
        );
        all = run_all(&mut c, &starts);
        if all.is_empty() {
            f.why = "no convergence".into();
            return f;
        }
    }
    let best = &all[0];
    let dof = dof_of(&c);
    f.dof = dof;
    f.chi2 = best.chi2;
    f.lat = best.lat;
    f.lon = best.lon;
    f.residual_s = best.ev.r.clone();
    let mut ss = 0.0;
    for i in 0..n {
        if c.used[i] {
            f.used += 1;
            ss += best.ev.r[i] * best.ev.r[i];
        }
    }
    f.rms_s = if f.used > 0 {
        (ss / f.used as f64).sqrt()
    } else {
        0.0
    };
    let g0 = gmap.get(&0).copied().unwrap_or(0);
    f.t0_s = best.ev.t0.get(g0).copied().unwrap_or(0.0);
    let p_n = 2 + c.g;
    let mut nm = best.nm.clone();
    for g in 0..c.g {
        if !(0..n).any(|i| c.used[i] && c.gi[i] == g) {
            nm[(2 + g) * p_n + 2 + g] = 1.0;
        }
    }
    let Some(cov) = invert(&nm, p_n) else {
        f.why = "singular geometry".into();
        return f;
    };
    let scale = if dof > 0 {
        (best.chi2 / dof as f64).max(1.0)
    } else {
        1.0
    };
    let (cnn, cee, cne) = (cov[0] * scale, cov[p_n + 1] * scale, cov[1] * scale);
    let tr = cnn + cee;
    let det = cnn * cee - cne * cne;
    let disc = (tr * tr / 4.0 - det).max(0.0).sqrt();
    let l1 = tr / 2.0 + disc;
    let l2 = (tr / 2.0 - disc).max(0.0);
    let k95 = 2.4477;
    f.semi_major_m = k95 * l1.max(0.0).sqrt();
    f.semi_minor_m = k95 * l2.sqrt();
    let mut az = 0.5 * (2.0 * cne).atan2(cnn - cee) / DEG;
    if az < 0.0 {
        az += 180.0;
    }
    f.major_az_deg = az;
    f.sigma_north_m = cnn.max(0.0).sqrt();
    f.sigma_east_m = cee.max(0.0).sqrt();
    if dof >= 1 && best.chi2 > chi2_quantile(so.chi2_prob, dof) {
        f.why = "the times do not fit one position (chi-square)".into();
        return f;
    }
    if dof == 0 {
        f.unchecked = true;
        f.ambiguous = all.iter().skip(1).any(|d| {
            d.chi2 < 1.0
                && geodesic_m(d.lat, d.lon, best.lat, best.lon).0 > (3.0 * f.semi_major_m).max(5e3)
        });
    }
    if !f.semi_major_m.is_finite() {
        f.why = "singular geometry".into();
        return f;
    }
    f.ok = true;
    f
}

// ---------------------------------------------------------------------------------------------- matching
/// One detection on the server.
#[derive(Clone, Copy, Debug, Default)]
pub struct Det {
    pub station: u32,
    /// Corrected arrival (UTC, or the station's common-view clock group), ns.
    pub t_ns: i64,
    pub sigma_ns: f64,
    /// Usable for the fix; else only for association.
    pub fine: bool,
    pub group: i32,
    pub amb_ns: f64,
    pub lat: f64,
    pub lon: f64,
    pub peak_db: f32,
    pub amp: f32,
    pub width_us: f32,
    pub rise_us: f32,
    pub freq_hz: f32,
    pub src: TimeSrc,
}

#[derive(Clone, Copy, Debug)]
pub struct MatchOpts {
    pub hold_s: f64,
    pub min_stations: i32,
    pub slack_ns: f64,
    pub max_width_ratio: f64,
    pub max_pending: usize,
}

impl Default for MatchOpts {
    fn default() -> Self {
        MatchOpts {
            hold_s: 2.0,
            min_stations: 4,
            slack_ns: 2000.0,
            max_width_ratio: 8.0,
            max_pending: 20000,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Strike {
    pub fix: Fix,
    pub time_ns: i64,
    pub stations: Vec<u32>,
    pub also_heard: Vec<u32>,
    pub utc: bool,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MatchStats {
    pub groups: u64,
    pub fixes: u64,
    pub rejected: u64,
    pub unmatched: u64,
    pub coarse_only: u64,
    pub too_few: u64,
}

/// Groups detections of one strike from different stations, rejects false matches and solves.
#[derive(Clone, Debug, Default)]
pub struct Matcher {
    pub o: MatchOpts,
    pub pm: PropModel,
    pub so: SolveOpts,
    pend: VecDeque<Det>,
    st: MatchStats,
}

impl Matcher {
    pub fn new(o: MatchOpts, pm: PropModel, so: SolveOpts) -> Matcher {
        Matcher {
            o,
            pm,
            so,
            pend: VecDeque::new(),
            st: MatchStats::default(),
        }
    }
    pub fn stats(&self) -> &MatchStats {
        &self.st
    }
    pub fn pending(&self) -> usize {
        self.pend.len()
    }
    pub fn add(&mut self, d: Det) {
        let i = self.pend.partition_point(|x| x.t_ns <= d.t_ns);
        self.pend.insert(i, d);
        while self.pend.len() > self.o.max_pending.max(1) {
            self.pend.pop_front();
            self.st.unmatched += 1;
        }
    }

    /// Solves every detection older than now - hold; returns the strikes found.
    pub fn process(&mut self, now_ns: i64) -> Vec<Strike> {
        let mut out = Vec::new();
        let hold = (self.o.hold_s * 1e9) as i64;
        let vmin = C * 0.98;
        while let Some(&seed) = self.pend.front() {
            if seed.t_ns >= now_ns.saturating_sub(hold) {
                break;
            }
            let mut cand: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
            for j in 1..self.pend.len() {
                let d = &self.pend[j];
                let base = geodesic_m(seed.lat, seed.lon, d.lat, d.lon).0 / vmin * 1e9;
                let win = base
                    + self.o.slack_ns
                    + 5.0 * seed.sigma_ns.hypot(d.sigma_ns)
                    + 3.0 * seed.amb_ns.max(d.amb_ns);
                let dt = d.t_ns.saturating_sub(seed.t_ns) as f64;
                if dt > 0.1e9 + 10.0 * seed.sigma_ns {
                    break;
                }
                if d.station == seed.station || dt.abs() > win {
                    continue;
                }
                if seed.width_us > 0.0
                    && d.width_us > 0.0
                    && (seed.width_us.max(d.width_us) / seed.width_us.min(d.width_us)) as f64
                        > self.o.max_width_ratio
                {
                    continue;
                }
                cand.entry(d.station).or_default().push(j);
            }
            for v in cand.values_mut() {
                v.sort_by_key(|&a| self.pend[a].t_ns.saturating_sub(seed.t_ns).unsigned_abs());
            }
            let mut pick: BTreeMap<u32, usize> = cand.keys().map(|&k| (k, 0)).collect();
            self.st.groups += 1;
            let mut solved = false;
            for attempt in 0..8 {
                let mut idx = vec![0usize];
                for (k, &p) in &pick {
                    idx.push(cand[k][p]);
                }
                let mut fine: Vec<usize> =
                    idx.iter().copied().filter(|&k| self.pend[k].fine).collect();
                let mut again = true;
                while again && fine.len() > 2 {
                    again = false;
                    let mut bad = vec![0; fine.len()];
                    for a in 0..fine.len() {
                        for b in a + 1..fine.len() {
                            let (x, y) = (&self.pend[fine[a]], &self.pend[fine[b]]);
                            if x.group != y.group {
                                continue;
                            }
                            let lim = geodesic_m(x.lat, x.lon, y.lat, y.lon).0 / vmin * 1e9
                                + self.o.slack_ns
                                + 5.0 * x.sigma_ns.hypot(y.sigma_ns)
                                + 3.0 * x.amb_ns.max(y.amb_ns);
                            if (x.t_ns.saturating_sub(y.t_ns) as f64).abs() > lim {
                                bad[a] += 1;
                                bad[b] += 1;
                            }
                        }
                    }
                    let mut w = 0;
                    for a in 1..fine.len() {
                        if bad[a] > bad[w] || (bad[a] == bad[w] && fine[a] != 0 && fine[w] == 0) {
                            w = a;
                        }
                    }
                    if bad[w] > 0 && fine[w] != 0 {
                        fine.remove(w);
                        again = true;
                    }
                }
                if (fine.len() as i32) < self.o.min_stations.clamp(3, 64) {
                    if attempt == 0 {
                        if idx.len() >= 3 {
                            self.st.coarse_only += 1;
                        } else {
                            self.st.too_few += 1;
                        }
                    }
                    break;
                }
                let ob: Vec<Obs> = fine
                    .iter()
                    .map(|&k| {
                        let d = &self.pend[k];
                        Obs {
                            station: d.station,
                            lat: d.lat,
                            lon: d.lon,
                            t_s: d.t_ns.saturating_sub(seed.t_ns) as f64 * 1e-9,
                            sigma_s: d.sigma_ns.max(1.0) * 1e-9,
                            group: d.group,
                            amb_s: d.amb_ns * 1e-9,
                        }
                    })
                    .collect();
                let mut so = self.so;
                so.allow_three = self.o.min_stations <= 3;
                let fx = solve_tdoa(&ob, &self.pm, &so);
                if fx.ok {
                    solved = true;
                    let mut sk = Strike {
                        time_ns: seed.t_ns.saturating_add((fx.t0_s * 1e9).round() as i64),
                        ..Default::default()
                    };
                    let dropped: BTreeSet<u32> = fx.dropped.iter().copied().collect();
                    let mut used = Vec::new();
                    let mut g0 = false;
                    for &q in &fine {
                        let d = &self.pend[q];
                        if dropped.contains(&d.station) {
                            continue;
                        }
                        sk.stations.push(d.station);
                        used.push(q);
                        if d.group == 0 {
                            g0 = true;
                        }
                    }
                    sk.utc = g0;
                    for &k in &idx {
                        let d = &self.pend[k];
                        if d.fine {
                            continue;
                        }
                        let tt =
                            propagation_s(&self.pm, geodesic_m(fx.lat, fx.lon, d.lat, d.lon).0)
                                * 1e9;
                        if (d.t_ns.saturating_sub(sk.time_ns) as f64 - tt).abs()
                            <= 5.0 * d.sigma_ns + self.o.slack_ns
                        {
                            sk.also_heard.push(d.station);
                            used.push(k);
                        }
                    }
                    sk.fix = fx;
                    used.sort_unstable();
                    used.dedup();
                    let seed_used = used.first() == Some(&0);
                    for &q in used.iter().rev() {
                        self.pend.remove(q);
                    }
                    if !seed_used {
                        self.pend.pop_front();
                    }
                    out.push(sk);
                    self.st.fixes += 1;
                    break;
                }
                let mut worst_st = None;
                let mut wz = -1.0;
                for (q, o) in ob.iter().enumerate() {
                    if fx.residual_s.len() != ob.len() || !fx.residual_s[q].is_finite() {
                        continue;
                    }
                    let z = (fx.residual_s[q] / o.sigma_s).abs();
                    if z > wz
                        && let (Some(&p), Some(c)) = (pick.get(&o.station), cand.get(&o.station))
                        && p + 1 < c.len()
                    {
                        wz = z;
                        worst_st = Some(o.station);
                    }
                }
                let Some(ws) = worst_st else {
                    self.st.rejected += 1;
                    break;
                };
                if let Some(p) = pick.get_mut(&ws) {
                    *p += 1;
                }
                if attempt == 7 {
                    self.st.rejected += 1;
                }
            }
            if !solved {
                self.pend.pop_front();
                self.st.unmatched += 1;
            }
        }
        out
    }
}

/// Great-circle (sphere 6371 km) distance, km, and the initial bearing, degrees 0..360.
pub fn great_circle(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> (f64, f64) {
    let (p1, p2, dl) = (lat1 * DEG, lat2 * DEG, (lon2 - lon1) * DEG);
    let a = ((p2 - p1) / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    let d = 2.0 * 6371.0 * a.min(1.0).sqrt().asin();
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    (d, (y.atan2(x) / DEG + 360.0).rem_euclid(360.0))
}
