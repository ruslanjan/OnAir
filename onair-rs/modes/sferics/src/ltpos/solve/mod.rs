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

mod matcher;
mod tdoa;

pub use matcher::*;
pub use tdoa::*;
