// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn descend(c: &mut Ctx, mut lat: f64, mut lon: f64, so: &SolveOpts) -> Descent {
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

pub(super) fn centroid(ob: &[Obs], used: &[bool]) -> (f64, f64) {
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    for (o, _) in ob.iter().zip(used).filter(|(_, u)| **u) {
        let (p, l) = (o.lat * DEG, o.lon * DEG);
        x += p.cos() * l.cos();
        y += p.cos() * l.sin();
        z += p.sin();
    }
    (z.atan2(x.hypot(y)) / DEG, y.atan2(x) / DEG)
}

pub(super) fn dof_of(c: &Ctx) -> i32 {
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
pub(super) struct Cand {
    pub(super) cost: f64,
    pub(super) lat: f64,
    pub(super) lon: f64,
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
    pub(super) pend: VecDeque<Det>,
    pub(super) st: MatchStats,
}
