// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

// section 5.2: ray-path modes and the root-sum-square field
pub(super) fn short_path_field(p: &Path, g: &Gc, r12: f64, sfi12: f64, o: &mut Prediction) -> f64 {
    let d = g.d.max(1.0);
    let f = p.f_mhz;
    let m = cp_at(g, d / 2.0, p, r12, sfi12);
    let t1 = cp_at(g, 1000f64.min(d / 2.0), p, r12, sfi12);
    let r1 = cp_at(g, (d - 1000.0).max(d / 2.0), p, r12, sfi12);
    o.fo_f2_mid = m.c.fo_f2;
    o.fo_e_mid = m.c.fo_e;
    o.m3000_mid = m.c.m3000;
    let pt_dbkw = p.tx_power_dbw - 30.0;
    let fo_e_scr = if d <= 2000.0 {
        m.c.fo_e
    } else {
        t1.c.fo_e.max(r1.c.fo_e)
    };
    let fo_e_muf = if d <= 2000.0 {
        m.c.fo_e
    } else {
        t1.c.fo_e.min(r1.c.fo_e)
    };
    let mut lh = 0.0;
    for x in [1000f64.min(d / 2.0), d / 2.0, (d - 1000.0).max(d / 2.0)] {
        let (la, lo) = g.at(x);
        lh += lh_at(la, lo, p.month, p.utc_hour, d > 2500.0);
    }
    lh /= 3.0;
    let mut sum_e = 0.0;
    let (mut bmuf_e, mut bmuf_f) = (0.0, 0.0);
    o.modes.clear();
    let mut add_mode = |mut md: Mode, o: &mut Prediction| {
        let sl = slant_km(md.hops, md.hop_km, md.elev_deg);
        let e300 = elevation_deg(md.hop_km, 300.0);
        let gx = ground_to_height_km(e300.max(0.1), 90.0);
        let mut li = 0.0;
        for h in 0..md.hops {
            let hf = f64::from(h);
            let a = g.at(hf * md.hop_km + gx);
            let b = g.at((hf + 1.0) * md.hop_km - gx);
            li += absorption_hop_db(f, md.elev_deg, a, b, p.month, p.utc_hour, r12);
        }
        md.absorption_db = li;
        let fb = md.basic_muf_mhz;
        if f > fb {
            md.above_muf_db = if md.layer == 'E' {
                (130.0 * (f / fb - 1.0).powi(2)).min(81.0)
            } else {
                (36.0 * (f / fb - 1.0).sqrt()).min(62.0)
            };
        }
        md.ground_db = 2.0 * f64::from(md.hops - 1);
        md.auroral_db = lh;
        md.loss_db = 32.45
            + 20.0 * f.log10()
            + 20.0 * sl.log10()
            + li
            + md.above_muf_db
            + md.ground_db
            + md.auroral_db
            + LZ;
        md.field_dbuv = 136.6 + pt_dbkw + p.tx_gain_dbi + 20.0 * f.log10() - md.loss_db;
        md.delay_ms = sl / 299_792.458 * 1e3;
        if !md.screened {
            sum_e += 10f64.powf(md.field_dbuv / 10.0);
        }
        o.modes.push(md);
    };
    if d <= 4000.0 {
        let n0 = (d / 2000.0).ceil() as u32;
        for n in n0..n0 + 3 {
            let hop = d / f64::from(n);
            let elev = elevation_deg(hop, 110.0);
            if elev < 0.0 {
                continue;
            }
            let md = Mode {
                layer: 'E',
                hops: n,
                hop_km: hop,
                mirror_km: 110.0,
                elev_deg: elev,
                basic_muf_mhz: fo_e_muf * incidence_sec(elev, 110.0),
                ..Mode::default()
            };
            if n == n0 {
                bmuf_e = md.basic_muf_mhz;
            }
            add_mode(md, o);
        }
    }
    let dmax = dmax_km(&m.c, true);
    let n0 = ((d / dmax).ceil() as u32).max(1);
    let d0 = d / f64::from(n0);
    let ta = cp_at(g, d0 / 2.0, p, r12, sfi12);
    let ra = cp_at(g, d - d0 / 2.0, p, r12, sfi12);
    for n in n0..n0 + 6 {
        let hop = d / f64::from(n);
        let mut md = Mode {
            layer: 'F',
            hops: n,
            hop_km: hop,
            ..Mode::default()
        };
        if d <= dmax {
            md.basic_muf_mhz = f2_muf(&m.c, hop, true);
            md.mirror_km = f2_mirror_km(&m.c, r12, f, hop);
        } else {
            let (mut best, mut hr) = (1e9f64, 0.0);
            for c in [&ta, &ra] {
                let base = f2_muf(&c.c, dmax_km(&c.c, true), true);
                let ratio = f2_muf(&c.c, hop, false) / f2_muf(&c.c, d0, false).max(0.1);
                best = best.min(base * if n == n0 { 1.0 } else { ratio });
                hr += f2_mirror_km(&c.c, r12, f, hop) / 2.0;
            }
            md.basic_muf_mhz = best;
            md.mirror_km = (hr * 2.0 + f2_mirror_km(&m.c, r12, f, hop)) / 3.0;
        }
        md.elev_deg = elevation_deg(hop, md.mirror_km);
        if n == n0 {
            bmuf_f = md.basic_muf_mhz;
        }
        if md.elev_deg < 0.0 {
            continue;
        }
        if d <= 4000.0 {
            md.screened = 1.05 * fo_e_scr * incidence_sec(md.elev_deg, 110.0) >= f;
        }
        add_mode(md, o);
    }
    o.basic_muf_mhz = bmuf_e.max(bmuf_f);
    let chi_m = solar_zenith_deg(m.lat, m.lon, p.month, p.utc_hour);
    let season = season_of(p.month, m.lat);
    let hi_power = p.tx_power_dbw + p.tx_gain_dbi > 30.0;
    let rop = match (season, chi_m < 90.0) {
        (2, true) => 1.10,
        (2, false) => 1.20,
        (1, true) => 1.15,
        (1, false) => 1.25,
        (_, true) => 1.20,
        (_, false) => 1.30,
    } + if hi_power { 0.05 } else { 0.0 };
    let op_f = bmuf_f * rop;
    let lt = (p.utc_hour + m.lon / 15.0 + 48.0).rem_euclid(24.0);
    let dl = fo_f2_decile_factor(false, p.month, m.lat, lt, r12);
    let du = fo_f2_decile_factor(true, p.month, m.lat, lt, r12);
    if op_f >= bmuf_e {
        o.op_muf_mhz = op_f;
        o.owf_mhz = op_f * dl;
        o.hpf_mhz = op_f * du;
    } else {
        o.op_muf_mhz = bmuf_e;
        o.owf_mhz = bmuf_e * 0.95;
        o.hpf_mhz = bmuf_e * 1.05;
    }
    o.best_mode = o
        .modes
        .iter()
        .enumerate()
        .filter(|(_, md)| !md.screened)
        .max_by(|a, b| a.1.field_dbuv.total_cmp(&b.1.field_dbuv))
        .map(|(i, _)| i);
    if sum_e > 0.0 {
        10.0 * sum_e.log10()
    } else {
        -999.0
    }
}

// section 5.3: the composite long-path method
pub(super) fn long_path_field(p: &Path, g: &Gc, r12: f64, o: &mut Prediction) -> f64 {
    let (d, f) = (g.d, p.f_mhz);
    let mut nm = (d / 4000.0).ceil() as u32;
    while elevation_deg(d / f64::from(nm), 300.0) < 3.0 && nm < 20 {
        nm += 1;
    }
    let dm = d / f64::from(nm);
    const C: [f64; 7] = [
        29.1996868566837e-6,
        87.4376851991085e-9,
        22.0776941764705e-12,
        102.342990689362e-15,
        -92.4986988833091e-18,
        25.8520201885984e-21,
        -2.40074637494790e-24,
    ];
    let mut fd = C[6];
    for c in C[..6].iter().rev() {
        fd = fd * dm + c;
    }
    fd *= dm;
    let (mla, mlo) = g.at(d / 2.0);
    let (la2, lo2) = g.at((d / 2.0 + 100.0).min(d));
    let az = (bearing_deg(mla, mlo, la2, lo2) + 360.0) % 180.0;
    let from_ns = az.min(180.0 - az) / 90.0;
    let w = 0.2 + (0.1 - 0.2) * from_ns;
    let x = 0.2 + (1.2 - 0.2) * from_ns;
    let y = 0.4 + (0.6 - 0.4) * from_ns;
    let (mut f_m, mut fbm_path, mut fh_sum) = (1e9f64, 1e9f64, 0.0);
    let h_now = (p.utc_hour.floor() as i64).rem_euclid(24) as usize;
    for xx in [dm / 2.0, d - dm / 2.0] {
        let (la, lo) = g.at(xx);
        let (fo, mm) = fo_f2_day(p.month, la, lo, r12);
        let fh = gyro_mhz(la, lo, 300.0);
        fh_sum += fh;
        let mut fbm = [0.0; 24];
        let mut fmin = 1e9f64;
        for h in 0..24 {
            let f4 = 1.1 * fo[h] * mm[h].clamp(2.0, 4.5);
            let fz = fo[h] + fh / 2.0;
            fbm[h] = fz + (f4 - fz) * fd;
            fmin = fmin.min(fbm[h]);
        }
        let h_noon = ((12.0 - lo / 15.0).round() as i64).rem_euclid(24) as usize;
        let (fb, fnn) = (fbm[h_now], fbm[h_noon]);
        let k = 1.2 + w * fb / fnn + x * ((fnn / fb).cbrt() - 1.0) + y * (fmin / fnn).powi(2);
        f_m = f_m.min(k * fb);
        fbm_path = fbm_path.min(fb);
    }
    let fh = fh_sum / 2.0;
    let nl = (d / 3000.0).ceil().max(1.0) as u32;
    let dl = d / f64::from(nl);
    let el = elevation_deg(dl, 300.0).max(0.1);
    let gx = ground_to_height_km(el, 90.0);
    let cos_i90 = 1.0 / incidence_sec(el, 90.0);
    let pl = slant_km(nl, dl, el);
    let alat = mla.abs();
    const AW_N: [f64; 12] = [
        0.30, 0.15, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01, 0.03, 0.15, 0.30,
    ];
    const AW_S: [f64; 12] = [
        0.0, 0.0, 0.0, 0.03, 0.15, 0.30, 0.30, 0.15, 0.03, 0.0, 0.0, 0.0,
    ];
    let aw60 = if mla >= 0.0 { AW_N } else { AW_S }[month_index(p.month)];
    let aw = if alat <= 30.0 {
        0.0
    } else if alat <= 60.0 {
        aw60 * (alat - 30.0) / 30.0
    } else {
        aw60 * (90.0 - alat) / 30.0
    };
    let mut fl = [0.0; 24];
    let fln = (d / 3000.0).sqrt();
    for (h, flh) in fl.iter_mut().enumerate() {
        let mut s = 0.0;
        for k in 0..nl {
            let kf = f64::from(k);
            for xx in [kf * dl + gx, (kf + 1.0) * dl - gx] {
                let (la, lo) = g.at(xx);
                let chi = solar_zenith_deg(la, lo, p.month, h as f64 + 0.5);
                if chi < 90.0 {
                    s += (chi * DEG).cos().sqrt();
                }
            }
        }
        let v = (5.3 * ((1.0 + 0.009 * r12) * s / (cos_i90 * (9.5e6 / pl).ln())).sqrt() - fh)
            * (aw + 1.0);
        *flh = v.max(fln);
    }
    let e23 = (-0.23f64).exp();
    for h in 0..24 {
        let hp = (h + 23) % 24;
        if fl[h] < 2.0 * fln && fl[hp] > 2.0 * fln {
            let dt = (2.0 * fln - fl[h]) / (fl[hp] - fl[h]);
            let mut v = e23 * fl[hp] * (dt * (1.0 - e23) + e23);
            fl[h] = fl[h].max(v);
            for k in 1..=3 {
                v *= e23;
                let hk = (h + k) % 24;
                fl[hk] = fl[hk].max(v);
            }
        }
    }
    let f_l = fl[h_now];
    o.luf_long_mhz = f_l;
    let em = elevation_deg(dm, 300.0);
    let pp = slant_km(nm, dm, em.max(0.1));
    let e0 = 139.6 - 20.0 * pp.log10();
    let mut gap = 10.0 * (d / (R0 * (d / R0).sin().abs())).log10();
    if gap.is_nan() || gap >= 15.0 {
        gap = 15.0;
    }
    let a = (f_m + fh).powi(2);
    let b = (f_l + fh).powi(2);
    let c = (f + fh).powi(2);
    let brk = 1.0 - a / (a + b) * (b / c + c / a);
    if o.basic_muf_mhz <= 0.0 {
        o.basic_muf_mhz = fbm_path;
        o.op_muf_mhz = f_m;
        o.owf_mhz = f_m * 0.85;
        o.hpf_mhz = f_m * 1.15;
    }
    e0 * brk - 30.0 + (p.tx_power_dbw - 30.0) + p.tx_gain_dbi + gap - LY
}

/// The geomagnetic field of the epoch-1960 model to degree 6: dip angle
/// (degrees) and total intensity (gauss) at a height.
pub fn mag_field(lat: f64, lon: f64, h_km: f64) -> (f64, f64) {
    const N: usize = 6;
    let a = 6371.2;
    let r = a + h_km;
    let th = (90.0 - lat.clamp(-89.999, 89.999)) * DEG;
    let ph = lon * DEG;
    let (ct, st) = (th.cos(), th.sin());
    let mut p = [[0.0f64; N + 1]; N + 1];
    let mut dp = [[0.0f64; N + 1]; N + 1];
    p[0][0] = 1.0;
    for n in 1..=N {
        for m in 0..=n {
            if n == m {
                let k = if n > 1 {
                    (1.0 - 1.0 / (2.0 * n as f64)).sqrt()
                } else {
                    1.0
                };
                p[n][n] = k * st * p[n - 1][n - 1];
                dp[n][n] = k * (st * dp[n - 1][n - 1] + ct * p[n - 1][n - 1]);
            } else {
                let (nf, mf) = (n as f64, m as f64);
                let k1 = (2.0 * nf - 1.0) / (nf * nf - mf * mf).sqrt();
                let k2 = if n > 1 {
                    (((nf - 1.0).powi(2) - mf * mf) / (nf * nf - mf * mf)).sqrt()
                } else {
                    0.0
                };
                let (pm2, dpm2) = if n >= 2 {
                    (p[n - 2][m], dp[n - 2][m])
                } else {
                    (0.0, 0.0)
                };
                p[n][m] = k1 * ct * p[n - 1][m] - k2 * pm2;
                dp[n][m] = k1 * (ct * dp[n - 1][m] - st * p[n - 1][m]) - k2 * dpm2;
            }
        }
    }
    let mut g = [[0.0f64; N + 1]; N + 1];
    let mut hh = [[0.0f64; N + 1]; N + 1];
    for &(gh, n, m, v) in &DGRF1960 {
        if gh == b'g' {
            g[n][m] = v;
        } else {
            hh[n][m] = v;
        }
    }
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    for n in 1..=N {
        let fr = (a / r).powi(n as i32 + 2);
        for m in 0..=n {
            let (cm, sm) = ((m as f64 * ph).cos(), (m as f64 * ph).sin());
            x += fr * (g[n][m] * cm + hh[n][m] * sm) * dp[n][m];
            y += fr * m as f64 * (g[n][m] * sm - hh[n][m] * cm) * p[n][m] / st;
            z -= fr * (n as f64 + 1.0) * (g[n][m] * cm + hh[n][m] * sm) * p[n][m];
        }
    }
    (
        z.atan2(x.hypot(y)) / DEG,
        (x * x + y * y + z * z).sqrt() * 1e-5,
    )
}
