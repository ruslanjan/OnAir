// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn month_index(month: u32) -> usize {
    ((i64::from(month) - 1).rem_euclid(12)) as usize
}

impl Gc {
    pub(super) fn new(a: f64, b: f64, c: f64, d: f64) -> Gc {
        Gc {
            la1: a,
            lo1: b,
            d: great_circle_km(a, b, c, d),
            brg: bearing_deg(a, b, c, d),
        }
    }
    pub(super) fn at(&self, x: f64) -> (f64, f64) {
        destination(self.la1, self.lo1, self.brg, x.clamp(0.0, self.d))
    }
}

pub(super) fn geo_functions(lat: f64, lon: f64, modip: f64, q: &[usize], g: &mut [f64; 76]) {
    let sx = (modip * DEG).sin();
    let cl = (lat * DEG).cos();
    let mut k = 0;
    let mut s = 1.0;
    for _ in 0..q[0] {
        g[k] = s;
        k += 1;
        s *= sx;
    }
    let mut clj = 1.0;
    for (j, &qj) in q.iter().enumerate().skip(1) {
        clj *= cl;
        let jf = j as f64;
        let (cj, sj) = ((jf * lon * DEG).cos(), (jf * lon * DEG).sin());
        s = clj;
        for _ in 0..qj {
            g[k] = s * cj;
            g[k + 1] = s * sj;
            k += 2;
            s *= sx;
        }
    }
}

pub(super) fn map_coefs(
    u: &[f32],
    ns: usize,
    nk: usize,
    g: &[f64; 76],
    a0: &mut [f64; 13],
    a1: &mut [f64; 13],
) {
    for s in 0..ns {
        let (mut x0, mut x1) = (0.0, 0.0);
        for k in 0..nk {
            x0 += f64::from(u[s + ns * k]) * g[k];
            x1 += f64::from(u[s + ns * (k + nk)]) * g[k];
        }
        a0[s] = x0;
        a1[s] = x1;
    }
}

pub(super) fn time_series(a: &[f64], ns: usize, utc: f64) -> f64 {
    let t = (15.0 * utc - 180.0) * DEG;
    let mut v = a[0];
    let mut j = 1;
    while 2 * j < ns {
        let jf = j as f64;
        v += a[2 * j - 1] * (jf * t).sin() + a[2 * j] * (jf * t).cos();
        j += 1;
    }
    v
}

pub(super) fn ccir(fo: bool, month: u32, lat: f64, lon: f64, utc: f64, r12: f64) -> f64 {
    let m = month_index(month);
    let u: &[f32] = if fo { &CCIR[m][..] } else { &CCIR[m][1976..] };
    let (ns, nk) = if fo { (13, 76) } else { (9, 49) };
    let mut g = [0.0; 76];
    let (mut a0, mut a1) = ([0.0; 13], [0.0; 13]);
    geo_functions(
        lat,
        lon,
        modip_deg(lat, lon),
        if fo { &QF } else { &QM },
        &mut g,
    );
    map_coefs(u, ns, nk, &g, &mut a0, &mut a1);
    let (v0, v1) = (time_series(&a0, ns, utc), time_series(&a1, ns, utc));
    v0 + (v1 - v0) * r12.clamp(0.0, 160.0) / 100.0
}

// 0 winter, 1 equinox, 2 summer (Dec-Feb is winter in the north)
pub(super) fn season_of(month: u32, lat: f64) -> usize {
    let mut s = if month == 12 || month <= 2 {
        0
    } else if (6..=8).contains(&month) {
        2
    } else {
        1
    };
    if lat < 0.0 && s != 1 {
        s = 2 - s;
    }
    s
}

// eq. (13): elevation angle of a hop d (km) reflected at hr (km)
pub(super) fn elevation_deg(d: f64, hr: f64) -> f64 {
    let t = d / (2.0 * R0);
    ((t.cos() - R0 / (R0 + hr)) / t.sin()).atan() / DEG
}

// eq. (19): virtual slant range of n hops
pub(super) fn slant_km(n: u32, d: f64, elev: f64) -> f64 {
    let t = d / (2.0 * R0);
    2.0 * R0 * f64::from(n) * t.sin() / (elev * DEG + t).cos()
}

pub(super) fn incidence_sec(elev: f64, h: f64) -> f64 {
    let s = R0 * (elev * DEG).cos() / (R0 + h);
    1.0 / (1.0 - s * s).max(1e-6).sqrt()
}

pub(super) fn ground_to_height_km(elev: f64, h: f64) -> f64 {
    let e = elev * DEG;
    R0 * (PI / 2.0 - e - (R0 * e.cos() / (R0 + h)).clamp(-1.0, 1.0).asin())
}

fn b_factor(c: &F2Cp) -> f64 {
    let x = (c.fo_f2 / c.fo_e.max(0.1)).max(2.0);
    c.m3000 - 0.124 + (c.m3000 * c.m3000 - 4.0) * (0.0215 + 0.005 * (7.854 / x - 1.9635).sin())
}

pub(super) fn dmax_km(c: &F2Cp, limit: bool) -> f64 {
    let x = (c.fo_f2 / c.fo_e.max(0.1)).max(2.0);
    let x2 = x * x;
    let v = 4780.0
        + (12610.0 + 2140.0 / x2 - 49720.0 / (x2 * x2) + 688900.0 / (x2 * x2 * x2))
            * (1.0 / b_factor(c) - 0.303);
    if limit { v.min(4000.0) } else { v }
}

fn cd_of(d: f64, dmax: f64) -> f64 {
    let z = 1.0 - 2.0 * d / dmax;
    0.74 - 0.591 * z - 0.424 * z * z - 0.090 * z.powi(3)
        + 0.088 * z.powi(4)
        + 0.181 * z.powi(5)
        + 0.096 * z.powi(6)
}

pub(super) fn f2_muf(c: &F2Cp, d: f64, limit: bool) -> f64 {
    let dm = dmax_km(c, limit);
    let dd = d.min(dm);
    let b = b_factor(c);
    (1.0 + cd_of(dd, dm) / cd_of(3000.0, dm) * (b - 1.0)) * c.fo_f2 + c.f_h / 2.0 * (1.0 - dd / dm)
}

pub(super) fn f2_mirror_km(c: &F2Cp, r12: f64, f: f64, d: f64) -> f64 {
    let x = c.fo_f2 / c.fo_e.max(0.1);
    let y = x.max(1.8);
    let dm = 0.18 / (y - 1.4) + 0.096 * (r12 - 25.0) / 150.0;
    let hh = 1490.0 / (c.m3000 + dm) - 316.0;
    let xr = f / c.fo_f2;
    let h = if x > 3.33 && xr >= 1.0 {
        let e1 = -0.09707 * xr.powi(3) + 0.6870 * xr * xr - 0.7506 * xr + 0.6;
        let f1 = if xr <= 1.71 {
            -1.862 * xr.powi(4) + 12.95 * xr.powi(3) - 32.03 * xr * xr + 33.50 * xr - 10.91
        } else {
            1.21 + 0.2 * xr
        };
        let g = if xr <= 3.7 {
            -2.102 * xr.powi(4) + 19.50 * xr.powi(3) - 63.15 * xr * xr + 90.47 * xr - 44.73
        } else {
            19.25
        };
        let a1 = 140.0 + (hh - 47.0) * e1;
        let b1 = 150.0 + (hh - 17.0) * f1 - a1;
        let ds = 160.0 + (hh + 43.0) * g;
        let a = (d - ds) / (hh + 140.0);
        if b1 >= 0.0 && a >= 0.0 {
            a1 + b1 * 2.4f64.powf(-a)
        } else {
            a1 + b1
        }
    } else if x > 3.33 {
        let z = xr.max(0.1);
        let e2 = 0.1906 * z * z + 0.00583 * z + 0.1936;
        let f2 = 0.645 * z * z + 0.883 * z + 0.162;
        let a2 = 151.0 + (hh - 47.0) * e2;
        let b2 = 141.0 + (hh - 24.0) * f2 - a2;
        let df = (0.115 * d / (z * (hh + 140.0))).min(0.65);
        let b = -7.535 * df.powi(4) + 15.75 * df.powi(3) - 8.834 * df * df - 0.378 * df + 1.0;
        if b2 >= 0.0 { a2 + b2 * b } else { a2 + b2 }
    } else {
        let j = -0.7126 * y.powi(3) + 5.863 * y * y - 16.13 * y + 16.07;
        let u = 8e-5 * (hh - 80.0) * (1.0 + 11.0 * y.powf(-2.2)) + 1.2e-3 * hh * y.powf(-3.6);
        115.0 + hh * j + u * d
    };
    if h.is_nan() {
        300.0
    } else {
        h.clamp(120.0, 800.0)
    }
}

pub(super) fn lh_at(lat: f64, lon: f64, month: u32, utc: f64, long_range: bool) -> f64 {
    let gn = geomagnetic_lat_deg(lat, lon).abs();
    if gn < 42.5 {
        return 0.0;
    }
    let band = if gn >= 77.5 {
        0
    } else {
        7 - (((gn - 42.5) / 5.0) as usize).min(7)
    };
    let lt = (utc + lon / 15.0 + 48.0).rem_euclid(24.0);
    let blk = (((lt - 1.0 + 24.0).rem_euclid(24.0) / 3.0).floor() as usize) % 8;
    f64::from(LH[usize::from(long_range)][season_of(month, lat)][band][blk])
}

// P.842-5 Table 2: day-to-day decile deviations of the signal against f / basic MUF
pub(super) fn signal_deciles(ratio: f64, high_lat: bool) -> (f64, f64) {
    const R: [f64; 10] = [0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 3.0, 4.0, 5.0];
    const L0: [f64; 10] = [8.0, 12.0, 13.0, 10.0, 8.0, 8.0, 8.0, 7.0, 6.0, 5.0];
    const U0: [f64; 10] = [6.0, 8.0, 12.0, 13.0, 12.0, 9.0, 9.0, 8.0, 7.0, 7.0];
    const L1: [f64; 10] = [11.0, 16.0, 17.0, 13.0, 11.0, 11.0, 11.0, 9.0, 8.0, 7.0];
    const U1: [f64; 10] = [9.0, 11.0, 12.0, 13.0, 12.0, 9.0, 9.0, 8.0, 7.0, 7.0];
    let (l, u) = if high_lat { (&L1, &U1) } else { (&L0, &U0) };
    if ratio.is_nan() || ratio <= R[0] {
        return (l[0], u[0]);
    }
    if ratio >= R[9] {
        return (l[9], u[9]);
    }
    let mut i = 0;
    while ratio > R[i + 1] {
        i += 1;
    }
    let t = (ratio - R[i]) / (R[i + 1] - R[i]);
    (l[i] + t * (l[i + 1] - l[i]), u[i] + t * (u[i + 1] - u[i]))
}

#[allow(clippy::too_many_arguments)]
pub(super) fn absorption_hop_db(
    f: f64,
    elev: f64,
    p1: (f64, f64),
    p2: (f64, f64),
    month: u32,
    utc: f64,
    r12: f64,
) -> f64 {
    let sec = incidence_sec(elev, 100.0);
    let mut sum = 0.0;
    for (la, lo) in [p1, p2] {
        let (dip, ff) = mag_field(la, lo, 100.0);
        let fl = (2.8 * ff * (dip * DEG).sin()).abs();
        let chi = solar_zenith_deg(la, lo, month, utc).min(102.0);
        let fc = (0.881 * chi * DEG).cos().max(0.0).powf(1.3).max(0.02);
        sum += 677.2 * sec * (1.0 + 0.0037 * r12) * fc / ((f + fl).powf(1.98) + 10.2);
    }
    sum / 2.0
}

pub(super) fn cp_at(g: &Gc, x: f64, p: &Path, r12: f64, sfi12: f64) -> Cp {
    let (lat, lon) = g.at(x);
    Cp {
        lat,
        lon,
        c: F2Cp {
            fo_f2: fo_f2(p.month, lat, lon, p.utc_hour, r12).max(0.5),
            m3000: m3000_f2(p.month, lat, lon, p.utc_hour, r12).clamp(2.0, 4.5),
            fo_e: fo_e(p.month, lat, lon, p.utc_hour, sfi12),
            f_h: gyro_mhz(lat, lon, 300.0),
        },
    }
}

impl Default for Path {
    fn default() -> Self {
        Path {
            tx_lat: 0.0,
            tx_lon: 0.0,
            rx_lat: 0.0,
            rx_lon: 0.0,
            year: 2026,
            month: 1,
            day: 15,
            utc_hour: 12.0,
            r12: 80.0,
            sfi12: None,
            f_mhz: 14.1,
            tx_power_dbw: 20.0,
            tx_gain_dbi: 0.0,
            rx_gain_dbi: 0.0,
            bandwidth_hz: 3000.0,
            required_snr_db: 10.0,
            noise_env: 2,
            atmospheric_noise: true,
            extra_noise_db: None,
        }
    }
}

impl Default for Prediction {
    fn default() -> Self {
        Prediction {
            valid: false,
            dist_km: 0.0,
            method: 0,
            basic_muf_mhz: 0.0,
            op_muf_mhz: 0.0,
            owf_mhz: 0.0,
            hpf_mhz: 0.0,
            muf_prob: 0.0,
            field_dbuv: -999.0,
            pr_dbw: -999.0,
            noise: Noise {
                fa_db: 0.0,
                man_db: 0.0,
                gal_db: -99.0,
                atm_db: -99.0,
                du: 0.0,
                dl: 0.0,
            },
            snr_db: -999.0,
            snr_lower_db: -999.0,
            snr_upper_db: -999.0,
            reliability: 0.0,
            luf_long_mhz: 0.0,
            fo_f2_mid: 0.0,
            fo_e_mid: 0.0,
            m3000_mid: 0.0,
            modes: Vec::new(),
            best_mode: None,
        }
    }
}
