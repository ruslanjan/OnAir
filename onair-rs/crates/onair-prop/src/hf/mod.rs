// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HF sky-wave prediction after ITU-R P.533-14 (08/2019), written from the
//! recommendation text. Port of `core/src/prop/hf_p533.cpp`.
//!
//! * Ionosphere: ITU-R P.1239-4: the CCIR (Oslo 1966) numerical maps of
//!   foF2 and M(3000)F2 at R12 = 0 and 100, evaluated with the modified dip
//!   of an epoch-1960 sixth-order field model at 300 km (DGRF 1960); foE of
//!   section 4; the decile factors of foF2 (Tables 2 and 3).
//! * Basic MUF of E and F2 modes (P.533 section 3, P.1240-2 eqs. (3)-(6)),
//!   operational MUF (P.1240-2 Table 1), E-layer screening (section 4).
//! * Mirror heights and elevation angles (5.1), up to 3 E and 6 F2 modes up
//!   to 9000 km (5.2) with the ray-path loss; the composite long-path method
//!   beyond 7000 km (5.3) and the 7000-9000 km interpolation (5.4).
//! * Available power and SNR (sections 6, 7), noise after ITU-R P.372-18,
//!   decile deviations, and the basic circuit reliability (10.1).
//!
//! Deviation from the text, on purpose (as in the C++): the absorption uses
//! the closed-form CCIR Report 252 expression at the two 90 km penetration
//! points of every hop. The CCIR coefficients come from the ccirNN.asc
//! files of the IRI distribution.

use crate::basics::{atmospheric_fa, bearing_deg, destination, great_circle_km};
use crate::tables::{CCIR, DGRF1960, FOF2_DECILE};
use std::f64::consts::PI;

const DEG: f64 = PI / 180.0;
const R0: f64 = 6371.0;
const LZ: f64 = 8.72;
const LY: f64 = -0.14;

fn month_index(month: u32) -> usize {
    ((i64::from(month) - 1).rem_euclid(12)) as usize
}

// a great-circle path
struct Gc {
    la1: f64,
    lo1: f64,
    d: f64,
    brg: f64,
}

impl Gc {
    fn new(a: f64, b: f64, c: f64, d: f64) -> Gc {
        Gc {
            la1: a,
            lo1: b,
            d: great_circle_km(a, b, c, d),
            brg: bearing_deg(a, b, c, d),
        }
    }
    fn at(&self, x: f64) -> (f64, f64) {
        destination(self.la1, self.lo1, self.brg, x.clamp(0.0, self.d))
    }
}

const QF: [usize; 9] = [12, 12, 9, 5, 2, 1, 1, 1, 1];
const QM: [usize; 7] = [7, 8, 6, 3, 2, 1, 1];

fn geo_functions(lat: f64, lon: f64, modip: f64, q: &[usize], g: &mut [f64; 76]) {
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

fn map_coefs(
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

fn time_series(a: &[f64], ns: usize, utc: f64) -> f64 {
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

fn ccir(fo: bool, month: u32, lat: f64, lon: f64, utc: f64, r12: f64) -> f64 {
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
fn season_of(month: u32, lat: f64) -> usize {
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
fn elevation_deg(d: f64, hr: f64) -> f64 {
    let t = d / (2.0 * R0);
    ((t.cos() - R0 / (R0 + hr)) / t.sin()).atan() / DEG
}

// eq. (19): virtual slant range of n hops
fn slant_km(n: u32, d: f64, elev: f64) -> f64 {
    let t = d / (2.0 * R0);
    2.0 * R0 * f64::from(n) * t.sin() / (elev * DEG + t).cos()
}

fn incidence_sec(elev: f64, h: f64) -> f64 {
    let s = R0 * (elev * DEG).cos() / (R0 + h);
    1.0 / (1.0 - s * s).max(1e-6).sqrt()
}

fn ground_to_height_km(elev: f64, h: f64) -> f64 {
    let e = elev * DEG;
    R0 * (PI / 2.0 - e - (R0 * e.cos() / (R0 + h)).clamp(-1.0, 1.0).asin())
}

#[derive(Clone, Copy)]
struct F2Cp {
    fo_f2: f64,
    m3000: f64,
    fo_e: f64,
    f_h: f64,
}

fn b_factor(c: &F2Cp) -> f64 {
    let x = (c.fo_f2 / c.fo_e.max(0.1)).max(2.0);
    c.m3000 - 0.124 + (c.m3000 * c.m3000 - 4.0) * (0.0215 + 0.005 * (7.854 / x - 1.9635).sin())
}

fn dmax_km(c: &F2Cp, limit: bool) -> f64 {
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

fn f2_muf(c: &F2Cp, d: f64, limit: bool) -> f64 {
    let dm = dmax_km(c, limit);
    let dd = d.min(dm);
    let b = b_factor(c);
    (1.0 + cd_of(dd, dm) / cd_of(3000.0, dm) * (b - 1.0)) * c.fo_f2 + c.f_h / 2.0 * (1.0 - dd / dm)
}

fn f2_mirror_km(c: &F2Cp, r12: f64, f: f64, d: f64) -> f64 {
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

// P.533 Table 2: auroral and other losses Lh
// [range <= 2500 km, > 2500][season][geomagnetic latitude band 77.5, 72.5 .. 42.5][time block]
#[rustfmt::skip]
const LH: [[[[f32; 8]; 8]; 3]; 2] = [
 [[[2.0,6.6,6.2,1.5,0.5,1.4,1.5,1.0],[3.4,8.3,8.6,0.9,0.5,2.5,3.0,3.0],[6.2,15.6,12.8,2.3,1.5,4.6,7.0,5.0],[7.0,16.0,14.0,3.6,2.0,6.8,9.8,6.6],
   [2.0,4.5,6.6,1.4,0.8,2.7,3.0,2.0],[1.3,1.0,3.2,0.3,0.4,1.8,2.3,0.9],[0.9,0.6,2.2,0.2,0.2,1.2,1.5,0.6],[0.4,0.3,1.1,0.1,0.1,0.6,0.7,0.3]],
  [[1.4,2.5,7.4,3.8,1.0,2.4,2.4,3.3],[3.3,11.0,11.6,5.1,2.6,4.0,6.0,7.0],[6.5,12.0,21.4,8.5,4.8,6.0,10.0,13.7],[6.7,11.2,17.0,9.0,7.2,9.0,10.9,15.0],
   [2.4,4.4,7.5,5.0,2.6,4.8,5.5,6.1],[1.7,2.0,5.0,3.0,2.2,4.0,3.0,4.0],[1.1,1.3,3.3,2.0,1.4,2.6,2.0,2.6],[0.5,0.6,1.6,1.0,0.7,1.3,1.0,1.3]],
  [[2.2,2.7,1.2,2.3,2.2,3.8,4.2,3.8],[2.4,3.0,2.8,3.0,2.7,4.2,4.8,4.5],[4.9,4.2,6.2,4.5,3.8,5.4,7.7,7.2],[6.5,4.8,9.0,6.0,4.8,9.1,9.5,8.9],
   [3.2,2.7,4.0,3.0,3.0,6.5,6.7,5.0],[2.5,1.8,2.4,2.3,2.6,5.0,4.6,4.0],[1.6,1.2,1.6,1.5,1.7,3.3,3.1,2.6],[0.8,0.6,0.8,0.7,0.8,1.6,1.5,1.3]]],
 [[[1.5,2.7,2.5,0.8,0.0,0.9,0.8,1.6],[2.5,4.5,4.3,0.8,0.3,1.6,2.0,4.8],[5.5,5.0,7.0,1.9,0.5,3.0,4.5,9.6],[5.3,7.0,5.9,2.0,0.7,4.0,4.5,10.0],
   [1.6,2.4,2.7,0.6,0.4,1.7,1.8,3.5],[0.9,1.0,1.3,0.1,0.1,1.0,1.5,1.4],[0.6,0.6,0.8,0.1,0.1,0.6,1.0,0.5],[0.3,0.3,0.4,0.0,0.0,0.3,0.5,0.4]],
  [[1.0,1.2,2.7,3.0,0.6,2.0,2.3,1.6],[1.8,2.9,4.1,5.7,1.5,3.2,5.6,3.6],[3.7,5.6,7.7,8.1,3.5,5.0,9.5,7.3],[3.9,5.2,7.6,9.0,5.0,7.5,10.0,7.9],
   [1.4,2.0,3.2,3.8,1.8,4.0,5.4,3.4],[0.9,0.9,1.8,2.0,1.3,3.1,2.7,2.0],[0.6,0.6,1.2,1.3,0.8,2.0,1.8,1.3],[0.3,0.3,0.6,0.6,0.4,1.0,0.9,0.6]],
  [[1.9,3.8,2.2,1.1,2.1,1.2,2.3,2.4],[1.9,4.6,2.9,1.3,2.2,1.3,2.8,2.7],[4.4,6.3,5.9,1.9,3.3,1.7,4.4,4.5],[5.5,8.5,7.6,2.6,4.2,3.2,5.5,5.7],
   [2.8,3.8,3.7,1.4,2.7,1.6,4.5,3.2],[2.2,2.4,2.2,1.0,2.2,1.2,4.4,2.5],[1.4,1.6,1.4,0.6,1.4,0.8,2.9,1.6],[0.7,0.8,0.7,0.3,0.7,0.4,1.4,0.8]]]];

fn lh_at(lat: f64, lon: f64, month: u32, utc: f64, long_range: bool) -> f64 {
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
fn signal_deciles(ratio: f64, high_lat: bool) -> (f64, f64) {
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
fn absorption_hop_db(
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

#[derive(Clone, Copy)]
struct Cp {
    lat: f64,
    lon: f64,
    c: F2Cp,
}

fn cp_at(g: &Gc, x: f64, p: &Path, r12: f64, sfi12: f64) -> Cp {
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

/// One propagation mode.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Mode {
    /// 'E' or 'F'.
    pub layer: char,
    pub hops: u32,
    pub hop_km: f64,
    pub elev_deg: f64,
    pub mirror_km: f64,
    pub basic_muf_mhz: f64,
    pub absorption_db: f64,
    pub above_muf_db: f64,
    pub ground_db: f64,
    pub auroral_db: f64,
    pub loss_db: f64,
    pub field_dbuv: f64,
    pub delay_ms: f64,
    /// An F2 mode screened by the E layer (not counted).
    pub screened: bool,
}

/// A circuit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Path {
    pub tx_lat: f64,
    pub tx_lon: f64,
    pub rx_lat: f64,
    pub rx_lon: f64,
    pub year: i32,
    pub month: u32,
    pub day: u32,
    pub utc_hour: f64,
    /// 12-month smoothed sunspot number.
    pub r12: f64,
    /// 12-month smoothed 10.7 cm flux; None: from R12.
    pub sfi12: Option<f64>,
    pub f_mhz: f64,
    /// Into the antenna.
    pub tx_power_dbw: f64,
    pub tx_gain_dbi: f64,
    pub rx_gain_dbi: f64,
    pub bandwidth_hz: f64,
    pub required_snr_db: f64,
    /// 0 quiet rural .. 3 city.
    pub noise_env: usize,
    pub atmospheric_noise: bool,
    /// Receiver noise above the external noise, added as power (dB above kTB; None: none).
    pub extra_noise_db: Option<f64>,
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

/// External noise and its decile deviations (dB).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Noise {
    pub fa_db: f64,
    pub man_db: f64,
    pub gal_db: f64,
    pub atm_db: f64,
    pub du: f64,
    pub dl: f64,
}

/// The prediction of a circuit.
#[derive(Debug, Clone, PartialEq)]
pub struct Prediction {
    pub valid: bool,
    pub dist_km: f64,
    /// 0 ray paths (< 7000 km), 1 composite long path (> 9000 km), 2 interpolated.
    pub method: u8,
    pub basic_muf_mhz: f64,
    pub op_muf_mhz: f64,
    /// MUF exceeded 90 % / 10 % of the days.
    pub owf_mhz: f64,
    pub hpf_mhz: f64,
    /// Probability that the ionosphere supports the frequency.
    pub muf_prob: f64,
    pub field_dbuv: f64,
    pub pr_dbw: f64,
    pub noise: Noise,
    pub snr_db: f64,
    pub snr_lower_db: f64,
    pub snr_upper_db: f64,
    /// Basic circuit reliability 0..1.
    pub reliability: f64,
    pub luf_long_mhz: f64,
    pub fo_f2_mid: f64,
    pub fo_e_mid: f64,
    pub m3000_mid: f64,
    pub modes: Vec<Mode>,
    pub best_mode: Option<usize>,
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

// section 5.2: ray-path modes and the root-sum-square field
fn short_path_field(p: &Path, g: &Gc, r12: f64, sfi12: f64, o: &mut Prediction) -> f64 {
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
fn long_path_field(p: &Path, g: &Gc, r12: f64, o: &mut Prediction) -> f64 {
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

/// P.1239 eq. (4): the modified dip X = atan(I / sqrt(cos lat)), I at 300 km.
pub fn modip_deg(lat: f64, lon: f64) -> f64 {
    let (i, _) = mag_field(lat, lon, 300.0);
    (i * DEG / (lat * DEG).cos().max(1e-6).sqrt()).atan() / DEG
}

/// The gyrofrequency fH = 2.8 F (gauss), MHz.
pub fn gyro_mhz(lat: f64, lon: f64, h_km: f64) -> f64 {
    2.8 * mag_field(lat, lon, h_km).1
}

/// Monthly median foF2, MHz (R12 limited to 160).
pub fn fo_f2(month: u32, lat: f64, lon: f64, utc: f64, r12: f64) -> f64 {
    ccir(true, month, lat, lon, utc, r12)
}

/// Monthly median M(3000)F2.
pub fn m3000_f2(month: u32, lat: f64, lon: f64, utc: f64, r12: f64) -> f64 {
    ccir(false, month, lat, lon, utc, r12)
}

/// foF2 and M(3000)F2 for the 24 whole UTC hours.
pub fn fo_f2_day(month: u32, lat: f64, lon: f64, r12: f64) -> ([f64; 24], [f64; 24]) {
    let m = month_index(month);
    let x = modip_deg(lat, lon);
    let r = r12.clamp(0.0, 160.0) / 100.0;
    let mut g = [0.0; 76];
    let (mut a0, mut a1, mut b0, mut b1) = ([0.0; 13], [0.0; 13], [0.0; 13], [0.0; 13]);
    geo_functions(lat, lon, x, &QF, &mut g);
    map_coefs(&CCIR[m][..], 13, 76, &g, &mut a0, &mut a1);
    geo_functions(lat, lon, x, &QM, &mut g);
    map_coefs(&CCIR[m][1976..], 9, 49, &g, &mut b0, &mut b1);
    let (mut fo, mut mm) = ([0.0; 24], [0.0; 24]);
    for h in 0..24 {
        let hf = h as f64;
        let (f0, f1) = (time_series(&a0, 13, hf), time_series(&a1, 13, hf));
        let (m0, m1) = (time_series(&b0, 9, hf), time_series(&b1, 9, hf));
        fo[h] = (f0 + (f1 - f0) * r).max(0.5);
        mm[h] = m0 + (m1 - m0) * r;
    }
    (fo, mm)
}

/// P.533 Table 4: latitude of the sub-solar point in the month, degrees.
pub fn subsolar_lat_deg(month: u32) -> f64 {
    const SX: [f64; 12] = [
        -21.2, -12.7, -2.2, 9.7, 18.8, 23.3, 21.6, 14.1, 3.1, -8.4, -18.4, -23.3,
    ];
    SX[month_index(month)]
}

/// P.533 eqs. (34), (35): the solar zenith angle, degrees.
pub fn solar_zenith_deg(lat: f64, lon: f64, month: u32, utc: f64) -> f64 {
    let dl = subsolar_lat_deg(month) * DEG;
    let ph = lat * DEG;
    let eta = (utc / 12.0 - 1.0) * PI + lon * DEG;
    let c = ph.sin() * dl.sin() + ph.cos() * dl.cos() * eta.cos();
    c.clamp(-1.0, 1.0).acos() / DEG
}

/// P.1239-4 section 4: foE, MHz (`phi`: the 12-month smoothed 10.7 cm flux).
pub fn fo_e(month: u32, lat: f64, lon: f64, utc: f64, phi: f64) -> f64 {
    let a = 1.0 + 0.0094 * (phi - 66.0);
    let alat = lat.abs();
    let cl = (lat * DEG).cos();
    let n = (lat - subsolar_lat_deg(month)).abs().min(80.0);
    let mexp = if alat <= 32.0 {
        -1.93 + 1.92 * cl
    } else {
        0.11 - 0.49 * cl
    };
    let b = (n * DEG).cos().powf(mexp);
    let cc = if alat <= 32.0 {
        23.0 + 116.0 * cl
    } else {
        92.0 + 35.0 * cl
    };
    let pexp = if alat <= 12.0 { 1.31 } else { 1.20 };
    let chi = solar_zenith_deg(lat, lon, month, utc);
    let d = if chi <= 73.0 {
        (chi * DEG).cos().powf(pexp)
    } else if chi < 90.0 {
        let dc = 6.27e-13 * (chi - 50.0).powi(8);
        ((chi - dc) * DEG).cos().powf(pexp)
    } else {
        let mut hs = -1.0;
        let mut t = 0.25;
        while t <= 24.0 {
            if solar_zenith_deg(lat, lon, month, (utc - t + 48.0).rem_euclid(24.0)) < 90.0 {
                hs = t;
                break;
            }
            t += 0.25;
        }
        let d2 = 0.072f64.powf(pexp) * (25.2 - 0.28 * chi).exp();
        if hs < 0.0 {
            d2
        } else {
            (0.072f64.powf(pexp) * (-1.4 * hs).exp()).max(d2)
        }
    };
    let f4 = (a * b * cc * d).max(0.004 * (1.0 + 0.021 * phi).powi(2));
    f4.powf(0.25)
}

/// P.1239 Tables 2 and 3: the lower or upper decile factor of foF2.
pub fn fo_f2_decile_factor(upper: bool, month: u32, lat: f64, local_hour: f64, r12: f64) -> f64 {
    let s = season_of(month, lat);
    let ri = if r12 < 50.0 {
        0
    } else if r12 <= 100.0 {
        1
    } else {
        2
    };
    let a = lat.abs().clamp(0.0, 90.0);
    let i0 = (((90.0 - a) / 5.0) as usize).min(18);
    let i1 = (i0 + 1).min(18);
    let t = ((90.0 - a) / 5.0 - i0 as f64).clamp(0.0, 1.0);
    let h = (local_hour.round() as i64).rem_euclid(24) as usize;
    let tb = &FOF2_DECILE[usize::from(upper)][s][ri];
    f64::from(tb[i0][h]) + t * (f64::from(tb[i1][h]) - f64::from(tb[i0][h]))
}

/// Geomagnetic latitude (dipole pole 78.5 N, 68.2 W), degrees.
pub fn geomagnetic_lat_deg(lat: f64, lon: f64) -> f64 {
    let (g0, l0) = (78.5 * DEG, -68.2 * DEG);
    (g0.sin() * (lat * DEG).sin() + g0.cos() * (lat * DEG).cos() * (lon * DEG - l0).cos())
        .clamp(-1.0, 1.0)
        .asin()
        / DEG
}

/// The inverse of P.371: R12 from the 10.7 cm flux.
pub fn r12_from_sfi(sfi: f64) -> f64 {
    let (a, b, c) = (0.00089, 0.728, 63.7 - sfi);
    ((-b + (b * b - 4.0 * a * c).max(0.0).sqrt()) / (2.0 * a)).max(0.0)
}

/// P.371: SFI = 63.7 + 0.728 R + 0.00089 R^2.
pub fn sfi_from_r12(r: f64) -> f64 {
    63.7 + 0.728 * r + 0.00089 * r * r
}

/// P.372-18 noise: man-made by environment, galactic above foF2,
/// atmospheric; with the decile deviations.
#[allow(clippy::too_many_arguments)]
pub fn noise(
    f: f64,
    env: usize,
    lat: f64,
    lon: f64,
    year: i32,
    month: u32,
    day: u32,
    utc: f64,
    fo_f2_rx: f64,
    atmo: bool,
) -> Noise {
    const C: [f64; 4] = [53.6, 67.2, 72.5, 76.8];
    const DD: [f64; 4] = [28.6, 27.7, 27.7, 27.7];
    const DU: [f64; 4] = [9.2, 9.2, 10.6, 11.0];
    const DL: [f64; 4] = [4.6, 4.6, 5.3, 6.7];
    let e = env.min(3);
    let lf = f.max(0.01).log10();
    let man = C[e] - DD[e] * lf;
    let pm = 10f64.powf(man / 10.0);
    let (mut gal, mut pg) = (-99.0, 0.0);
    if f > fo_f2_rx {
        gal = 52.0 - 23.0 * lf;
        pg = 10f64.powf(gal / 10.0);
    }
    let (mut atm, mut pa) = (-99.0, 0.0);
    if atmo {
        atm = atmospheric_fa(f, lat, lon, year, month, day, utc);
        pa = 10f64.powf(atm / 10.0);
    }
    let tot = pm + pg + pa;
    Noise {
        fa_db: 10.0 * tot.log10(),
        man_db: man,
        gal_db: gal,
        atm_db: atm,
        du: (pm * DU[e] + pg * 2.0 + pa * 9.0) / tot,
        dl: (pm * DL[e] + pg * 2.0 + pa * 7.0) / tot,
    }
}

/// Predict a circuit.
pub fn predict(p: &Path) -> Prediction {
    let mut o = Prediction::default();
    let ok = [
        p.tx_lat,
        p.tx_lon,
        p.rx_lat,
        p.rx_lon,
        p.utc_hour,
        p.r12,
        p.f_mhz,
        p.tx_power_dbw,
    ]
    .iter()
    .all(|v| v.is_finite());
    if !ok {
        return o;
    }
    let g = Gc::new(p.tx_lat, p.tx_lon, p.rx_lat, p.rx_lon);
    o.dist_km = g.d;
    if g.d.is_nan() || g.d <= 1.0 || p.f_mhz <= 0.0 {
        return o;
    }
    let r12 = p.r12.max(0.0);
    let sfi12 = p
        .sfi12
        .filter(|s| *s > 0.0)
        .unwrap_or_else(|| sfi_from_r12(r12));
    let es = if g.d < 9000.0 {
        short_path_field(p, &g, r12, sfi12, &mut o)
    } else {
        -999.0
    };
    let el = if g.d > 7000.0 {
        long_path_field(p, &g, r12, &mut o)
    } else {
        -999.0
    };
    let e = if g.d <= 7000.0 {
        o.method = 0;
        es
    } else if g.d >= 9000.0 {
        o.method = 1;
        el
    } else {
        o.method = 2;
        let (xs, xl) = (10f64.powf(0.01 * es), 10f64.powf(0.01 * el));
        100.0
            * (xs + (g.d - 7000.0) / 2000.0 * (xl - xs))
                .max(1e-30)
                .log10()
    };
    o.field_dbuv = e;
    o.pr_dbw = e + p.rx_gain_dbi - 20.0 * p.f_mhz.log10() - 107.2;
    o.noise = noise(
        p.f_mhz,
        p.noise_env,
        p.rx_lat,
        p.rx_lon,
        p.year,
        p.month,
        p.day,
        p.utc_hour,
        fo_f2(p.month, p.rx_lat, p.rx_lon, p.utc_hour, r12),
        p.atmospheric_noise,
    );
    let mut fa = o.noise.fa_db;
    if let Some(x) = p.extra_noise_db.filter(|x| *x > -90.0) {
        fa = 10.0 * (10f64.powf(fa / 10.0) + 10f64.powf(x / 10.0)).log10();
    }
    o.snr_db = o.pr_dbw - fa - 10.0 * p.bandwidth_hz.max(1.0).log10() + 204.0;
    let hi_lat = geomagnetic_lat_deg(p.tx_lat, p.tx_lon).abs() >= 60.0
        || geomagnetic_lat_deg(p.rx_lat, p.rx_lon).abs() >= 60.0;
    let (ld, ud) = signal_deciles(p.f_mhz / o.basic_muf_mhz.max(0.1), hi_lat);
    let dl = (64.0 + ld * ld + o.noise.du * o.noise.du).sqrt();
    let du = (25.0 + ud * ud + o.noise.dl * o.noise.dl).sqrt();
    o.snr_lower_db = o.snr_db - dl;
    o.snr_upper_db = o.snr_db + du;
    let x = o.snr_db - p.required_snr_db;
    o.reliability = if x >= 0.0 {
        ((130.0 - 80.0 / (1.0 + x / dl)) / 100.0).min(1.0)
    } else {
        ((80.0 / (1.0 - x / du) - 30.0) / 100.0).max(0.0)
    };
    let mu = o.op_muf_mhz.max(0.1);
    let r = p.f_mhz / mu;
    let (dlo, dhi) = (o.owf_mhz / mu, o.hpf_mhz / mu);
    o.muf_prob = if r <= 1.0 {
        (1.3 - 0.8 / (1.0 + (1.0 - r) / (1.0 - dlo).max(0.01))).min(1.0)
    } else {
        (0.8 / (1.0 + (r - 1.0) / (dhi - 1.0).max(0.01)) - 0.3).max(0.0)
    };
    o.valid = true;
    o
}

/// An hour x frequency map of reliability and SNR, with the MUF and a
/// median-SNR LUF per hour.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Chart {
    pub freq_mhz: Vec<f64>,
    /// [hour * nf + i]
    pub rel: Vec<f32>,
    pub snr: Vec<f32>,
    pub muf: [f64; 24],
    pub owf: [f64; 24],
    /// 0: none that hour.
    pub luf: [f64; 24],
}

/// Predict every UTC hour for each frequency.
pub fn chart(mut p: Path, freqs: &[f64]) -> Chart {
    let nf = freqs.len();
    let mut c = Chart {
        freq_mhz: freqs.to_vec(),
        rel: vec![0.0; 24 * nf],
        snr: vec![-99.0; 24 * nf],
        ..Chart::default()
    };
    for h in 0..24 {
        p.utc_hour = h as f64;
        let mut luf = 0.0;
        for (i, &f) in freqs.iter().enumerate() {
            p.f_mhz = f;
            let q = predict(&p);
            c.rel[h * nf + i] = q.reliability as f32;
            c.snr[h * nf + i] = q.snr_db as f32;
            if i == 0 {
                c.muf[h] = q.op_muf_mhz;
                c.owf[h] = q.owf_mhz;
            }
            if luf == 0.0 && q.snr_db >= p.required_snr_db && f <= q.op_muf_mhz {
                luf = f;
            }
        }
        c.luf[h] = luf;
    }
    c
}

/// 160 m to 10 m.
pub const HAM_BANDS_MHZ: [f64; 10] = [1.84, 3.6, 5.35, 7.1, 10.12, 14.1, 18.1, 21.1, 24.9, 28.2];

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} vs {b} +- {tol}");
    }

    #[allow(clippy::too_many_arguments)]
    fn path(
        la1: f64,
        lo1: f64,
        la2: f64,
        lo2: f64,
        month: u32,
        utc: f64,
        r12: f64,
        f: f64,
    ) -> Path {
        Path {
            tx_lat: la1,
            tx_lon: lo1,
            rx_lat: la2,
            rx_lon: lo2,
            month,
            utc_hour: utc,
            r12,
            f_mhz: f,
            tx_power_dbw: 20.0,
            tx_gain_dbi: 2.0,
            rx_gain_dbi: 2.0,
            bandwidth_hz: 2500.0,
            required_snr_db: 10.0,
            noise_env: 1,
            ..Path::default()
        }
    }

    #[test]
    fn ccir_maps_against_the_independent_evaluation() {
        // the C++ test values (an independent evaluation of the same coefficients)
        near(fo_f2(1, 40.0, -105.0, 19.0, 100.0), 10.4287, 0.01);
        near(m3000_f2(1, 40.0, -105.0, 19.0, 100.0), 3.1362, 0.005);
        near(fo_f2(6, 40.0, -105.0, 19.0, 100.0), 6.4825, 0.01);
        near(m3000_f2(6, 40.0, -105.0, 19.0, 100.0), 2.6768, 0.005);
        near(fo_f2(1, 51.5, -0.6, 12.0, 10.0), 5.8702, 0.01);
        near(m3000_f2(1, 51.5, -0.6, 12.0, 10.0), 3.6399, 0.005);
        near(fo_f2(6, 54.7, 25.3, 22.0, 100.0), 5.9560, 0.01);
        near(m3000_f2(6, 54.7, 25.3, 22.0, 100.0), 2.8182, 0.005);
        near(fo_f2(3, 25.2, 55.3, 8.0, 150.0), 15.5275, 0.01);
        near(fo_f2(9, -12.0, -75.3, 17.0, 100.0), 10.5368, 0.01);
        let (fo, mm) = fo_f2_day(1, 40.0, -105.0, 100.0);
        near(fo[19], fo_f2(1, 40.0, -105.0, 19.0, 100.0), 1e-6);
        near(mm[19], m3000_f2(1, 40.0, -105.0, 19.0, 100.0), 1e-6);
    }

    #[test]
    fn physics_of_the_maps() {
        assert!(fo_f2(1, 40.0, -105.0, 19.0, 100.0) > fo_f2(1, 40.0, -105.0, 9.0, 100.0) + 4.0);
        assert!(fo_f2(1, 40.0, -105.0, 19.0, 100.0) > fo_f2(6, 40.0, -105.0, 19.0, 100.0) + 2.0);
        assert!(fo_f2(1, 40.0, -105.0, 19.0, 100.0) > fo_f2(1, 40.0, -105.0, 19.0, 10.0) + 3.0);
        assert!(modip_deg(-12.0, -76.0).abs() <= 5.0);
        let (i, f) = mag_field(50.0, 10.0, 300.0);
        assert!((62.0..=69.0).contains(&i) && (1.0..=1.5).contains(&(2.8 * f)));
        assert!((3.3..=4.2).contains(&fo_e(3, 45.0, 0.0, 12.0, 150.0)));
        assert!((0.4..=0.9).contains(&fo_e(3, 45.0, 0.0, 0.0, 150.0)));
        assert!((2.9..=3.7).contains(&fo_e(6, 45.0, 0.0, 12.0, 70.0)));
        near(sfi_from_r12(r12_from_sfi(150.0)), 150.0, 1e-6);
    }

    #[test]
    fn muf_over_3000_km() {
        let q = predict(&path(40.0, -30.0, 40.0, 5.2, 1, 13.0, 100.0, 14.0));
        assert!(q.valid);
        assert!((2900.0..=3100.0).contains(&q.dist_km));
        let r = q.basic_muf_mhz / (q.fo_f2_mid * q.m3000_mid);
        assert!((0.94..=1.06).contains(&r), "{r}");
        assert!(q.op_muf_mhz >= q.basic_muf_mhz);
        assert!(q.owf_mhz < q.op_muf_mhz && q.hpf_mhz > q.op_muf_mhz);
        assert!(!q.modes.is_empty());
    }

    #[test]
    fn textbook_band_behaviour() {
        let p = |m, h, r, f| predict(&path(54.69, 25.28, 51.5, -0.12, m, h, r, f));
        let day20 = p(4, 11.0, 100.0, 14.1);
        assert!(day20.snr_db > 10.0 && day20.reliability > 0.5);
        assert!(p(12, 1.0, 5.0, 28.2).reliability < 0.1);
        let nite80 = p(12, 22.0, 20.0, 3.6);
        assert!(nite80.snr_db > 10.0);
        assert!(p(6, 11.0, 100.0, 3.6).snr_db < nite80.snr_db - 10.0);
        let q7 = predict(&path(50.0, 0.0, 50.0, 14.0, 6, 11.5, 100.0, 7.1));
        assert!(q7.best_mode.is_some());
        let f1 = q7
            .modes
            .iter()
            .find(|m| m.layer == 'F' && m.hops == 1)
            .unwrap()
            .absorption_db;
        let e1 = q7
            .modes
            .iter()
            .find(|m| m.layer == 'E' && m.hops == 1)
            .unwrap()
            .absorption_db;
        assert!((8.0..=35.0).contains(&f1) && e1 > f1);
        // the skip zone
        assert!(predict(&path(50.0, 10.0, 52.7, 10.0, 1, 12.0, 60.0, 14.1)).basic_muf_mhz < 14.1);
        assert!(predict(&path(50.0, 10.0, 50.0, 38.0, 1, 12.0, 60.0, 14.1)).basic_muf_mhz > 14.1);
    }

    #[test]
    fn long_paths() {
        let a = predict(&path(51.5, -0.12, -33.9, 151.2, 11, 8.0, 100.0, 14.1));
        assert!(a.valid && a.method == 1);
        assert!((-40.0..=60.0).contains(&a.field_dbuv));
        assert!(a.luf_long_mhz > 0.0);
        let s = predict(&path(51.5, -0.12, 40.7, -74.0, 1, 15.0, 100.0, 14.1));
        assert!(s.valid && s.method == 0 && (-10.0..=60.0).contains(&s.field_dbuv));
        let i7 = predict(&path(0.0, 0.0, 0.0, 62.9, 3, 12.0, 100.0, 21.1));
        let i8 = predict(&path(0.0, 0.0, 0.0, 63.1, 3, 12.0, 100.0, 21.1));
        assert_eq!(i8.method, 2);
        assert!((i7.field_dbuv - i8.field_dbuv).abs() < 3.0);
    }

    #[test]
    fn the_chart() {
        let c = chart(
            path(54.69, 25.28, 40.7, -74.0, 1, 0.0, 100.0, 14.0),
            &HAM_BANDS_MHZ,
        );
        assert_eq!(c.rel.len(), 240);
        assert!(c.rel.iter().any(|r| *r > 0.5));
        let mx = c.muf.iter().cloned().fold(0.0, f64::max);
        let mn = c.muf.iter().cloned().fold(1e9, f64::min);
        assert!(mn > 1.0 && mx > 1.4 * mn);
    }

    #[test]
    fn bad_input() {
        assert!(!predict(&path(f64::NAN, 0.0, 1.0, 1.0, 1, 12.0, 100.0, 14.0)).valid);
        assert!(!predict(&path(1.0, 1.0, 1.0, 1.0, 1, 12.0, 100.0, 14.0)).valid);
        assert!(!predict(&path(0.0, 0.0, 10.0, 10.0, 1, 12.0, 100.0, -1.0)).valid);
        // odd months and hours wrap; the antipode does not panic
        let q = predict(&path(0.0, 0.0, 0.0, 179.9, 13, 25.0, 300.0, 10.0));
        assert!(q.valid);
        let q = predict(&path(89.9, 0.0, -89.9, 0.0, 0, -3.0, 0.0, 2.0));
        assert!(q.snr_db.is_finite() || !q.valid);
    }
}
