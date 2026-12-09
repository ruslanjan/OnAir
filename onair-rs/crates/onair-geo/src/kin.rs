// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The WGS-84 inverse problem (Vincenty) and the kinematics derived from two
//! position fixes: ground speed, track and vertical rate with their errors.
//! Port of `core/include/dect2/geo/kinematics.h`.

use crate::locator::{wrap180, wrap360};
use std::f64::consts::PI;

const DEG: f64 = PI / 180.0;
/// Metres per second in one knot.
pub const KT: f64 = 1852.0 / 3600.0;
/// Metres in one foot.
pub const FT: f64 = 0.3048;

/// The result of the inverse problem.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Geodesic {
    /// Distance, metres.
    pub dist_m: f64,
    /// Azimuth at point 1, degrees 0..360.
    pub az1_deg: f64,
    /// Forward azimuth at point 2, degrees 0..360.
    pub az2_deg: f64,
    /// False when the sphere was used (nearly antipodal points).
    pub ellipsoid: bool,
}

/// Distance and azimuths between two points on the WGS-84 ellipsoid
/// (Vincenty's inverse formula; the sphere where it does not converge).
pub fn geodesic_inverse(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> Geodesic {
    let (a, f) = (6_378_137.0, 1.0 / 298.257_223_563);
    let b = a * (1.0 - f);
    let l = wrap180(lon2 - lon1) * DEG;
    let u1 = ((1.0 - f) * (lat1 * DEG).tan()).atan();
    let u2 = ((1.0 - f) * (lat2 * DEG).tan()).atan();
    let (su1, cu1, su2, cu2) = (u1.sin(), u1.cos(), u2.sin(), u2.cos());
    let mut lam = l;
    let (mut sin_sig, mut cos_sig, mut sig, mut cos2a, mut cos2sm) = (0.0, 1.0, 0.0, 1.0, 0.0);
    let (mut sin_lam, mut cos_lam) = (0.0, 1.0);
    let mut conv = false;
    for _ in 0..100 {
        sin_lam = lam.sin();
        cos_lam = lam.cos();
        sin_sig = (cu2 * sin_lam).hypot(cu1 * su2 - su1 * cu2 * cos_lam);
        if sin_sig < 1e-13 {
            return Geodesic {
                ellipsoid: true,
                ..Geodesic::default()
            };
        }
        cos_sig = su1 * su2 + cu1 * cu2 * cos_lam;
        sig = sin_sig.atan2(cos_sig);
        let sin_al = cu1 * cu2 * sin_lam / sin_sig;
        cos2a = 1.0 - sin_al * sin_al;
        cos2sm = if cos2a != 0.0 {
            cos_sig - 2.0 * su1 * su2 / cos2a
        } else {
            0.0
        };
        let c = f / 16.0 * cos2a * (4.0 + f * (4.0 - 3.0 * cos2a));
        let prev = lam;
        lam = l
            + (1.0 - c)
                * f
                * sin_al
                * (sig + c * sin_sig * (cos2sm + c * cos_sig * (-1.0 + 2.0 * cos2sm * cos2sm)));
        if (lam - prev).abs() < 1e-12 {
            conv = true;
            break;
        }
        if lam.abs() > PI || !lam.is_finite() {
            break;
        }
    }
    if !conv {
        const R: f64 = 6_371_008.8;
        let (p1, p2) = (lat1 * DEG, lat2 * DEG);
        let h = ((p2 - p1) / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (l / 2.0).sin().powi(2);
        return Geodesic {
            dist_m: 2.0 * R * h.sqrt().min(1.0).asin(),
            az1_deg: wrap360(
                (l.sin() * p2.cos()).atan2(p1.cos() * p2.sin() - p1.sin() * p2.cos() * l.cos())
                    / DEG,
            ),
            az2_deg: wrap360(
                (l.sin() * p1.cos()).atan2(-p2.cos() * p1.sin() + p2.sin() * p1.cos() * l.cos())
                    / DEG,
            ),
            ellipsoid: false,
        };
    }
    let usq = cos2a * (a * a - b * b) / (b * b);
    let aa = 1.0 + usq / 16384.0 * (4096.0 + usq * (-768.0 + usq * (320.0 - 175.0 * usq)));
    let bb = usq / 1024.0 * (256.0 + usq * (-128.0 + usq * (74.0 - 47.0 * usq)));
    let dsig = bb
        * sin_sig
        * (cos2sm
            + bb / 4.0
                * (cos_sig * (-1.0 + 2.0 * cos2sm * cos2sm)
                    - bb / 6.0
                        * cos2sm
                        * (-3.0 + 4.0 * sin_sig * sin_sig)
                        * (-3.0 + 4.0 * cos2sm * cos2sm)));
    Geodesic {
        dist_m: b * aa * (sig - dsig),
        az1_deg: wrap360((cu2 * sin_lam).atan2(cu1 * su2 - su1 * cu2 * cos_lam) / DEG),
        az2_deg: wrap360((cu1 * sin_lam).atan2(-su1 * cu2 + cu1 * su2 * cos_lam) / DEG),
        ellipsoid: true,
    }
}

/// Position resolution found from the coordinates: both multiples of one
/// minute give 1852 m, of 0.1 minute 185 m, else 30 m. Metres.
pub fn infer_pos_res_m(lat: f64, lon: f64) -> f64 {
    let is_mul = |v: f64, unit: f64| {
        let x = v / unit;
        (x - x.round()).abs() < 2e-3
    };
    if is_mul(lat, 1.0 / 60.0) && is_mul(lon, 1.0 / 60.0) {
        1852.0
    } else if is_mul(lat, 1.0 / 600.0) && is_mul(lon, 1.0 / 600.0) {
        185.2
    } else {
        30.0
    }
}

/// One position fix.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KinFix {
    pub lat: f64,
    pub lon: f64,
    /// Altitude, feet, when known.
    pub alt_ft: Option<f64>,
    /// Reception time, seconds on any steady clock.
    pub t: f64,
    /// The time inside the report, seconds of the UTC day, when known.
    pub rep_sec_of_day: Option<f64>,
    /// Rounding of the position, metres (None: found from the coordinates).
    pub pos_res_m: Option<f64>,
    /// Rounding of the altitude, feet.
    pub alt_res_ft: f64,
}

impl KinFix {
    pub fn new(lat: f64, lon: f64, t: f64) -> Self {
        KinFix {
            lat,
            lon,
            alt_ft: None,
            t,
            rep_sec_of_day: None,
            pos_res_m: None,
            alt_res_ft: 100.0,
        }
    }
}

/// Limits of the derivation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KinOptions {
    pub min_dt_sec: f64,
    pub min_dist_sigmas: f64,
    pub long_gap_sec: f64,
    pub max_gap_sec: f64,
    pub max_kt: f64,
    pub max_vs_fpm: f64,
    pub min_track_kt: f64,
    pub jitter_report_sec: f64,
    pub jitter_recv_sec: f64,
    pub max_sigma_frac: f64,
}

impl Default for KinOptions {
    fn default() -> Self {
        KinOptions {
            min_dt_sec: 60.0,
            min_dist_sigmas: 3.0,
            long_gap_sec: 1200.0,
            max_gap_sec: 5400.0,
            max_kt: 1000.0,
            max_vs_fpm: 8000.0,
            min_track_kt: 30.0,
            jitter_report_sec: 3.0,
            jitter_recv_sec: 20.0,
            max_sigma_frac: 0.5,
        }
    }
}

/// Why a pair gave no figure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum KinReason {
    Ok,
    #[default]
    BadInput,
    TooShort,
    TooLong,
    TooClose,
    TooFast,
    TooUncertain,
    ClockMismatch,
}

/// Kinematics derived from two fixes.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DerivedKin {
    pub ok: bool,
    pub reason: KinReason,
    pub dt_sec: f64,
    pub used_report_time: bool,
    pub dist_m: f64,
    pub gs_kt: f64,
    pub gs_sigma_kt: f64,
    pub has_track: bool,
    pub track_deg: f64,
    pub track_sigma_deg: f64,
    pub has_vs: bool,
    pub vs_fpm: f64,
    pub vs_sigma_fpm: f64,
    pub slant_kt: f64,
    pub dist3d_m: f64,
    /// A long gap: an average over a path that may have curved.
    pub averaged: bool,
    /// Good enough to turn an icon.
    pub track_ok: bool,
    pub ellipsoid: bool,
}

/// Ground speed, track and vertical rate from two fixes of one object.
pub fn derive_kin(p0: &KinFix, p1: &KinFix, o: &KinOptions) -> DerivedKin {
    let mut r = DerivedKin::default();
    let ok_lat = |v: f64| v.is_finite() && v.abs() <= 90.0;
    if !ok_lat(p0.lat)
        || !ok_lat(p1.lat)
        || !p0.lon.is_finite()
        || !p1.lon.is_finite()
        || !p0.t.is_finite()
        || !p1.t.is_finite()
    {
        return r;
    }
    let mut dt = p1.t - p0.t;
    let mut jit = o.jitter_recv_sec;
    if let (Some(a), Some(b)) = (p0.rep_sec_of_day, p1.rep_sec_of_day) {
        let mut d = (b - a) % 86400.0;
        if d < -43200.0 {
            d += 86400.0;
        } else if d > 43200.0 {
            d -= 86400.0;
        }
        if d > 0.0 && (d - dt).abs() <= 600f64.max(0.5 * dt.abs()) {
            dt = d;
            jit = o.jitter_report_sec;
            r.used_report_time = true;
        } else if d > 0.0 && dt > 0.0 {
            r.reason = KinReason::ClockMismatch;
            return r;
        }
    }
    r.dt_sec = dt;
    if dt.is_nan() || dt <= 0.0 {
        r.reason = KinReason::BadInput;
        return r;
    }
    if dt < o.min_dt_sec {
        r.reason = KinReason::TooShort;
        return r;
    }
    if dt > o.max_gap_sec {
        r.reason = KinReason::TooLong;
        return r;
    }
    let g = geodesic_inverse(p0.lat, p0.lon, p1.lat, p1.lon);
    r.ellipsoid = g.ellipsoid;
    r.dist_m = g.dist_m;
    let res0 = p0
        .pos_res_m
        .filter(|v| *v > 0.0)
        .unwrap_or_else(|| infer_pos_res_m(p0.lat, p0.lon));
    let res1 = p1
        .pos_res_m
        .filter(|v| *v > 0.0)
        .unwrap_or_else(|| infer_pos_res_m(p1.lat, p1.lon));
    let (s0, s1) = ((res0 * 0.5).max(15.0), (res1 * 0.5).max(15.0));
    let sig_d = (s0 * s0 + s1 * s1).sqrt();
    if g.dist_m < o.min_dist_sigmas * sig_d {
        r.reason = KinReason::TooClose;
        return r;
    }
    let gs = g.dist_m / dt / KT;
    if gs > o.max_kt {
        r.reason = KinReason::TooFast;
        return r;
    }
    let s_pos = sig_d / dt / KT;
    let s_time = gs * 2f64.sqrt() * jit / dt;
    r.gs_kt = gs;
    r.gs_sigma_kt = s_pos.hypot(s_time);
    if r.gs_sigma_kt > o.max_sigma_frac * gs {
        r.reason = KinReason::TooUncertain;
        return r;
    }
    let (a1, a2) = (g.az1_deg * DEG, g.az2_deg * DEG);
    r.track_deg = wrap360((a1.sin() + a2.sin()).atan2(a1.cos() + a2.cos()) / DEG);
    r.track_sigma_deg = (sig_d / g.dist_m).atan().to_degrees().min(90.0);
    r.has_track = gs >= o.min_track_kt;
    r.averaged = dt >= o.long_gap_sec;
    r.track_ok = r.has_track && !r.averaged && r.track_sigma_deg <= 25.0;
    if let (Some(h0), Some(h1)) = (p0.alt_ft, p1.alt_ft) {
        let dh = (h1 - h0) * FT;
        let vs = (h1 - h0) / dt * 60.0;
        if vs.abs() <= o.max_vs_fpm {
            r.has_vs = true;
            r.vs_fpm = vs;
            let sa = (p0.alt_res_ft * 0.5).hypot(p1.alt_res_ft * 0.5);
            r.vs_sigma_fpm = (sa / dt * 60.0).hypot(vs.abs() * 2f64.sqrt() * jit / dt);
            r.dist3d_m = g.dist_m.hypot(dh);
            r.slant_kt = r.dist3d_m / dt / KT;
        }
    }
    r.ok = true;
    r.reason = KinReason::Ok;
    r
}

/// The newest usable pair of a track (oldest first): walks back from the
/// last fix over at most 8 earlier fixes.
pub fn derive_from_track(fixes: &[KinFix], o: &KinOptions) -> DerivedKin {
    let mut best = DerivedKin::default();
    let n = fixes.len();
    if n < 2 {
        return best;
    }
    let last = &fixes[n - 1];
    for i in (n.saturating_sub(9)..n - 1).rev() {
        let d = derive_kin(&fixes[i], last, o);
        if d.ok {
            return d;
        }
        if best.dt_sec == 0.0 {
            best = d;
        }
        if d.reason == KinReason::TooLong {
            break;
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fx(lat: f64, lon: f64, t: f64, alt: Option<f64>, rep: Option<f64>, res: f64) -> KinFix {
        KinFix {
            alt_ft: alt,
            rep_sec_of_day: rep,
            pos_res_m: Some(res),
            ..KinFix::new(lat, lon, t)
        }
    }

    #[test]
    fn vincenty_known_line() {
        // Flinders Peak to Buninyong: 54972.271 m, azimuth 306 deg 52' 05.37".
        let la1 = -(37.0 + 57.0 / 60.0 + 3.72030 / 3600.0);
        let lo1 = 144.0 + 25.0 / 60.0 + 29.52440 / 3600.0;
        let la2 = -(37.0 + 39.0 / 60.0 + 10.15610 / 3600.0);
        let lo2 = 143.0 + 55.0 / 60.0 + 35.38390 / 3600.0;
        let g = geodesic_inverse(la1, lo1, la2, lo2);
        assert!((g.dist_m - 54972.271).abs() < 0.01, "{}", g.dist_m);
        assert!((g.az1_deg - (306.0 + 52.0 / 60.0 + 5.37 / 3600.0)).abs() < 1e-4);
        let g = geodesic_inverse(40.6413, -73.7781, 51.47, -0.4543);
        assert!((g.dist_m / 1000.0 - 5540.0).abs() < 15.0);
        assert!((geodesic_inverse(0.0, 10.0, 1.0, 10.0).dist_m - 110_574.0).abs() < 100.0);
        assert!((geodesic_inverse(89.0, 10.0, 90.0, 10.0).dist_m - 111_694.0).abs() < 100.0);
        assert_eq!(geodesic_inverse(10.0, 20.0, 10.0, 20.0).dist_m, 0.0);
        let n = geodesic_inverse(0.0, 0.0, 0.5, 179.7);
        assert!(n.dist_m.is_finite() && n.dist_m > 1.9e7);
    }

    #[test]
    fn cruise_and_climb() {
        let dm = 450.0 * KT * 600.0;
        let dlon = dm / 6_378_137.0 / DEG;
        let d = derive_kin(
            &fx(0.0, 10.0, 1000.0, Some(35000.0), Some(36000.0), 1.0),
            &fx(0.0, 10.0 + dlon, 1600.0, Some(35000.0), Some(36600.0), 1.0),
            &KinOptions::default(),
        );
        assert!(d.ok && d.used_report_time);
        assert!((d.gs_kt - 450.0).abs() < 0.5 && (d.track_deg - 90.0).abs() < 0.2);
        assert!(d.track_ok && !d.averaged && d.has_vs && d.vs_fpm.abs() < 1e-9);
        assert!(d.gs_sigma_kt > 0.0 && d.gs_sigma_kt < 10.0);
        let dlat = 100_000.0 / 111_000.0;
        let c = derive_kin(
            &fx(10.0, 20.0, 0.0, Some(10000.0), None, 1.0),
            &fx(10.0 + dlat, 20.0, 600.0, Some(16000.0), None, 1.0),
            &KinOptions::default(),
        );
        assert!(c.ok && (c.vs_fpm - 600.0).abs() < 1e-6 && c.slant_kt > c.gs_kt);
        assert!(c.track_deg < 0.1 || c.track_deg > 359.9);
    }

    #[test]
    fn rounding_date_line_and_rejections() {
        assert!((infer_pos_res_m(25.0 + 17.0 / 60.0, 55.0 + 21.5 / 60.0) - 185.2).abs() < 1e-9);
        assert_eq!(
            infer_pos_res_m(25.0 + 17.0 / 60.0, 55.0 + 21.0 / 60.0),
            1852.0
        );
        assert_eq!(infer_pos_res_m(25.123456, 55.654321), 30.0);
        let o = KinOptions::default();
        let d = derive_kin(
            &fx(0.0, 179.9, 0.0, None, None, 1.0),
            &fx(0.0, -179.9, 600.0, None, None, 1.0),
            &o,
        );
        assert!(d.ok && d.dist_m < 25000.0 && (d.track_deg - 90.0).abs() < 0.5);
        let r = |a: KinFix, b: KinFix| derive_kin(&a, &b, &o).reason;
        let p = |la, lo, t| KinFix::new(la, lo, t);
        assert_eq!(r(p(0.0, 0.0, 0.0), p(0.0, 1.0, 30.0)), KinReason::TooShort);
        assert_eq!(r(p(0.0, 0.0, 0.0), p(0.0, 1.0, 6000.0)), KinReason::TooLong);
        assert_eq!(
            r(
                fx(0.0, 0.0, 0.0, None, None, 1852.0),
                fx(0.0, 0.02, 300.0, None, None, 1852.0)
            ),
            KinReason::TooClose
        );
        assert_eq!(
            r(
                fx(0.0, 0.0, 0.0, None, None, 1.0),
                fx(0.0, 20.0, 600.0, None, None, 1.0)
            ),
            KinReason::TooFast
        );
        assert_eq!(
            r(p(0.0, 0.0, 100.0), p(0.0, 1.0, 50.0)),
            KinReason::BadInput
        );
        assert_eq!(
            r(p(f64::NAN, 0.0, 0.0), p(0.0, 1.0, 600.0)),
            KinReason::BadInput
        );
        let m = derive_kin(
            &fx(0.0, 0.0, 100.0, None, Some(3000.0), 1.0),
            &fx(0.0, 1.0, 5100.0, None, Some(3600.0), 1.0),
            &o,
        );
        assert_eq!(m.reason, KinReason::ClockMismatch);
        let w = derive_kin(
            &fx(0.0, 0.0, 100.0, None, Some(86100.0), 1.0),
            &fx(0.0, 1.0, 700.0, None, Some(300.0), 1.0),
            &o,
        );
        assert!(w.ok && (w.dt_sec - 600.0).abs() < 1e-9);
    }

    #[test]
    fn walks_back_over_a_repeat() {
        let f = [
            fx(10.0, 10.0, 0.0, None, None, 1.0),
            fx(10.2, 10.0, 600.0, None, None, 1.0),
            fx(10.2, 10.0, 660.0, None, None, 1.0),
        ];
        let d = derive_from_track(&f, &KinOptions::default());
        assert!(d.ok && (d.dt_sec - 660.0).abs() < 1e-9);
    }
}
