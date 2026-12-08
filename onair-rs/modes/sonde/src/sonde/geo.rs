// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! WGS84 helpers: geodetic <-> ECEF, ECEF velocity <-> east / north / up, GPS time.

use std::f64::consts::PI;

pub const A: f64 = 6378137.0;
pub const F: f64 = 1.0 / 298.257223563;
pub const E2: f64 = F * (2.0 - F);
/// GPS time runs ahead of UTC by the leap seconds since 1980 (18 since 2017).
pub const GPS_MINUS_UTC_S: f64 = 18.0;
/// 1980-01-06 00:00:00 UTC.
pub const GPS_EPOCH_UNIX: f64 = 315964800.0;

pub fn lla_to_ecef(lat: f64, lon: f64, h: f64) -> (f64, f64, f64) {
    let (la, lo) = (lat.to_radians(), lon.to_radians());
    let n = A / (1.0 - E2 * la.sin() * la.sin()).sqrt();
    (
        (n + h) * la.cos() * lo.cos(),
        (n + h) * la.cos() * lo.sin(),
        (n * (1.0 - E2) + h) * la.sin(),
    )
}

pub fn ecef_to_lla(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let p = x.hypot(y);
    let mut la = z.atan2(p * (1.0 - E2));
    let mut h = 0.0;
    for _ in 0..8 {
        let n = A / (1.0 - E2 * la.sin() * la.sin()).sqrt();
        h = p / la.cos() - n;
        la = z.atan2(p * (1.0 - E2 * n / (n + h)));
    }
    (la * 180.0 / PI, y.atan2(x) * 180.0 / PI, h)
}

/// ECEF velocity at a position -> (east, north, up).
pub fn ecef_vel_to_enu(lat: f64, lon: f64, vx: f64, vy: f64, vz: f64) -> (f64, f64, f64) {
    let (la, lo) = (lat.to_radians(), lon.to_radians());
    let e = -lo.sin() * vx + lo.cos() * vy;
    let n = -la.sin() * lo.cos() * vx - la.sin() * lo.sin() * vy + la.cos() * vz;
    let u = la.cos() * lo.cos() * vx + la.cos() * lo.sin() * vy + la.sin() * vz;
    (e, n, u)
}

pub fn enu_vel_to_ecef(lat: f64, lon: f64, e: f64, n: f64, u: f64) -> (f64, f64, f64) {
    let (la, lo) = (lat.to_radians(), lon.to_radians());
    let vx = -lo.sin() * e - la.sin() * lo.cos() * n + la.cos() * lo.cos() * u;
    let vy = lo.cos() * e - la.sin() * lo.sin() * n + la.cos() * lo.sin() * u;
    let vz = la.cos() * n + la.sin() * u;
    (vx, vy, vz)
}

/// GPS week and time of week (s) to UTC Unix seconds.
pub fn gps_to_unix(week: i32, tow: f64) -> f64 {
    GPS_EPOCH_UNIX + 604800.0 * week as f64 + tow - GPS_MINUS_UTC_S
}

/// UTC Unix seconds to (GPS week, time of week).
pub fn unix_to_gps(unix: f64) -> (i32, f64) {
    let g = unix + GPS_MINUS_UTC_S - GPS_EPOCH_UNIX;
    let w = (g / 604800.0).floor();
    (w as i32, g - w * 604800.0)
}

/// Days since 1970-01-01 of a civil date (proleptic Gregorian).
pub fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

/// Civil date from days since 1970-01-01: (year, month, day).
pub fn civil_from_days(z: i64) -> (i64, i64, i64) {
    let z = z + 719468;
    let era = if z >= 0 { z } else { z - 146096 } / 146097;
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (if m <= 2 { y + 1 } else { y }, m, d)
}

pub fn civil_to_unix(y: i64, mo: i64, d: i64, hh: i64, mm: i64, ss: f64) -> f64 {
    days_from_civil(y, mo, d) as f64 * 86400.0 + (hh * 3600 + mm * 60) as f64 + ss
}

/// "YYYY-MM-DD hh:mm:ss" of a Unix time (UTC).
pub fn fmt_utc(t: f64) -> String {
    if !t.is_finite() {
        return String::new();
    }
    let s = t.floor() as i64;
    let (y, m, d) = civil_from_days(s.div_euclid(86400));
    let r = s.rem_euclid(86400);
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02}",
        r / 3600,
        r / 60 % 60,
        r % 60
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn roundtrips() {
        let (x, y, z) = lla_to_ecef(52.1, 21.0, 12000.0);
        let (la, lo, h) = ecef_to_lla(x, y, z);
        assert!((la - 52.1).abs() < 1e-7 && (lo - 21.0).abs() < 1e-7 && (h - 12000.0).abs() < 1e-3);
        let (vx, vy, vz) = enu_vel_to_ecef(52.1, 21.0, 3.0, -4.0, 5.0);
        let (e, n, u) = ecef_vel_to_enu(52.1, 21.0, vx, vy, vz);
        assert!((e - 3.0).abs() < 1e-9 && (n + 4.0).abs() < 1e-9 && (u - 5.0).abs() < 1e-9);
        assert_eq!(days_from_civil(2026, 12, 8), 20795);
        assert_eq!(civil_from_days(20795), (2026, 12, 8));
        let (w, tow) = unix_to_gps(1.8e9);
        assert!((gps_to_unix(w, tow) - 1.8e9).abs() < 1e-6);
        assert_eq!(fmt_utc(0.0), "1970-01-01 00:00:00");
    }
}
