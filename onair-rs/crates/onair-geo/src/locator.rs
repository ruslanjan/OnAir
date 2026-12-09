// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Maidenhead locators, coordinate text, degrees-minutes-seconds and the
//! great circle on a sphere. Port of `core/src/geo/maidenhead.cpp`.

use std::f64::consts::PI;

/// The mean Earth radius (IUGG), km.
pub const EARTH_KM: f64 = 6371.0088;

const DEG: f64 = PI / 180.0;

/// Wrap an angle to -180..180 degrees.
pub fn wrap180(d: f64) -> f64 {
    let mut d = (d + 180.0) % 360.0;
    if d < 0.0 {
        d += 360.0;
    }
    d - 180.0
}

/// Wrap an angle to 0..360 degrees.
pub fn wrap360(d: f64) -> f64 {
    let d = d % 360.0;
    if d < 0.0 { d + 360.0 } else { d }
}

// The deepest level (8 characters) is 1/120 degree of longitude and 1/240
// degree of latitude: positions are counted in those units.
fn units(v: f64, off: f64, per: f64, max: i64) -> i64 {
    let u = ((v + off) * per + 1e-9).floor() as i64;
    u.clamp(0, max - 1)
}

/// The locator of a position, 2, 4, 6 or 8 characters ("KO24pq34").
/// A latitude of 90 or a longitude of 180 falls in the last square.
/// An empty text for NaN.
pub fn to_locator(lat: f64, lon: f64, chars: usize) -> String {
    if !lat.is_finite() || !lon.is_finite() {
        return String::new();
    }
    let chars = match chars {
        0..=2 => 2,
        3..=4 => 4,
        5..=6 => 6,
        _ => 8,
    };
    let lon = if (-180.0..=180.0).contains(&lon) {
        lon
    } else {
        wrap180(lon)
    };
    let u = units(lon, 180.0, 120.0, 360 * 120);
    let v = units(lat, 90.0, 240.0, 180 * 240);
    let c = |base: u8, n: i64| char::from(base + n as u8);
    let mut s = String::with_capacity(chars);
    s.push(c(b'A', u / 2400));
    s.push(c(b'A', v / 2400));
    if chars >= 4 {
        s.push(c(b'0', (u / 240) % 10));
        s.push(c(b'0', (v / 240) % 10));
    }
    if chars >= 6 {
        s.push(c(b'a', (u / 10) % 24));
        s.push(c(b'a', (v / 10) % 24));
    }
    if chars >= 8 {
        s.push(c(b'0', u % 10));
        s.push(c(b'0', v % 10));
    }
    s
}

/// A square that a locator names.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocatorSquare {
    /// The centre, degrees.
    pub lat: f64,
    pub lon: f64,
    /// The size of the square, degrees.
    pub height: f64,
    pub width: f64,
}

/// The square of a locator (2, 4, 6 or 8 characters, either case, spaces
/// ignored). None when the text is not a locator.
pub fn from_locator(text: &str) -> Option<LocatorSquare> {
    let l: Vec<u8> = text
        .bytes()
        .filter(|b| !b.is_ascii_whitespace())
        .map(|b| b.to_ascii_uppercase())
        .collect();
    if !matches!(l.len(), 2 | 4 | 6 | 8) {
        return None;
    }
    let (mut lon, mut lat, mut w, mut h) = (-180.0, -90.0, 20.0, 10.0);
    for (lvl, p) in l.chunks(2).enumerate() {
        let (a, b) = (p[0], p[1]);
        let ok = match lvl {
            0 => (b'A'..=b'R').contains(&a) && (b'A'..=b'R').contains(&b),
            2 => (b'A'..=b'X').contains(&a) && (b'A'..=b'X').contains(&b),
            _ => a.is_ascii_digit() && b.is_ascii_digit(),
        };
        if !ok {
            return None;
        }
        let (x, y) = if lvl % 2 == 1 {
            (a - b'0', b - b'0')
        } else {
            (a - b'A', b - b'A')
        };
        if lvl > 0 {
            let d = if lvl == 2 { 24.0 } else { 10.0 };
            w /= d;
            h /= d;
        }
        lon += f64::from(x) * w;
        lat += f64::from(y) * h;
    }
    Some(LocatorSquare {
        lat: lat + h / 2.0,
        lon: lon + w / 2.0,
        height: h,
        width: w,
    })
}

#[derive(Default)]
struct Group {
    n: Vec<f64>,
    hemi: u8,
    neg: bool,
}

/// A latitude and a longitude from text: "54.687, 25.280", "54.687N 25.280E",
/// "-33.9 151.2", `54°41'13"N 25°16'48"E`, "54 41 13 N 25 16 48 E",
/// "N54 41.2 E25 16.8". None when the text is not a position on Earth.
pub fn parse_coordinates(text: &str) -> Option<(f64, f64)> {
    let b = text.as_bytes();
    let mut g: Vec<Group> = vec![Group::default()];
    fn close(g: &mut Vec<Group>) {
        if !g.last().is_some_and(|x| x.n.is_empty()) {
            g.push(Group::default());
        }
    }
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        let starts_num = c.is_ascii_digit()
            || c == b'.'
            || ((c == b'-' || c == b'+')
                && i + 1 < b.len()
                && (b[i + 1].is_ascii_digit() || b[i + 1] == b'.'));
        if starts_num {
            let mut e = i + 1;
            while e < b.len() && (b[e].is_ascii_digit() || b[e] == b'.') {
                e += 1;
            }
            let v: f64 = text[i..e].parse().ok()?;
            if g.last()?.n.len() == 3 {
                close(&mut g);
            }
            let last = g.last_mut()?;
            if last.n.is_empty() && c == b'-' {
                last.neg = true;
            } else if c == b'-' {
                return None;
            }
            last.n.push(v.abs());
            i = e;
            continue;
        }
        let u = c.to_ascii_uppercase();
        if matches!(u, b'N' | b'S' | b'E' | b'W') {
            let last = g.last_mut()?;
            if !last.n.is_empty() && last.hemi == 0 {
                last.hemi = u;
                close(&mut g);
            } else {
                close(&mut g);
                let last = g.last_mut()?;
                if last.hemi != 0 {
                    return None;
                }
                last.hemi = u;
            }
        } else if c == b',' || c == b';' {
            close(&mut g);
        } else if c.is_ascii_alphabetic() {
            return None;
        }
        i += 1;
    }
    if g.last().is_some_and(|x| x.n.is_empty() && x.hemi == 0) {
        g.pop();
    }
    if g.len() == 1 && g[0].hemi == 0 && matches!(g[0].n.len(), 2 | 4 | 6) {
        let k = g[0].n.len() / 2;
        let tail = g[0].n.split_off(k);
        g.push(Group {
            n: tail,
            ..Group::default()
        });
    }
    if g.len() != 2 {
        return None;
    }
    let mut v = [0.0; 2];
    for (j, q) in g.iter().enumerate() {
        if q.n.is_empty() || q.n.len() > 3 {
            return None;
        }
        for k in 1..q.n.len() {
            if q.n[k] >= 60.0 || q.n[k - 1] != q.n[k - 1].floor() {
                return None;
            }
        }
        let mut x =
            q.n[0] + q.n.get(1).map_or(0.0, |m| m / 60.0) + q.n.get(2).map_or(0.0, |s| s / 3600.0);
        if q.neg {
            x = -x;
        }
        if q.hemi == b'S' || q.hemi == b'W' {
            if q.neg {
                return None;
            }
            x = -x;
        }
        v[j] = x;
    }
    let is_lon = |h: u8| h == b'E' || h == b'W';
    let is_lat = |h: u8| h == b'N' || h == b'S';
    let lon_first = is_lon(g[0].hemi) || is_lat(g[1].hemi);
    if lon_first && (is_lat(g[0].hemi) || is_lon(g[1].hemi)) {
        return None;
    }
    let (lat, lon) = if lon_first {
        (v[1], v[0])
    } else {
        (v[0], v[1])
    };
    (lat.abs() <= 90.0 && lon.abs() <= 180.0).then_some((lat, lon))
}

/// A position as a locator or as coordinate text (see [`parse_coordinates`]).
pub fn parse_position(text: &str) -> Option<(f64, f64)> {
    from_locator(text)
        .map(|s| (s.lat, s.lon))
        .or_else(|| parse_coordinates(text))
}

/// One angle as degrees, minutes and seconds with its hemisphere: `54°41'13.2"N`.
pub fn to_dms(deg: f64, is_lat: bool) -> String {
    let h = match (is_lat, deg < 0.0) {
        (true, false) => 'N',
        (true, true) => 'S',
        (false, false) => 'E',
        (false, true) => 'W',
    };
    let mut a = deg.abs();
    let mut d = a as i64;
    a = (a - d as f64) * 60.0;
    let mut m = a as i64;
    let mut s = (a - m as f64) * 60.0;
    if s >= 59.95 {
        s = 0.0;
        m += 1;
        if m == 60 {
            m = 0;
            d += 1;
        }
    }
    format!("{d}\u{b0}{m:02}'{s:04.1}\"{h}")
}

/// Distance (km, on a sphere of the mean Earth radius) and initial bearing
/// (degrees from true north, 0..360) from point 1 to point 2.
pub fn great_circle(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> (f64, f64) {
    let (p1, p2, dl) = (lat1 * DEG, lat2 * DEG, (lon2 - lon1) * DEG);
    let a = ((p2 - p1) / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    let km = 2.0 * EARTH_KM * a.sqrt().atan2((1.0 - a).max(0.0).sqrt());
    let b = (dl.sin() * p2.cos()).atan2(p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos()) / DEG;
    (km, (b + 360.0) % 360.0)
}

/// The point `km` from a position along `bearing_deg` (sphere).
pub fn destination(lat: f64, lon: f64, bearing_deg: f64, km: f64) -> (f64, f64) {
    let (d, b, p) = (km / EARTH_KM, bearing_deg * DEG, lat * DEG);
    let sp = (p.sin() * d.cos() + p.cos() * d.sin() * b.cos()).clamp(-1.0, 1.0);
    let la = sp.asin();
    let lo = lon * DEG + (b.sin() * d.sin() * p.cos()).atan2(d.cos() - p.sin() * sp);
    (la / DEG, wrap180(lo / DEG))
}

/// `n` points (lat, lon) on the circle of radius `km` around a position
/// (a satellite footprint, a range ring).
pub fn circle_points(lat: f64, lon: f64, km: f64, n: usize) -> Vec<(f64, f64)> {
    (0..n)
        .map(|i| destination(lat, lon, 360.0 * i as f64 / n as f64, km))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_locators() {
        assert_eq!(to_locator(54.687, 25.280, 4), "KO24");
        assert_eq!(to_locator(54.687, 25.280, 6), "KO24pq");
        assert_eq!(to_locator(54.687, 25.280, 8), "KO24pq34");
        assert_eq!(to_locator(48.146, 11.608, 6), "JN58td");
        assert_eq!(to_locator(48.146, 11.608, 2), "JN");
        assert_eq!(to_locator(-34.91, -56.21, 6), "GF15vc");
        assert_eq!(to_locator(38.92, -77.07, 6), "FM18lw");
        assert_eq!(to_locator(-41.28, 174.77, 6), "RE78jr");
    }

    #[test]
    fn edges_and_poles() {
        assert_eq!(to_locator(-90.0, -180.0, 8), "AA00aa00");
        assert_eq!(to_locator(90.0, 180.0, 8), "RR99xx99");
        assert_eq!(to_locator(90.0, 0.0, 6), "JR09ax");
        assert_eq!(to_locator(-90.0, 0.0, 6), "JA00aa");
        assert_eq!(to_locator(0.0, 0.0, 6), "JJ00aa");
        assert_eq!(to_locator(-1e-9, -1e-9, 6), "II99xx");
        assert_eq!(to_locator(10.0, 190.0, 6), to_locator(10.0, -170.0, 6));
        assert!(to_locator(f64::NAN, 0.0, 6).is_empty());
    }

    #[test]
    fn decoding() {
        let s = from_locator("KO24").unwrap();
        assert!((s.lat - 54.5).abs() < 1e-9 && (s.lon - 25.0).abs() < 1e-9);
        assert_eq!((s.height, s.width), (1.0, 2.0));
        let s = from_locator("ko24PQ").unwrap();
        assert!((s.lat - (54.0 + 16.5 / 24.0)).abs() < 1e-9);
        assert!((s.lon - (24.0 + 15.5 / 12.0)).abs() < 1e-9);
        assert!((s.height - 1.0 / 24.0).abs() < 1e-12 && (s.width - 2.0 / 24.0).abs() < 1e-12);
        let s = from_locator("KO24pq34").unwrap();
        assert!((s.height - 1.0 / 240.0).abs() < 1e-12 && (s.width - 1.0 / 120.0).abs() < 1e-12);
        assert_eq!(to_locator(s.lat, s.lon, 8), "KO24pq34");
        let s = from_locator("RR").unwrap();
        assert_eq!((s.lat, s.lon), (85.0, 170.0));
        let s = from_locator(" JN58td ").unwrap();
        assert_eq!(to_locator(s.lat, s.lon, 6), "JN58td");
        for bad in ["SA", "KO2", "KO24yz", "KOAB", "KO24pqab", "", "ÄÖ"] {
            assert!(from_locator(bad).is_none(), "{bad}");
        }
    }

    #[test]
    fn round_trips_over_the_globe() {
        let mut y = -89.9;
        while y < 90.0 {
            let mut x = -179.9;
            while x < 180.0 {
                let s = to_locator(y, x, 8);
                let q = from_locator(&s).unwrap();
                assert!((q.lat - y).abs() <= q.height / 2.0 + 1e-9);
                assert!((q.lon - x).abs() <= q.width / 2.0 + 1e-9);
                assert_eq!(to_locator(q.lat, q.lon, 8), s);
                x += 2.71;
            }
            y += 1.37;
        }
    }

    #[test]
    fn coordinate_text() {
        let near = |t: &str, la: f64, lo: f64| {
            let (a, b) = parse_coordinates(t).unwrap_or_else(|| panic!("{t}"));
            assert!(
                (a - la).abs() < 1e-6 && (b - lo).abs() < 1e-6,
                "{t}: {a} {b}"
            );
        };
        let dms = 54.0 + 41.0 / 60.0 + 13.0 / 3600.0;
        near("54.687, 25.280", 54.687, 25.28);
        near("54.687 25.280", 54.687, 25.28);
        near("-33.9 151.2", -33.9, 151.2);
        near("33.9S 70.5W", -33.9, -70.5);
        near("N54.687 E25.28", 54.687, 25.28);
        near("25.28E 54.687N", 54.687, 25.28);
        near("54°41'13\"N 25°16'48\"E", dms, 25.28);
        near("54 41 13 N 25 16 48 E", dms, 25.28);
        near("54 41 13 25 16 48", dms, 25.28);
        near("N54 41.2 E25 16.8", 54.0 + 41.2 / 60.0, 25.28);
        near(
            "48°08′45.6″S 11°36′28.8″W",
            -(48.0 + 8.0 / 60.0 + 45.6 / 3600.0),
            -(11.0 + 36.0 / 60.0 + 28.8 / 3600.0),
        );
        for bad in [
            "91 10",
            "10 181",
            "54 61 0 25 0 0",
            "54.5",
            "54N 25N",
            "KO24",
            "",
            "1.2.3 4",
        ] {
            assert!(parse_coordinates(bad).is_none(), "{bad}");
        }
        assert_eq!(parse_position("KO24"), Some((54.5, 25.0)));
        assert!(parse_position("54.5 25").is_some());
    }

    #[test]
    fn dms_text() {
        assert_eq!(to_dms(54.687, true), "54°41'13.2\"N");
        assert_eq!(to_dms(-0.5, false), "0°30'00.0\"W");
    }

    #[test]
    fn great_circles() {
        let (km, b) = great_circle(54.687, 25.280, 48.146, 11.608);
        assert!(
            km > 1150.0 && km < 1210.0 && b > 230.0 && b < 250.0,
            "{km} {b}"
        );
        let (km, b) = great_circle(0.0, 0.0, 0.0, 90.0);
        assert!((km - EARTH_KM * PI / 2.0).abs() < 1e-6 && (b - 90.0).abs() < 1e-9);
        assert_eq!(great_circle(10.0, 20.0, 10.0, 20.0).0, 0.0);
        let (la, lo) = destination(54.687, 25.280, 240.0, 1000.0);
        let (km, b) = great_circle(54.687, 25.280, la, lo);
        assert!((km - 1000.0).abs() < 1e-6 && (b - 240.0).abs() < 1e-6);
        let ring = circle_points(10.0, 179.5, 500.0, 36);
        assert_eq!(ring.len(), 36);
        for (la, lo) in ring {
            assert!((great_circle(10.0, 179.5, la, lo).0 - 500.0).abs() < 1e-6);
            assert!(lo.abs() <= 180.0);
        }
    }
}
