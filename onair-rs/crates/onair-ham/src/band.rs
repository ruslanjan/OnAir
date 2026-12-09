// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Amateur bands, call sign and locator checks, Maidenhead locators and the
//! great-circle distance. Port of parts of `core/src/ham/ham.cpp` and
//! `core/src/geo/maidenhead.cpp`.

/// One amateur band (the union of the ITU regions).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HamBand {
    pub name: &'static str,
    pub lo_hz: f64,
    pub hi_hz: f64,
}

/// The amateur bands, low to high.
pub const HAM_BANDS: &[HamBand] = &[
    HamBand {
        name: "160m",
        lo_hz: 1.8e6,
        hi_hz: 2.0e6,
    },
    HamBand {
        name: "80m",
        lo_hz: 3.5e6,
        hi_hz: 4.0e6,
    },
    HamBand {
        name: "60m",
        lo_hz: 5.3515e6,
        hi_hz: 5.3665e6,
    },
    HamBand {
        name: "40m",
        lo_hz: 7.0e6,
        hi_hz: 7.3e6,
    },
    HamBand {
        name: "30m",
        lo_hz: 10.1e6,
        hi_hz: 10.15e6,
    },
    HamBand {
        name: "20m",
        lo_hz: 14.0e6,
        hi_hz: 14.35e6,
    },
    HamBand {
        name: "17m",
        lo_hz: 18.068e6,
        hi_hz: 18.168e6,
    },
    HamBand {
        name: "15m",
        lo_hz: 21.0e6,
        hi_hz: 21.45e6,
    },
    HamBand {
        name: "12m",
        lo_hz: 24.89e6,
        hi_hz: 24.99e6,
    },
    HamBand {
        name: "10m",
        lo_hz: 28.0e6,
        hi_hz: 29.7e6,
    },
    HamBand {
        name: "6m",
        lo_hz: 50.0e6,
        hi_hz: 54.0e6,
    },
    HamBand {
        name: "4m",
        lo_hz: 70.0e6,
        hi_hz: 70.5e6,
    },
    HamBand {
        name: "2m",
        lo_hz: 144.0e6,
        hi_hz: 148.0e6,
    },
    HamBand {
        name: "70cm",
        lo_hz: 420.0e6,
        hi_hz: 450.0e6,
    },
    HamBand {
        name: "23cm",
        lo_hz: 1240.0e6,
        hi_hz: 1300.0e6,
    },
];

/// The band that contains `hz`.
pub fn band_at(hz: f64) -> Option<&'static HamBand> {
    HAM_BANDS.iter().find(|b| hz >= b.lo_hz && hz <= b.hi_hz)
}

/// The ADIF band name ("20m") of a frequency; "" outside the amateur bands.
pub fn band_name_for(hz: f64) -> &'static str {
    band_at(hz).map_or("", |b| b.name)
}

/// The sort order of an ADIF band name: 2190m first, unknown bands last (100).
pub fn band_order(band: &str) -> usize {
    const ORDER: &[&str] = &[
        "2190m", "630m", "560m", "160m", "80m", "60m", "40m", "30m", "20m", "17m", "15m", "12m",
        "10m", "8m", "6m", "5m", "4m", "2m", "1.25m", "70cm", "33cm", "23cm", "13cm", "9cm", "6cm",
        "3cm", "1.25cm", "6mm", "4mm", "2.5mm", "2mm", "1mm",
    ];
    let b = band.to_ascii_lowercase();
    ORDER.iter().position(|o| *o == b).unwrap_or(100)
}

fn grid_like(s: &[u8]) -> bool {
    s.len() == 4
        && (b'A'..=b'R').contains(&s[0])
        && (b'A'..=b'R').contains(&s[1])
        && s[2].is_ascii_digit()
        && s[3].is_ascii_digit()
}

/// A 4 or 6 character Maidenhead locator.
pub fn grid_valid(g: &str) -> bool {
    let g = g.to_ascii_uppercase();
    let b = g.as_bytes();
    if b.len() != 4 && b.len() != 6 {
        return false;
    }
    if !grid_like(&b[..4]) {
        return false;
    }
    b.len() == 4 || ((b'A'..=b'X').contains(&b[4]) && (b'A'..=b'X').contains(&b[5]))
}

/// A plain call sign shape (prefix, digit, suffix); a `/P` style part is allowed.
pub fn call_valid(call: &str) -> bool {
    let c = call.to_ascii_uppercase();
    let core = c
        .split('/')
        .fold("", |best, p| if p.len() > best.len() { p } else { best });
    let b = core.as_bytes();
    if b.len() < 3 || b.len() > 6 || !b.iter().all(|c| c.is_ascii_alphanumeric()) {
        return false;
    }
    let Some(d) = b.iter().rposition(|c| c.is_ascii_digit()) else {
        return false;
    };
    if d == 0 || d + 1 >= b.len() || b.len() - d - 1 > 3 {
        return false;
    }
    b[d + 1..].iter().all(|c| c.is_ascii_alphabetic())
}

/// "DL/LY1ABC/P" -> "LY1ABC": the longest part with a digit and a letter.
pub fn base_call(call: &str) -> String {
    let c = call.to_ascii_uppercase();
    let mut best = "";
    for part in c.split('/') {
        let dig = part.bytes().any(|b| b.is_ascii_digit());
        let alpha = part.bytes().any(|b| b.is_ascii_alphabetic());
        if dig && alpha && part.len() > best.len() {
            best = part;
        }
    }
    if best.is_empty() {
        c.clone()
    } else {
        best.to_owned()
    }
}

/// The centre (latitude, longitude) of a 2, 4, 6 or 8 character locator.
pub fn from_maidenhead(s: &str) -> Option<(f64, f64)> {
    let l: Vec<u8> = s
        .bytes()
        .filter(|b| !b.is_ascii_whitespace())
        .map(|b| b.to_ascii_uppercase())
        .collect();
    if ![2, 4, 6, 8].contains(&l.len()) {
        return None;
    }
    let (mut lon, mut lat, mut w, mut h) = (-180.0, -90.0, 20.0, 10.0);
    for (lvl, pair) in l.chunks(2).enumerate() {
        let (a, b) = (pair[0], pair[1]);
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
    Some((lat + h / 2.0, lon + w / 2.0))
}

/// The locator of a position, with 4, 6 or 8 characters.
pub fn to_maidenhead(lat: f64, lon: f64, chars: usize) -> String {
    if !lat.is_finite() || !lon.is_finite() {
        return String::new();
    }
    let units = |v: f64, off: f64, per: f64, max: i64| -> i64 {
        (((v + off) * per + 1e-9).floor() as i64).clamp(0, max - 1)
    };
    let u = units(lon.clamp(-180.0, 180.0), 180.0, 120.0, 360 * 120);
    let v = units(lat.clamp(-90.0, 90.0), 90.0, 240.0, 180 * 240);
    let ch = |base: u8, n: i64| char::from(base + n as u8);
    let mut s = String::new();
    s.push(ch(b'A', u / 2400));
    s.push(ch(b'A', v / 2400));
    if chars >= 4 {
        s.push(ch(b'0', (u / 240) % 10));
        s.push(ch(b'0', (v / 240) % 10));
    }
    if chars >= 6 {
        s.push(ch(b'a', (u / 10) % 24));
        s.push(ch(b'a', (v / 10) % 24));
    }
    if chars >= 8 {
        s.push(ch(b'0', u % 10));
        s.push(ch(b'0', v % 10));
    }
    s
}

/// The great-circle distance (km) and the initial bearing (degrees).
pub fn great_circle(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> (f64, f64) {
    let r = std::f64::consts::PI / 180.0;
    let (p1, p2, dl) = (lat1 * r, lat2 * r, (lon2 - lon1) * r);
    let a = ((p2 - p1) / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    let km = 2.0 * 6371.0088 * a.sqrt().atan2((1.0 - a).max(0.0).sqrt());
    let b = (dl.sin() * p2.cos()).atan2(p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos()) / r;
    (km, (b + 360.0) % 360.0)
}

/// The distance (km) and bearing between two locators.
pub fn grid_distance(from: &str, to: &str) -> Option<(f64, f64)> {
    let (a, b) = (from_maidenhead(from)?, from_maidenhead(to)?);
    Some(great_circle(a.0, a.1, b.0, b.1))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bands_and_calls() {
        assert_eq!(band_name_for(14.074e6), "20m");
        assert_eq!(band_name_for(27.0e6), "");
        assert!(band_order("160m") < band_order("70cm"));
        assert!(
            call_valid("LY1ABC")
                && call_valid("k1abc/p")
                && !call_valid("ABC")
                && !call_valid("1ABC")
        );
        assert!(
            grid_valid("KO24") && grid_valid("ko24pq") && !grid_valid("ZZ00") && !grid_valid("KO2")
        );
        assert_eq!(base_call("DL/LY1ABC/P"), "LY1ABC");
        assert_eq!(base_call("k1abc"), "K1ABC");
    }

    #[test]
    fn locators() {
        let (lat, lon) = from_maidenhead("KO24").unwrap();
        assert!((lat - 54.5).abs() < 1e-9 && (lon - 25.0).abs() < 1e-9);
        assert_eq!(to_maidenhead(54.68, 25.28, 6), "KO24pq");
        assert!(from_maidenhead("ZZ").is_none());
        let (km, brg) = grid_distance("FN31", "JO01").unwrap();
        assert!((km - 5560.0).abs() < 100.0, "{km}");
        assert!(brg > 40.0 && brg < 60.0, "{brg}");
    }
}
