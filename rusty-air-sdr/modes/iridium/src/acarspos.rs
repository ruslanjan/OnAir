// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ACARS helpers shared by Iridium ACARS and Inmarsat Aero: positions from text reports (port of the text part of
//! `core/src/aero/aero_pos.cpp`: label 16 / 12 positions, "POS" and "/PS" reports), the label name and the short reading of
//! fixed-format texts from `rust/rusty_air_sdr_acars`.

/// A position read from an ACARS text.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TextPosition {
    pub kind: String,
    pub lat: f64,
    pub lon: f64,
    pub alt_ft: Option<i32>,
    /// HHMMSS of the report, seconds of the day (UTC).
    pub sec_of_day: Option<i32>,
}

fn digits(s: &[u8], a: usize, n: usize) -> bool {
    a + n <= s.len() && s[a..a + n].iter().all(|c| c.is_ascii_digit())
}
fn num(s: &[u8], a: usize, n: usize) -> i32 {
    s[a..a + n]
        .iter()
        .fold(0, |v, &c| v * 10 + (c - b'0') as i32)
}

/// [NS]ddddd[ ][EW]dddddd at p; minutes: DDMMm (else thousandths of a degree). Returns the end.
fn coords(s: &[u8], p: usize, minutes: bool) -> Option<(usize, f64, f64)> {
    if p >= s.len() || (s[p] != b'N' && s[p] != b'S') || !digits(s, p + 1, 5) {
        return None;
    }
    let mut q = p + 6;
    if q < s.len() && s[q] == b' ' {
        q += 1;
    }
    if q >= s.len() || (s[q] != b'E' && s[q] != b'W') || !digits(s, q + 1, 6) {
        return None;
    }
    let a = num(s, p + 1, 5);
    let b = num(s, q + 1, 6);
    let (mut lat, mut lon) = if minutes {
        if a % 1000 >= 600 || b % 1000 >= 600 {
            return None;
        }
        (
            (a / 1000) as f64 + (a % 1000) as f64 / 600.0,
            (b / 1000) as f64 + (b % 1000) as f64 / 600.0,
        )
    } else {
        (a as f64 / 1000.0, b as f64 / 1000.0)
    };
    if lat > 90.0 || lon > 180.0 {
        return None;
    }
    if s[p] == b'S' {
        lat = -lat;
    }
    if s[q] == b'W' {
        lon = -lon;
    }
    Some((q + 7, lat, lon))
}

/// ",[waypoint,]HHMMSS,FL" after the position.
fn time_and_level(s: &[u8], e: usize, out: &mut TextPosition) {
    let mut f: Vec<&[u8]> = Vec::new();
    let mut i = e;
    while i < s.len() && s[i] == b',' && f.len() < 4 {
        let mut j = i + 1;
        while j < s.len() && !matches!(s[j], b',' | b'/' | b'\r' | b'\n') {
            j += 1;
        }
        f.push(&s[i + 1..j]);
        i = j;
    }
    let is_time = |t: &[u8]| {
        t.len() == 6
            && digits(t, 0, 6)
            && num(t, 0, 2) < 24
            && num(t, 2, 2) < 60
            && num(t, 4, 2) < 60
    };
    let mut k = 0;
    if !f.is_empty() && !is_time(f[0]) {
        k = 1;
    }
    if k < f.len() && is_time(f[k]) {
        out.sec_of_day = Some(num(f[k], 0, 2) * 3600 + num(f[k], 2, 2) * 60 + num(f[k], 4, 2));
        if k + 1 < f.len() {
            let fl = f[k + 1];
            if !fl.is_empty() && fl.len() <= 3 && digits(fl, 0, fl.len()) {
                out.alt_ft = Some(num(fl, 0, fl.len()) * 100);
            }
        }
    }
}

fn parse_f64(s: &[u8]) -> Option<(f64, usize)> {
    let mut e = 0;
    while e < s.len() && (s[e].is_ascii_digit() || s[e] == b'.') {
        e += 1;
    }
    std::str::from_utf8(&s[..e])
        .ok()?
        .parse::<f64>()
        .ok()
        .map(|v| (v, e))
}

fn label16(s: &[u8]) -> Option<TextPosition> {
    if s.len() < 6 || (s[0] != b'N' && s[0] != b'S') || s[1] != b' ' {
        return None;
    }
    let (la, n) = parse_f64(&s[2..])?;
    let mut p = 2 + n;
    if p >= s.len() || (s[p] != b',' && s[p] != b'/') {
        return None;
    }
    p += 1;
    if p >= s.len() || (s[p] != b'E' && s[p] != b'W') {
        return None;
    }
    let ew = s[p];
    p += 1;
    while p < s.len() && s[p] == b' ' {
        p += 1;
    }
    let (lo, n) = parse_f64(&s[p..])?;
    p += n;
    if la > 90.0 || lo > 180.0 {
        return None;
    }
    let mut out = TextPosition {
        kind: "label 16 position".into(),
        lat: if s[0] == b'S' { -la } else { la },
        lon: if ew == b'W' { -lo } else { lo },
        ..Default::default()
    };
    if p < s.len() && s[p] == b',' {
        let a = &s[p + 1..];
        if a.first().is_some_and(|c| c.is_ascii_digit()) {
            let mut e = 0;
            while e < a.len() && e < 6 && a[e].is_ascii_digit() {
                e += 1;
            }
            out.alt_ft = Some(num(a, 0, e));
        } else if a.starts_with(b"GRD") {
            out.alt_ft = Some(0);
        }
    }
    Some(out)
}

/// A reported position may be out of range or wrapped: latitude beyond +-90 is refused, longitude brought into -180..180,
/// and exactly 0, 0 (no fix) refused.
pub fn sanitize(lat: f64, lon: f64) -> Option<(f64, f64)> {
    if !lat.is_finite() || !lon.is_finite() || lat.abs() > 90.0 || lon.abs() > 360.0 {
        return None;
    }
    let lon = if lon > 180.0 {
        lon - 360.0
    } else if lon < -180.0 {
        lon + 360.0
    } else {
        lon
    };
    if lat == 0.0 && lon == 0.0 {
        return None;
    }
    Some((lat, lon))
}

/// Text position reports: label 16 / 12, "POS" and "/PS" (degrees, minutes and tenths; label 20: thousandths).
pub fn parse_text_position(label: &str, text: &str) -> Option<TextPosition> {
    let s = text.as_bytes();
    if (label == "16" || label == "12")
        && let Some(p) = label16(s)
    {
        return sanitize(p.lat, p.lon).map(|(lat, lon)| TextPosition { lat, lon, ..p });
    }
    let tenths = label != "20";
    for key in [&b"POS"[..], &b"/PS"[..]] {
        let mut f = 0;
        while f + key.len() <= s.len() {
            if &s[f..f + key.len()] == key
                && let Some((e, lat, lon)) = coords(s, f + 3, tenths)
            {
                let mut out = TextPosition {
                    kind: if label == "20" {
                        "label 20 POS report"
                    } else {
                        "POS report"
                    }
                    .into(),
                    lat,
                    lon,
                    ..Default::default()
                };
                time_and_level(s, e, &mut out);
                let (lat, lon) = sanitize(out.lat, out.lon)?;
                out.lat = lat;
                out.lon = lon;
                return Some(out);
            }
            f += 1;
        }
    }
    None
}

/// The name of an ACARS label ("" when not known).
pub fn label_text(label: &str) -> String {
    let b = label.as_bytes();
    if b.len() != 2 {
        return String::new();
    }
    let l1 = if b[0] == b'_' && b[1] == b'd' {
        0x7f
    } else {
        b[1]
    };
    rusty_air_sdr_acars::label::label_text(b[0], l1).to_string()
}

/// The short reading of fixed-format texts (OOOI times of the Q labels, the media advisory), "" when none.
pub fn decode_text(label: &str, text: &str) -> String {
    let mut buf = [0u8; 512];
    let n = {
        let mut out = rusty_air_sdr_acars::text::Buf::new(&mut buf);
        rusty_air_sdr_acars::label::decode_text(label.as_bytes(), text.as_bytes(), &mut out);
        out.len()
    };
    String::from_utf8_lossy(&buf[..n]).into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn positions() {
        let p = parse_text_position("H1", "#M1BPOSN25123E056456,PARAR,125000,370,TOTOX").unwrap();
        assert!(
            (p.lat - (25.0 + 12.3 / 60.0)).abs() < 1e-9
                && (p.lon - (56.0 + 45.6 / 60.0)).abs() < 1e-9
        );
        assert_eq!(p.alt_ft, Some(37000));
        assert_eq!(p.sec_of_day, Some(12 * 3600 + 50 * 60));
        let p = parse_text_position("16", "N 47.123,W 122.456,35000").unwrap();
        assert!(
            (p.lat - 47.123).abs() < 1e-9
                && (p.lon + 122.456).abs() < 1e-9
                && p.alt_ft == Some(35000)
        );
        assert!(parse_text_position("H1", "NO POSITION HERE").is_none());
        assert!(parse_text_position("H1", "POSN99999E999999").is_none());
        assert!(!label_text("H1").is_empty());
    }
}
