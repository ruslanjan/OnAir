// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small shared helpers: civil dates (no libc time calls), CSV fields, the
//! wall clock.

use std::time::{SystemTime, UNIX_EPOCH};

/// Unix seconds now (wall clock).
pub fn wall_now() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// Unix seconds of a `SystemTime` (0 before 1970).
pub fn unix_of(t: SystemTime) -> f64 {
    t.duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// Days since 1970-01-01 of a civil date (proleptic Gregorian).
pub fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let m = i64::from(m);
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + i64::from(d) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// The civil date (year, month 1..=12, day 1..=31) of a day number.
pub fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// The weekday of a day number, 0 = Sunday.
pub fn weekday_from_days(z: i64) -> u32 {
    (z + 4).rem_euclid(7) as u32
}

/// Calendar fields of a Unix time in milliseconds (UTC).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Civil {
    pub y: i64,
    pub mo: u32,
    pub d: u32,
    pub h: u32,
    pub mi: u32,
    pub s: u32,
    pub ms: u32,
}

pub fn civil_of_ms(at_ms: i64) -> Civil {
    let days = at_ms.div_euclid(86_400_000);
    let rem = at_ms.rem_euclid(86_400_000);
    let (y, mo, d) = civil_from_days(days);
    Civil {
        y,
        mo,
        d,
        h: (rem / 3_600_000) as u32,
        mi: (rem / 60_000 % 60) as u32,
        s: (rem / 1000 % 60) as u32,
        ms: (rem % 1000) as u32,
    }
}

/// UTC "2026-11-30T10:15:00.123Z".
pub fn iso_utc_ms(at_ms: i64) -> String {
    let c = civil_of_ms(at_ms);
    format!(
        "{:04}-{:02}-{:02}T{:02}:{:02}:{:02}.{:03}Z",
        c.y, c.mo, c.d, c.h, c.mi, c.s, c.ms
    )
}

/// One CSV field: quoted when it holds a comma, a quote or a line break.
pub fn csv_field(f: &str) -> String {
    if !f.contains([',', '"', '\n', '\r']) {
        return f.to_owned();
    }
    format!("\"{}\"", f.replace('"', "\"\""))
}

/// A CSV field that a spreadsheet must not run as a formula: a leading
/// `= + - @` gets a `'` in front.
pub fn csv_field_safe(f: &str) -> String {
    if f.starts_with(['=', '+', '-', '@']) {
        csv_field(&format!("'{f}"))
    } else {
        csv_field(f)
    }
}

/// Split one CSV line (quotes and doubled quotes).
pub fn csv_split(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut quoted = false;
    let mut it = line.chars().peekable();
    while let Some(c) = it.next() {
        if quoted {
            if c == '"' {
                if it.peek() == Some(&'"') {
                    cur.push('"');
                    it.next();
                } else {
                    quoted = false;
                }
            } else {
                cur.push(c);
            }
        } else if c == '"' {
            quoted = true;
        } else if c == ',' {
            out.push(std::mem::take(&mut cur));
        } else {
            cur.push(c);
        }
    }
    out.push(cur);
    out
}

/// Cut a string to at most `max` bytes on a character boundary.
pub fn cut(s: &str, max: usize) -> &str {
    if s.len() <= max {
        return s;
    }
    let mut e = max;
    while !s.is_char_boundary(e) {
        e -= 1;
    }
    &s[..e]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn civil_dates() {
        assert_eq!(days_from_civil(1970, 1, 1), 0);
        assert_eq!(days_from_civil(2000, 3, 1), 11_017);
        for z in [-800_000, -1, 0, 59, 11_016, 20_000, 2_000_000] {
            let (y, m, d) = civil_from_days(z);
            assert_eq!(days_from_civil(y, m, d), z);
        }
        assert_eq!(weekday_from_days(0), 4); // Thursday
        assert_eq!(iso_utc_ms(1_764_497_700_123), "2025-11-30T10:15:00.123Z");
        assert_eq!(iso_utc_ms(-1), "1969-12-31T23:59:59.999Z");
    }

    #[test]
    fn csv() {
        assert_eq!(csv_field("a,b"), "\"a,b\"");
        assert_eq!(csv_field_safe("=1+1"), "'=1+1");
        assert_eq!(csv_split("a,\"b,\"\"c\",d"), vec!["a", "b,\"c", "d"]);
        assert_eq!(cut("aé", 2), "a");
    }
}
