// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers that the modules share: UTC dates without a time crate,
//! atomic file writes, and the CSV cell reader and writer.

use std::io::Write;
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

/// Milliseconds in one day.
pub const DAY_MS: i64 = 86_400_000;

/// The time now in UTC milliseconds.
pub fn now_ms() -> i64 {
    ms_of(SystemTime::now())
}

/// A [`SystemTime`] in UTC milliseconds (negative before 1970).
pub fn ms_of(t: SystemTime) -> i64 {
    match t.duration_since(UNIX_EPOCH) {
        Ok(d) => d.as_millis().min(i64::MAX as u128) as i64,
        Err(e) => -(e.duration().as_millis().min(i64::MAX as u128) as i64),
    }
}

/// UTC milliseconds as a [`SystemTime`].
pub fn time_of(ms: i64) -> SystemTime {
    if ms >= 0 {
        UNIX_EPOCH + std::time::Duration::from_millis(ms as u64)
    } else {
        UNIX_EPOCH - std::time::Duration::from_millis(ms.unsigned_abs())
    }
}

/// (year, month 1..=12, day 1..=31) of a day number since 1970-01-01.
/// The algorithm is Howard Hinnant's `civil_from_days` (public domain).
pub fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// The day number since 1970-01-01 of a date (the inverse of
/// [`civil_from_days`]).
pub fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y.rem_euclid(400);
    let m = m as i64;
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// The UTC day of a time in milliseconds.
pub fn day_of(ms: i64) -> i64 {
    ms.div_euclid(DAY_MS)
}

/// "2026-12-09" for a day number.
pub fn day_name(day: i64) -> String {
    let (y, m, d) = civil_from_days(day);
    format!("{y:04}-{m:02}-{d:02}")
}

/// The day number of "2026-12-09"; None when the text is not such a date.
pub fn parse_day(s: &str) -> Option<i64> {
    let b = s.as_bytes();
    if b.len() != 10 || b[4] != b'-' || b[7] != b'-' {
        return None;
    }
    let y: i64 = s[0..4].parse().ok()?;
    let m: u32 = s[5..7].parse().ok()?;
    let d: u32 = s[8..10].parse().ok()?;
    if !(1..=12).contains(&m) || !(1..=31).contains(&d) {
        return None;
    }
    let day = days_from_civil(y, m, d);
    (civil_from_days(day) == (y, m, d)).then_some(day)
}

/// "2026-12-09T08:30:00Z" (ISO 8601, UTC, whole seconds).
pub fn iso_utc(ms: i64) -> String {
    let day = day_of(ms);
    let s = ms.rem_euclid(DAY_MS) / 1000;
    format!(
        "{}T{:02}:{:02}:{:02}Z",
        day_name(day),
        s / 3600,
        (s / 60) % 60,
        s % 60
    )
}

/// "20261209-083000" (UTC): for file names.
pub fn stamp(ms: i64) -> String {
    let (y, m, d) = civil_from_days(day_of(ms));
    let s = ms.rem_euclid(DAY_MS) / 1000;
    format!(
        "{y:04}{m:02}{d:02}-{:02}{:02}{:02}",
        s / 3600,
        (s / 60) % 60,
        s % 60
    )
}

/// Write a file so that a crash never leaves half of it: the data goes to
/// `<name>.tmp`, then the temporary file replaces the old one.
pub fn write_atomic(path: &Path, data: &[u8]) -> std::io::Result<()> {
    if let Some(dir) = path.parent()
        && !dir.as_os_str().is_empty()
    {
        std::fs::create_dir_all(dir)?;
    }
    let mut tmp = path.as_os_str().to_owned();
    tmp.push(".tmp");
    let tmp = std::path::PathBuf::from(tmp);
    let res = (|| {
        let mut f = std::fs::File::create(&tmp)?;
        f.write_all(data)?;
        f.sync_all()?;
        drop(f);
        std::fs::rename(&tmp, path)
    })();
    if res.is_err() {
        let _ = std::fs::remove_file(&tmp);
    }
    res
}

/// One CSV cell (RFC 4180): quoted only when it holds a delimiter, a quote,
/// a line break, or a space at either end.
pub fn csv_cell(s: &str) -> String {
    let plain = !s.contains([',', ';', '"', '\r', '\n'])
        && (s.is_empty() || (!s.starts_with(' ') && !s.ends_with(' ')));
    if plain {
        return s.to_owned();
    }
    let mut o = String::with_capacity(s.len() + 2);
    o.push('"');
    for c in s.chars() {
        if c == '"' {
            o.push('"');
        }
        o.push(c);
    }
    o.push('"');
    o
}

/// The delimiter of a CSV text: ';' when the first line has more of them
/// than commas.
pub fn delim_of(text: &str) -> char {
    let first = text.lines().next().unwrap_or("");
    if first.matches(';').count() > first.matches(',').count() {
        ';'
    } else {
        ','
    }
}

/// The rows of a CSV text. Quoted cells may hold the delimiter, doubled
/// quotes and line breaks. A byte order mark is skipped; empty lines are
/// left out.
pub fn csv_rows(text: &str, delim: char) -> Vec<Vec<String>> {
    let t = text.strip_prefix('\u{feff}').unwrap_or(text);
    let mut rows = Vec::new();
    let mut row: Vec<String> = Vec::new();
    let mut cell = String::new();
    let mut quoted = false;
    let mut any = false;
    let mut it = t.chars().peekable();
    let end_row = |row: &mut Vec<String>, cell: &mut String, any: &mut bool, rows: &mut Vec<_>| {
        row.push(std::mem::take(cell));
        if *any || row.len() > 1 || !row[0].is_empty() {
            rows.push(std::mem::take(row));
        }
        row.clear();
        *any = false;
    };
    while let Some(c) = it.next() {
        if quoted {
            if c == '"' {
                if it.peek() == Some(&'"') {
                    cell.push('"');
                    it.next();
                } else {
                    quoted = false;
                }
            } else {
                cell.push(c);
            }
        } else if c == '"' && cell.trim_matches([' ', '\t']).is_empty() {
            quoted = true;
            any = true;
            cell.clear();
        } else if c == delim {
            row.push(std::mem::take(&mut cell));
            any = true;
        } else if c == '\n' || c == '\r' {
            if c == '\r' && it.peek() == Some(&'\n') {
                it.next();
            }
            end_row(&mut row, &mut cell, &mut any, &mut rows);
        } else {
            cell.push(c);
        }
    }
    if !cell.is_empty() || !row.is_empty() || any {
        end_row(&mut row, &mut cell, &mut any, &mut rows);
    }
    rows
}

/// A number as short text with '.' ("12.5", "3", never "-0").
pub fn num_text(v: f64, decimals: usize) -> String {
    if !v.is_finite() {
        return "0".into();
    }
    let mut s = format!("{v:.decimals$}");
    if s.contains('.') {
        while s.ends_with('0') {
            s.pop();
        }
        if s.ends_with('.') {
            s.pop();
        }
    }
    if s == "-0" || s.is_empty() {
        "0".into()
    } else {
        s
    }
}

/// A file name part made safe on every system: letters, digits, '-', '_'
/// and '.' only (others become '_'), at most 80 characters, never empty.
pub fn safe_name(s: &str) -> String {
    let mut o: String = s
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' || c == '.' {
                c
            } else {
                '_'
            }
        })
        .take(80)
        .collect();
    while o.starts_with('.') {
        o.remove(0);
    }
    if o.is_empty() { "file".into() } else { o }
}

/// A temporary folder that is deleted when dropped (tests).
#[cfg(test)]
pub(crate) struct TempDir(pub std::path::PathBuf);

#[cfg(test)]
impl TempDir {
    pub fn new(tag: &str) -> TempDir {
        use std::sync::atomic::{AtomicU64, Ordering};
        static N: AtomicU64 = AtomicU64::new(0);
        let p = std::env::temp_dir().join(format!(
            "rusty-air-sdr-store-{tag}-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&p);
        std::fs::create_dir_all(&p).unwrap();
        TempDir(p)
    }
    pub fn path(&self) -> &Path {
        &self.0
    }
}

#[cfg(test)]
impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dates() {
        assert_eq!(day_name(0), "1970-01-01");
        assert_eq!(parse_day("2026-12-09"), Some(days_from_civil(2026, 12, 9)));
        assert_eq!(day_name(days_from_civil(2000, 2, 29)), "2000-02-29");
        assert_eq!(parse_day("2026-02-30"), None);
        assert_eq!(parse_day("x"), None);
        assert_eq!(iso_utc(1_792_658_400_000), "2026-10-22T08:40:00Z");
        assert_eq!(iso_utc(-1000), "1969-12-31T23:59:59Z");
        assert_eq!(stamp(0), "19700101-000000");
        for d in [-1000, -1, 0, 1, 20_000, 60_000] {
            let (y, m, dd) = civil_from_days(d);
            assert_eq!(days_from_civil(y, m, dd), d);
        }
    }

    #[test]
    fn csv() {
        assert_eq!(csv_cell("a"), "a");
        assert_eq!(csv_cell("a,b"), "\"a,b\"");
        assert_eq!(csv_cell("say \"hi\""), "\"say \"\"hi\"\"\"");
        let rows = csv_rows(
            "\u{feff}a,b\r\n\"x,1\",\"multi\nline\"\n\n\"q\"\"\",\n",
            ',',
        );
        assert_eq!(
            rows,
            vec![
                vec!["a".to_string(), "b".into()],
                vec!["x,1".into(), "multi\nline".into()],
                vec!["q\"".into(), "".into()],
            ]
        );
        assert_eq!(delim_of("a;b;c,d\n1"), ';');
        assert_eq!(num_text(12.50, 3), "12.5");
        assert_eq!(num_text(-0.0001, 2), "0");
        assert_eq!(safe_name("../a b?"), "_a_b_");
    }

    #[test]
    fn atomic_write() {
        let d = TempDir::new("util");
        let p = d.path().join("x/y.txt");
        write_atomic(&p, b"one").unwrap();
        write_atomic(&p, b"two").unwrap();
        assert_eq!(std::fs::read(&p).unwrap(), b"two");
        assert!(!d.path().join("x/y.txt.tmp").exists());
    }
}
