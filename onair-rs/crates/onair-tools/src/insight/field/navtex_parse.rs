// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The text helpers of the NAVTEX "warnings in force" set (port of the
//! parsing part of `dect2/marine/marine_navtex_force.h`).

use std::collections::BTreeSet;

/// The subjects that are warnings: A navigational, B meteorological, D
/// search and rescue, J GNSS, K other navaids, L more navigational.
pub fn is_warning(subject: char) -> bool {
    matches!(subject, 'A' | 'B' | 'D' | 'J' | 'K' | 'L')
}

fn alnum(b: u8) -> bool {
    b.is_ascii_alphanumeric()
}

fn digits(w: &str) -> String {
    w.chars().filter(char::is_ascii_digit).collect()
}

/// A number without leading zeros ("081" -> "81").
fn plain(d: &str) -> String {
    let t = d.trim_start_matches('0');
    if t.is_empty() { "0".into() } else { t.into() }
}

/// "123/24" -> "123/24" (leading zeros dropped: "081/24" = "81/24"),
/// "WZ 1093" -> "WZ1093".
pub fn numbers(line: &str) -> Vec<String> {
    let l = line.as_bytes();
    let mut v = Vec::new();
    let mut i = 0;
    while i < l.len() {
        if !l[i].is_ascii_digit() || (i > 0 && (alnum(l[i - 1]) || l[i - 1] == b'/')) {
            i += 1;
            continue;
        }
        let mut j = i;
        while j < l.len() && l[j].is_ascii_digit() {
            j += 1;
        }
        if j < l.len() && l[j] == b'/' && j - i <= 4 {
            let mut k = j + 1;
            while k < l.len() && l[k].is_ascii_digit() {
                k += 1;
            }
            let ylen = k - j - 1;
            if (ylen == 2 || ylen == 4) && (k == l.len() || !alnum(l[k])) {
                let yy = &line[k - 2..k];
                v.push(format!("{}/{yy}", plain(&line[i..j])));
            }
            i = k + 1;
            continue;
        }
        i = j + 1;
    }
    let mut p = 0;
    while let Some(q) = line[p..].find("WZ ") {
        let at = p + q;
        p = at + 3;
        if at > 0 && alnum(l[at - 1]) {
            continue;
        }
        let d: String = line[at + 3..].chars().take_while(char::is_ascii_digit).collect();
        if (2..=4).contains(&d.len()) {
            v.push(format!("WZ{}", plain(&d)));
        }
    }
    v
}

/// NAVTEX headers named in a cancellation: two letters and two digits
/// ("EA42"), the subject one of the warning letters.
pub fn headers(line: &str) -> Vec<String> {
    let l = line.as_bytes();
    let mut v = Vec::new();
    for i in 0..l.len().saturating_sub(3) {
        if (i > 0 && alnum(l[i - 1])) || (i + 4 < l.len() && alnum(l[i + 4])) {
            continue;
        }
        if l[i].is_ascii_uppercase() && is_warning(l[i + 1] as char) && l[i + 2].is_ascii_digit() && l[i + 3].is_ascii_digit() {
            v.push(String::from_utf8_lossy(&l[i..i + 4]).into_owned());
        }
    }
    v
}

/// The references in the first three lines of an upper-case text: what
/// other messages use to name this one.
pub fn own_refs(text: &str) -> Vec<String> {
    let mut v: Vec<String> = Vec::new();
    for l in text.lines().filter(|l| !l.trim().is_empty()).take(3) {
        if l.contains("CANCEL") {
            continue;
        }
        for r in numbers(l) {
            if !v.contains(&r) {
                v.push(r);
            }
        }
    }
    v
}

/// What an upper-case message cancels: the references after each "CANCEL"
/// to the end of that sentence, but not "CANCEL THIS ...".
pub fn cancel_refs(text: &str) -> BTreeSet<String> {
    let b = text.as_bytes();
    let mut s = BTreeSet::new();
    let mut p = 0;
    while let Some(q) = text.get(p..).and_then(|t| t.find("CANCEL")) {
        let mut a = p + q + 6;
        while a < b.len() && b[a].is_ascii_alphabetic() {
            a += 1; // CANCELS, CANCELLED
        }
        let e = b[a..].iter().position(|c| *c == b'.' || *c == b'\n').map_or(b.len(), |x| a + x);
        p = e;
        let Some(part) = text.get(a..e) else { continue };
        if part.trim_start_matches(' ').starts_with("THIS") {
            continue;
        }
        s.extend(numbers(part));
        s.extend(headers(part));
    }
    s
}

fn month_of(w: &str) -> Option<i64> {
    const M: [&str; 12] = ["JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC"];
    M.iter().position(|m| w.starts_with(m)).map(|i| i as i64 + 1)
}

/// Days from 1970-01-01 of a civil date (Howard Hinnant's algorithm).
fn days_from_civil(y: i64, month: i64, d: i64) -> i64 {
    let y = if month <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let doy = (153 * ((month + 9) % 12) + 2) / 5 + d - 1;
    era * 146_097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719_468
}

/// The year and the month (1 - 12) of a Unix time.
fn year_month(t: i64) -> (i64, i64) {
    let z = t.div_euclid(86400) + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let mp = (5 * (doe - (365 * yoe + yoe / 4 - yoe / 100)) + 2) / 153;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + i64::from(month <= 2), month)
}

fn utc_of(y: i64, month: i64, d: i64, h: i64, mi: i64) -> Option<i64> {
    ((1..=31).contains(&d) && h <= 23 && mi <= 59).then(|| days_from_civil(y, month, d) * 86400 + h * 3600 + mi * 60)
}

/// The time in "CANCEL THIS MSG 241800 UTC NOV 24" (DDHHMM, month, year)
/// of an upper-case text; `None` when there is none.
pub fn self_expiry(text: &str, rx: i64) -> Option<i64> {
    let p = text.find("CANCEL THIS")?;
    let tail: String = text[p + 11..].chars().take(80).collect();
    let (mut dtg, mut mon, mut yr) = (String::new(), None::<i64>, String::new());
    for w in tail.split_whitespace() {
        let d = digits(w);
        if dtg.is_empty() && d.len() == 6 && (w.len() == 6 || w.ends_with('Z') || w.contains("UTC")) {
            dtg = d;
        } else if !dtg.is_empty() && mon.is_none() && month_of(w).is_some() {
            mon = month_of(w);
        } else if mon.is_some() && (d.len() == 2 || d.len() == 4) && d.len() == w.len() {
            yr = d;
            break;
        }
    }
    if dtg.is_empty() {
        return None;
    }
    let (now_year, now_month) = year_month(rx);
    let month = mon.unwrap_or(now_month);
    let year = match yr.len() {
        2 => 2000 + yr.parse::<i64>().ok()?,
        4 => yr.parse().ok()?,
        _ => now_year,
    };
    let n = |a: usize| dtg[a..a + 2].parse::<i64>().ok();
    let (day, hh, mm) = (n(0)?, n(2)?, n(4)?);
    let t = utc_of(year, month, day, hh, mm)?;
    if mon.is_none() && t < rx - 86400 {
        // no month: the next such day
        return if month == 12 { utc_of(year + 1, 1, day, hh, mm) } else { utc_of(year, month + 1, day, hh, mm) };
    }
    Some(t)
}

/// The first line that says something (not the date-time group line).
pub fn title_of(text: &str) -> String {
    let mut first = "";
    for l in text.lines().map(str::trim).filter(|l| !l.is_empty()) {
        if first.is_empty() {
            first = l;
        }
        let dtg = l.len() >= 6 && l.len() < 24 && l.as_bytes()[0].is_ascii_digit() && l.contains("UTC");
        if !dtg {
            return l.chars().take(90).collect();
        }
    }
    first.to_string()
}

/// The same message with a small number of damaged characters.
pub fn similar(a: &str, b: &str) -> bool {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    if a.len() < 20 || b.len() < 20 {
        return false;
    }
    let n = a.len().min(b.len());
    if a.len().max(b.len()) - n > n / 20 {
        return false;
    }
    let diff = a.iter().zip(b).filter(|(x, y)| x != y && **x != b'*' && **y != b'*').count();
    diff <= n / 50
}

/// The series numbers and the years that an "... IN FORCE ..." list of an
/// upper-case text names.
pub fn in_force_list(text: &str) -> (BTreeSet<String>, BTreeSet<String>) {
    let (mut named, mut years) = (BTreeSet::new(), BTreeSet::new());
    let (mut year, mut after) = (String::new(), false);
    for l in text.lines() {
        after |= l.contains("IN FORCE");
        if !after {
            continue;
        }
        for r in numbers(l) {
            if let Some((_, y)) = r.split_once('/') {
                years.insert(y.to_string());
            }
            named.insert(r);
        }
        let series = l.find("SERIES");
        for w in l.split_whitespace() {
            let d = digits(w);
            let colon = usize::from(w.ends_with(':'));
            if d.len() == 4 && d.len() + colon >= w.len() && series.is_some_and(|sp| l.find(w).is_some_and(|x| x < sp)) {
                year = d[2..].to_string();
                years.insert(year.clone());
            } else if !year.is_empty() && !d.is_empty() && d.len() <= 4 && d.len() + 1 >= w.len() {
                named.insert(format!("{}/{year}", plain(&d)));
            }
        }
    }
    (named, years)
}
