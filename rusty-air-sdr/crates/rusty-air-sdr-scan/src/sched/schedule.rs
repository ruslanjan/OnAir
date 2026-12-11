// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn days_in_month(y: i64, m: u32) -> u32 {
    const D: [u32; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    let leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    if m == 2 && leap {
        29
    } else {
        D[(m as usize - 1).min(11)]
    }
}

fn last_sunday(y: i64, m: u32) -> i64 {
    let d = days_from_civil(y, m, days_in_month(y, m));
    d - i64::from(weekday_from_days(d))
}

fn nth_sunday(y: i64, m: u32, n: i64) -> i64 {
    let d = days_from_civil(y, m, 1);
    d + (7 - i64::from(weekday_from_days(d))) % 7 + 7 * (n - 1)
}

fn year_of(utc: i64) -> i64 {
    civil_from_days(utc.div_euclid(86_400)).0
}

impl Zone {
    /// The offset east of UTC, seconds, at the UTC instant `t`.
    pub fn offset(self, t: i64) -> i32 {
        match self {
            Zone::Utc => 0,
            Zone::Fixed(o) => o,
            Zone::Eu(s) => {
                let y = year_of(t);
                let a = last_sunday(y, 3) * 86_400 + 3600;
                let b = last_sunday(y, 10) * 86_400 + 3600;
                s + if t >= a && t < b { 3600 } else { 0 }
            }
            Zone::Us(s) => {
                let s64 = i64::from(s);
                let y = year_of(t + s64);
                let a = nth_sunday(y, 3, 2) * 86_400 + 7200 - s64;
                let b = nth_sunday(y, 11, 1) * 86_400 + 7200 - (s64 + 3600);
                s + if t >= a && t < b { 3600 } else { 0 }
            }
        }
    }

    pub fn describe(self) -> String {
        let h = |s: i32| format!("{:+}:{:02}", s / 3600, (s.abs() % 3600) / 60);
        match self {
            Zone::Utc => "UTC".into(),
            Zone::Fixed(s) => format!("UTC{}", h(s)),
            Zone::Eu(s) => format!("UTC{} with EU summer time", h(s)),
            Zone::Us(s) => format!("UTC{} with US daylight time", h(s)),
        }
    }
}

/// A wall-clock time to the UTC instant. A time that does not exist (the
/// hour skipped in spring) is the instant after the gap; a time that is
/// there twice (autumn) is the first of the two.
pub fn local_to_utc(z: Zone, y: i64, m: u32, d: u32, hh: u32, mm: u32, ss: u32) -> i64 {
    let l = days_from_civil(y, m, d) * 86_400 + i64::from(hh * 3600 + mm * 60 + ss);
    let o1 = i64::from(z.offset(l - 86_400));
    let o2 = i64::from(z.offset(l + 86_400));
    if o1 == o2 {
        return l - o1;
    }
    let (u1, u2) = (l - o1, l - o2);
    let v1 = i64::from(z.offset(u1)) == o1;
    let v2 = i64::from(z.offset(u2)) == o2;
    match (v1, v2) {
        (true, true) => u1.min(u2),
        (true, false) => u1,
        (false, true) => u2,
        _ => l - o1,
    }
}

fn parse_field(f: &str, lo: u32, hi: u32, set: &mut [bool], what: &str) -> Result<bool, String> {
    let any = f.starts_with('*');
    for item in f.split(',') {
        if item.is_empty() {
            return Err(format!("empty entry in {what}"));
        }
        let (body, step) = match item.split_once('/') {
            Some((b, s)) => match s.parse::<u32>() {
                Ok(v) if v > 0 => (b, v),
                _ => return Err(format!("bad step in {what}")),
            },
            None => (item, 1),
        };
        let (a, b) = if body == "*" {
            (lo, hi)
        } else {
            let (x, y) = match body.split_once('-') {
                Some((x, y)) => (x, Some(y)),
                None => (body, None),
            };
            let a: u32 = x.parse().map_err(|_| format!("bad number in {what}"))?;
            let b = match y {
                Some(y) => y.parse().map_err(|_| format!("bad number in {what}"))?,
                None if item.contains('/') => hi,
                None => a,
            };
            (a, b)
        };
        if a < lo || b > hi || a > b {
            return Err(format!("{what} out of range"));
        }
        let mut v = a;
        while v <= b {
            set[if v == 7 && hi == 7 { 0 } else { v as usize }] = true;
            v += step;
        }
    }
    Ok(any)
}

/// Parse "minute hour day-of-month month day-of-week" (lists, ranges,
/// steps).
pub fn parse_cron(text: &str) -> Result<CronFields, String> {
    let f: Vec<&str> = text.split_whitespace().collect();
    if f.len() != 5 {
        return Err("a cron line has five fields: minute hour day month weekday".into());
    }
    let mut c = CronFields {
        min: [false; 60],
        hour: [false; 24],
        dom: [false; 32],
        mon: [false; 13],
        dow: [false; 7],
        dom_any: true,
        dow_any: true,
    };
    parse_field(f[0], 0, 59, &mut c.min, "minute")?;
    parse_field(f[1], 0, 23, &mut c.hour, "hour")?;
    c.dom_any = parse_field(f[2], 1, 31, &mut c.dom, "day of month")?;
    parse_field(f[3], 1, 12, &mut c.mon, "month")?;
    c.dow_any = parse_field(f[4], 0, 7, &mut c.dow, "weekday")?;
    Ok(c)
}

fn day_matches(c: &CronFields, d: u32, dow: u32) -> bool {
    match (c.dom_any, c.dow_any) {
        (true, true) => true,
        (true, false) => c.dow[dow as usize],
        (false, true) => c.dom[d as usize],
        _ => c.dom[d as usize] || c.dow[dow as usize],
    }
}

impl Default for Schedule {
    fn default() -> Self {
        Schedule::Daily { hour: 6, minute: 0 }
    }
}

impl Schedule {
    pub(super) fn fields(&self) -> Option<CronFields> {
        match self {
            Schedule::Cron { line } => parse_cron(line).ok(),
            Schedule::Daily { hour, minute } | Schedule::Weekly { hour, minute, .. } => {
                if *hour > 23 || *minute > 59 {
                    return None;
                }
                let mut c = CronFields {
                    min: [false; 60],
                    hour: [false; 24],
                    dom: [true; 32],
                    mon: [true; 13],
                    dow: [false; 7],
                    dom_any: true,
                    dow_any: true,
                };
                c.min[*minute as usize] = true;
                c.hour[*hour as usize] = true;
                if let Schedule::Weekly { weekdays, .. } = self {
                    if weekdays & 0x7f == 0 {
                        return None;
                    }
                    for (i, d) in c.dow.iter_mut().enumerate() {
                        *d = (weekdays >> i) & 1 == 1;
                    }
                    c.dow_any = false;
                }
                Some(c)
            }
            _ => None,
        }
    }

    /// Why the schedule cannot run (None: it can).
    pub fn problem(&self) -> Option<String> {
        match self {
            Schedule::Every { every_s, .. } if *every_s <= 0 => {
                Some("the interval must be above 0".into())
            }
            Schedule::Cron { line } => parse_cron(line).err(),
            Schedule::Daily { .. } | Schedule::Weekly { .. } if self.fields().is_none() => {
                Some("bad time or no weekday".into())
            }
            _ => None,
        }
    }

    /// The first run strictly after `after` (UTC), or None. Not for `Pass`.
    pub fn next_run(&self, z: Zone, after: i64) -> Option<i64> {
        match self {
            Schedule::Once { at } => (*at > after).then_some(*at),
            Schedule::Every { at, every_s } => {
                if *every_s <= 0 {
                    None
                } else if after < *at {
                    Some(*at)
                } else {
                    Some(at + ((after - at) / every_s + 1) * every_s)
                }
            }
            Schedule::Pass { .. } => None,
            _ => {
                let c = self.fields()?;
                let d0 = (after + i64::from(z.offset(after))).div_euclid(86_400);
                for k in 0..366 * 9 {
                    let (y, m, d) = civil_from_days(d0 + k);
                    if !c.mon[m as usize] || !day_matches(&c, d, weekday_from_days(d0 + k)) {
                        continue;
                    }
                    let mut best: Option<i64> = None;
                    for h in 0..24 {
                        if !c.hour[h as usize] {
                            continue;
                        }
                        for mi in 0..60 {
                            if !c.min[mi as usize] {
                                continue;
                            }
                            let u = local_to_utc(z, y, m, d, h, mi, 0);
                            if u > after && best.is_none_or(|b| u < b) {
                                best = Some(u);
                            }
                        }
                    }
                    if best.is_some() {
                        return best;
                    }
                }
                None
            }
        }
    }

    /// Each run in (from, to], at most `max`.
    pub fn runs_between(&self, z: Zone, from: i64, to: i64, max: usize) -> Vec<i64> {
        let mut r = Vec::new();
        let mut t = from;
        while r.len() < max {
            match self.next_run(z, t) {
                Some(n) if n <= to => {
                    r.push(n);
                    t = n;
                }
                _ => break,
            }
        }
        r
    }

    /// A short line: "daily 06:30", "every 2 h", "cron 0 */6 * * *".
    pub fn describe(&self) -> String {
        match self {
            Schedule::Once { .. } => "once".into(),
            Schedule::Every { every_s, .. } => {
                if every_s % 3600 == 0 {
                    format!("every {} h", every_s / 3600)
                } else if every_s % 60 == 0 {
                    format!("every {} min", every_s / 60)
                } else {
                    format!("every {every_s} s")
                }
            }
            Schedule::Daily { hour, minute } => format!("daily {hour:02}:{minute:02}"),
            Schedule::Weekly {
                hour,
                minute,
                weekdays,
            } => {
                const DN: [&str; 7] = ["Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"];
                let d: Vec<&str> = (0..7)
                    .filter(|i| (weekdays >> i) & 1 == 1)
                    .map(|i| DN[i])
                    .collect();
                format!("{} {hour:02}:{minute:02}", d.join(","))
            }
            Schedule::Cron { line } => format!("cron {line}"),
            Schedule::Pass {
                satellite,
                min_elevation_deg,
                ..
            } => format!("{satellite} above {min_elevation_deg:.0} deg"),
        }
    }
}

fn bad_char(c: char) -> bool {
    (c as u32) < 32
        || c as u32 == 127
        || matches!(c, '<' | '>' | ':' | '"' | '|' | '?' | '*' | '\\')
}

/// Characters a file name may not have become `_` (also `/`).
pub fn sanitize_name(s: &str) -> String {
    s.chars()
        .map(|c| if bad_char(c) || c == '/' { '_' } else { c })
        .collect()
}

fn clean_path(p: &str) -> String {
    let mut out = String::new();
    for seg in p.split('/') {
        let seg = seg.trim_end_matches(['.', ' ']).trim_start_matches(' ');
        if !seg.is_empty() {
            if !out.is_empty() {
                out.push('/');
            }
            out += seg;
        }
    }
    crate::util::cut(&out, 200).to_owned()
}

fn token_value(tok: &str, pad: usize, f: &NameFields) -> Option<String> {
    let lt = f.utc + i64::from(f.zone_offset_s);
    let (y, m, d) = civil_from_days(lt.div_euclid(86_400));
    let sod = lt.rem_euclid(86_400);
    let (uy, um, ud) = civil_from_days(f.utc.div_euclid(86_400));
    let usod = f.utc.rem_euclid(86_400);
    Some(match tok {
        "date" => format!("{y:04}-{m:02}-{d:02}"),
        "time" => format!("{:02}-{:02}-{:02}", sod / 3600, sod / 60 % 60, sod % 60),
        "datetime" => format!(
            "{y:04}{m:02}{d:02}-{:02}{:02}{:02}",
            sod / 3600,
            sod / 60 % 60,
            sod % 60
        ),
        "yyyy" => format!("{y:04}"),
        "mm" => format!("{m:02}"),
        "dd" => format!("{d:02}"),
        "HH" => format!("{:02}", sod / 3600),
        "MM" => format!("{:02}", sod / 60 % 60),
        "SS" => format!("{:02}", sod % 60),
        "utcdate" => format!("{uy:04}-{um:02}-{ud:02}"),
        "utctime" => format!("{:02}-{:02}-{:02}", usod / 3600, usod / 60 % 60, usod % 60),
        "freq" if f.freq_hz > 0.0 => format!("{:.3}MHz", f.freq_hz / 1e6),
        "freq" => "nofreq".into(),
        "freq_mhz" => format!("{:.3}", f.freq_hz / 1e6),
        "freq_khz" => format!("{:.0}", f.freq_hz / 1e3),
        "freq_hz" => format!("{:.0}", f.freq_hz),
        "n" => format!("{:0pad$}", f.counter),
        "mode" => sanitize_name(if f.mode.is_empty() { "nomode" } else { &f.mode }),
        "job" => sanitize_name(if f.job.is_empty() { "job" } else { &f.job }),
        "kind" => sanitize_name(&f.kind),
        "sat" => sanitize_name(&f.satellite),
        _ => return None,
    })
}

/// Fill the `{token}`s of a name pattern. `/` makes sub-folders; the result
/// has no bad characters, no `..` and at most 200 characters.
pub fn expand_name(pattern: &str, f: &NameFields) -> String {
    let pat = if pattern.is_empty() {
        DEFAULT_NAME_PATTERN
    } else {
        pattern
    };
    let mut out = String::new();
    let mut rest = pat;
    while let Some(i) = rest.find('{') {
        out += &rest[..i];
        let after = &rest[i..];
        match after.find('}') {
            None => {
                out.push('{');
                rest = &after[1..];
            }
            Some(e) => {
                let mut tok = &after[1..e];
                let mut pad = 1;
                if let Some((t, w)) = tok.split_once(':') {
                    pad = w.parse::<usize>().unwrap_or(1).clamp(1, 9);
                    tok = t;
                }
                if let Some(v) = token_value(tok, pad, f) {
                    out += &v;
                }
                rest = &after[e + 1..];
            }
        }
    }
    out += rest;
    let cleaned: String = out
        .chars()
        .map(|c| if bad_char(c) { '_' } else { c })
        .collect();
    let r = clean_path(&cleaned);
    if r.is_empty() { "recording".into() } else { r }
}

/// None when the pattern is good, else what is wrong.
pub fn validate_name(pattern: &str) -> Option<String> {
    let f = NameFields::default();
    let mut rest = pattern;
    loop {
        let open = rest.find('{');
        let close = rest.find('}');
        match (open, close) {
            (None, None) => return None,
            (None, Some(_)) => return Some("a } without a {".into()),
            (Some(o), Some(c)) if c < o => return Some("a } without a {".into()),
            (Some(_), None) => return Some("a { is not closed".into()),
            (Some(o), Some(c)) => {
                let mut tok = &rest[o + 1..c];
                if let Some((t, _)) = tok.split_once(':') {
                    if t != "n" {
                        return Some("only {n} takes a :width".into());
                    }
                    tok = t;
                }
                if token_value(tok, 1, &f).is_none() {
                    return Some(format!("unknown {{{tok}}}"));
                }
                rest = &rest[c + 1..];
            }
        }
    }
}
