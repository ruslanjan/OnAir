// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Kind {
    pub const ALL: [Kind; 5] = [
        Kind::Aircraft,
        Kind::Ship,
        Kind::Aprs,
        Kind::Frequency,
        Kind::Words,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Kind::Aircraft => "aircraft",
            Kind::Ship => "ship",
            Kind::Aprs => "aprs",
            Kind::Frequency => "frequency",
            Kind::Words => "words",
        }
    }
}

impl Default for List {
    fn default() -> Self {
        List {
            id: String::new(),
            name: "List".into(),
            kind: Kind::Aircraft,
            enabled: true,
            values: Vec::new(),
            tol_hz: 5000.0,
        }
    }
}

impl Default for Channels {
    fn default() -> Self {
        Channels {
            notify: true,
            ntfy: false,
            ntfy_server: "https://ntfy.sh".into(),
            ntfy_topic: String::new(),
            ntfy_token: String::new(),
            telegram: false,
            telegram_token: String::new(),
            telegram_chat: String::new(),
            webhook: false,
            webhook_url: String::new(),
            webhook_token: String::new(),
        }
    }
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            enabled: true,
            ch: Channels::default(),
            max_per_hour: 30,
            cooldown_s: 300.0,
            quiet_on: false,
            quiet_start_min: 22 * 60,
            quiet_end_min: 7 * 60,
            tz_offset_s: 0,
        }
    }
}

/// Call signs, hex addresses and names without case, spaces and dashes.
pub fn norm_id(s: &str) -> String {
    s.chars()
        .filter(|c| !matches!(c, ' ' | '-' | '_'))
        .flat_map(char::to_uppercase)
        .collect()
}

fn id_eq(want: &str, prefix: bool, have: &str) -> bool {
    if prefix {
        have.starts_with(want)
    } else {
        have == want
    }
}

/// A frequency entry as a range, Hz.
pub fn freq_range(e: &str, tol: f64) -> Option<(f64, f64)> {
    let mut s = e.trim().to_lowercase();
    let mut mult = 1e6;
    for (u, m) in [("ghz", 1e9), ("mhz", 1e6), ("khz", 1e3), ("hz", 1.0)] {
        if let Some(x) = s.strip_suffix(u) {
            mult = m;
            s = x.trim().to_owned();
            break;
        }
    }
    let num = |t: &str| {
        t.trim()
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite() && *v > 0.0)
    };
    match s.get(1..).and_then(|r| r.find('-')).map(|d| d + 1) {
        Some(d) => {
            let (a, b) = (num(&s[..d])?, num(&s[d + 1..])?);
            Some((a.min(b) * mult, a.max(b) * mult))
        }
        None => {
            let a = num(&s)?;
            Some((a * mult - tol, a * mult + tol))
        }
    }
}

fn field(ev: &Event, k: &str) -> String {
    let v = ev.get(k);
    if v.is_null() { String::new() } else { v.text() }
}

pub(super) fn first_of(ev: &Event, keys: &[&str]) -> String {
    keys.iter()
        .map(|k| field(ev, k))
        .find(|v| !v.is_empty())
        .unwrap_or_default()
}

/// The words of `hay` hold `w` (as a whole word, or a word start when
/// `prefix`).
fn word_in(hay: &str, w: &str, prefix: bool) -> bool {
    if w.is_empty() {
        return false;
    }
    let is_word = |c: char| c.is_alphanumeric();
    let mut from = 0;
    while let Some(p) = hay[from..].find(w) {
        let a = from + p;
        let b = a + w.len();
        let before = hay[..a].chars().next_back().is_none_or(|c| !is_word(c));
        let after = prefix || hay[b..].chars().next().is_none_or(|c| !is_word(c));
        if before && after {
            return true;
        }
        from = a + w.chars().next().map_or(1, char::len_utf8);
    }
    false
}

/// Does the list match the event? Returns (entry, who).
pub fn match_list(l: &List, ev: &Event) -> Option<(String, String)> {
    if l.values.is_empty() {
        return None;
    }
    let keys: &[&str] = match l.kind {
        Kind::Aircraft => &["hex", "icao", "callsign", "flight", "tail", "registration"],
        Kind::Ship => &["mmsi", "name", "callsign", "from_mmsi", "to_mmsi"],
        Kind::Aprs => &["from", "to", "source", "callsign"],
        Kind::Frequency => {
            if !(ev.freq_hz > 0.0) {
                return None;
            }
            return l.values.iter().find_map(|e| {
                let (lo, hi) = freq_range(e, l.tol_hz)?;
                (ev.freq_hz >= lo && ev.freq_hz <= hi).then(|| (e.trim().to_owned(), String::new()))
            });
        }
        Kind::Words => {
            let hay: String = [
                "text",
                "info",
                "summary",
                "destination",
                "name",
                "callsign",
                "message",
            ]
            .iter()
            .map(|k| field(ev, k).to_lowercase())
            .filter(|v| !v.is_empty())
            .collect::<Vec<_>>()
            .join("\n");
            if hay.is_empty() {
                return None;
            }
            return l.values.iter().find_map(|e| {
                let w = e.trim();
                let (body, pre) = match w.strip_suffix('*') {
                    Some(b) => (b, true),
                    None => (w, false),
                };
                word_in(&hay, &body.to_lowercase(), pre).then(|| {
                    (
                        w.to_owned(),
                        first_of(
                            ev,
                            &[
                                "tail", "hex", "icao", "mmsi", "from", "src", "serial", "id",
                                "address",
                            ],
                        ),
                    )
                })
            });
        }
    };
    let cand: Vec<String> = keys
        .iter()
        .map(|k| field(ev, k))
        .filter(|v| !v.is_empty())
        .collect();
    // a plane-alert list is long (thousands of addresses), sorted and in
    // upper case: a binary search for each candidate
    if super::is_plane_alert_list(l) {
        return cand.iter().find_map(|c| {
            l.values
                .binary_search(&norm_id(c))
                .ok()
                .map(|i| (l.values[i].clone(), c.clone()))
        });
    }
    for raw in &l.values {
        let e = raw.trim();
        if e.is_empty() {
            continue;
        }
        let (body, pre) = match e.strip_suffix('*') {
            Some(b) => (b, true),
            None => (e, false),
        };
        for c in &cand {
            let hit = if l.kind == Kind::Aprs {
                let want = body.to_uppercase();
                let have = c.trim().to_uppercase();
                let has_ssid = want.contains('-');
                let base = have.split('-').next().unwrap_or("");
                id_eq(&want, pre, if has_ssid { &have } else { base })
                    || (!has_ssid && id_eq(&want, pre, &have))
            } else {
                id_eq(&norm_id(body), pre, &norm_id(c))
            };
            if hit {
                return Some((e.to_owned(), c.clone()));
            }
        }
    }
    None
}

pub fn in_quiet_hours(s: &Settings, t: f64) -> bool {
    if !s.quiet_on || s.quiet_start_min == s.quiet_end_min {
        return false;
    }
    let sec = (t.floor() as i64 + i64::from(s.tz_offset_s)).rem_euclid(86_400);
    let m = (sec / 60) as u32;
    if s.quiet_start_min < s.quiet_end_min {
        m >= s.quiet_start_min && m < s.quiet_end_min
    } else {
        m >= s.quiet_start_min || m < s.quiet_end_min
    }
}

pub(super) fn chars_ok(s: &str, extra: &str, max: usize) -> bool {
    !s.is_empty()
        && s.len() <= max
        && s.chars()
            .all(|c| c.is_ascii_alphanumeric() || extra.contains(c))
}

pub(super) fn token_ok(s: &str) -> bool {
    !s.is_empty() && s.len() <= 300 && s.bytes().all(|c| c.is_ascii_graphic())
}

pub(super) fn url_ok(u: &str) -> bool {
    (u.starts_with("https://") || u.starts_with("http://"))
        && u.len() > 10
        && u.bytes().all(|c| c.is_ascii_graphic())
}

pub(super) fn ascii_line(s: &str, max: usize) -> String {
    s.chars()
        .map(|c| {
            if c.is_ascii_graphic() || c == ' ' {
                c
            } else {
                '?'
            }
        })
        .take(max)
        .collect()
}
