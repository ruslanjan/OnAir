// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NAVTEX "warnings in force" (port of
//! `dect2/marine/marine_navtex_force.h`): the set of warnings that each
//! station has out now, kept from the messages that this receiver decoded.
//! A warning leaves the set when
//!  - another message cancels it ("CANCEL NAV WARN 123/24", "CANCEL EA42"),
//!  - its own text says "CANCEL THIS MSG 241800 UTC NOV 24" and that time
//!    has passed,
//!  - the station sends a list of the warnings in force that does not name
//!    it,
//!  - it is older than the assumed lifetime of its subject (B 24 h, D 72 h,
//!    others 60 days).
//!
//! A repeat of the same message only updates the time. Damaged references
//! ('*') are not used. Kept between runs (`save` / `load`). Pure logic, no
//! clock: times are Unix seconds (UTC).

use super::navtex_parse::{cancel_refs, in_force_list, own_refs, self_expiry, similar, title_of};
pub use super::navtex_parse::is_warning;
use std::collections::BTreeMap;
use std::fmt::Write as _;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct NavtexWarning {
    pub station: char,
    pub subject: char,
    /// "EA42".
    pub header: String,
    /// "123/24", "WZ1093", "EA42".
    pub refs: Vec<String>,
    /// The first line that says something.
    pub title: String,
    pub text: String,
    pub first_rx: i64,
    pub last_rx: i64,
    /// From "CANCEL THIS MSG".
    pub expires: Option<i64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavtexChangeKind {
    New,
    Replaced,
    Cancelled,
    Expired,
    /// Not in the in-force list of the station.
    Dropped,
    /// Older than the assumed lifetime.
    Aged,
}

#[derive(Debug, Clone, PartialEq)]
pub struct NavtexChange {
    pub kind: NavtexChangeKind,
    pub w: NavtexWarning,
    /// The header that cancelled it.
    pub by: String,
    pub t: i64,
}

/// The most warnings kept for one station.
const MAX_PER_STATION: usize = 500;
/// The longest text kept.
const MAX_TEXT: usize = 8000;

pub struct NavtexInForce {
    pub life_met_sec: i64,
    pub life_sar_sec: i64,
    pub life_other_sec: i64,
    st: BTreeMap<char, Vec<NavtexWarning>>,
}

impl Default for NavtexInForce {
    fn default() -> Self {
        NavtexInForce { life_met_sec: 24 * 3600, life_sar_sec: 72 * 3600, life_other_sec: 60 * 86400, st: BTreeMap::new() }
    }
}

fn numbered(header: &str) -> bool {
    header.len() == 4 && header.is_ascii() && &header[2..] != "00"
}

fn warning(station: char, subject: char, header: &str, text: &str, upper: &str, rx: i64) -> NavtexWarning {
    let mut refs = own_refs(upper);
    if numbered(header) {
        refs.push(header.to_string());
    }
    NavtexWarning {
        station,
        subject,
        header: header.to_string(),
        refs,
        title: title_of(text),
        text: text.to_string(),
        first_rx: rx,
        last_rx: rx,
        expires: self_expiry(upper, rx),
    }
}

impl NavtexInForce {
    /// One decoded message (station B1, subject B2, header "B1B2B3B4").
    /// Changes are appended to `out`.
    pub fn add(&mut self, station: char, subject: char, header: &str, text_in: &str, rx: i64, out: &mut Vec<NavtexChange>) {
        if !station.is_ascii_uppercase() {
            return;
        }
        let text_in: String = text_in.chars().take(MAX_TEXT).collect();
        let text = text_in.to_ascii_uppercase();
        // 1. cancellations of other warnings
        let cancels = cancel_refs(&text);
        if !cancels.is_empty() {
            self.st.entry(station).or_default().retain(|w| {
                let hit = w.header != header && w.refs.iter().any(|r| cancels.contains(r));
                if hit {
                    out.push(NavtexChange { kind: NavtexChangeKind::Cancelled, w: w.clone(), by: header.to_string(), t: rx });
                }
                !hit
            });
        }
        // 2. an in-force list (the list itself is no warning)
        if text.contains("IN FORCE") && self.apply_in_force(station, &text, rx, out) {
            return;
        }
        if !is_warning(subject) || header.contains('*') {
            return;
        }
        // 3. the warning itself
        let w = warning(station, subject, header, &text_in, &text, rx);
        let set = self.st.entry(station).or_default();
        if numbered(header)
            && let Some(x) = set.iter_mut().find(|x| x.header == header)
        {
            if x.text == text_in || similar(&x.text, &text_in) {
                x.last_rx = rx; // a repeat
                return;
            }
            out.push(NavtexChange { kind: NavtexChangeKind::Replaced, w: x.clone(), by: header.to_string(), t: rx });
            *x = w.clone();
            out.push(NavtexChange { kind: NavtexChangeKind::New, w, by: String::new(), t: rx });
            return;
        }
        if w.expires.is_some_and(|e| e <= rx) {
            return; // heard after its own end
        }
        if set.len() >= MAX_PER_STATION {
            set.remove(0);
        }
        set.push(w.clone());
        out.push(NavtexChange { kind: NavtexChangeKind::New, w, by: String::new(), t: rx });
    }

    /// The expiry times and the assumed lifetimes.
    pub fn tick(&mut self, now: i64, out: &mut Vec<NavtexChange>) {
        let (met, sar, other) = (self.life_met_sec, self.life_sar_sec, self.life_other_sec);
        for set in self.st.values_mut() {
            set.retain(|w| {
                let life = match w.subject {
                    'B' => met,
                    'D' => sar,
                    _ => other,
                };
                let kind = match w.expires {
                    Some(e) if now >= e => NavtexChangeKind::Expired,
                    None if now - w.last_rx > life => NavtexChangeKind::Aged,
                    _ => return true,
                };
                out.push(NavtexChange { kind, w: w.clone(), by: String::new(), t: now });
                false
            });
        }
    }

    pub fn in_force(&self, station: char) -> &[NavtexWarning] {
        self.st.get(&station).map_or(&[], Vec::as_slice)
    }

    /// The stations that have a warning in force.
    pub fn stations(&self) -> Vec<char> {
        self.st.iter().filter(|x| !x.1.is_empty()).map(|x| *x.0).collect()
    }

    pub fn total(&self) -> usize {
        self.st.values().map(Vec::len).sum()
    }

    pub fn save(&self) -> String {
        let mut o = String::from("navtexforce 1\n");
        for w in self.st.values().flatten() {
            let t = w.text.replace(['\t', '\r'], " ").replace('\n', "\x1f");
            let _ = writeln!(
                o,
                "W\t{}\t{}{}\t{}\t{}\t{}\t{t}",
                w.header,
                w.station,
                w.subject,
                w.first_rx,
                w.last_rx,
                w.expires.unwrap_or(0)
            );
        }
        o
    }

    /// Read what `save` wrote. False when the text is not that format.
    pub fn load(&mut self, text: &str) -> bool {
        let mut lines = text.lines();
        if !lines.next().is_some_and(|l| l.starts_with("navtexforce 1")) {
            return false;
        }
        for l in lines.take(26 * MAX_PER_STATION) {
            let f: Vec<&str> = l.split('\t').collect();
            let mut ss = f.get(2).copied().unwrap_or("").chars();
            let (Some(station), Some(subject), None) = (ss.next(), ss.next(), ss.next()) else { continue };
            if f.len() < 7 || f[0] != "W" || !station.is_ascii_uppercase() {
                continue;
            }
            let n = |i: usize| f[i].parse::<i64>().unwrap_or(0);
            let body: String = f[6].replace('\x1f', "\n").chars().take(MAX_TEXT).collect();
            let mut w = warning(station, subject, f[1], &body, &body.to_ascii_uppercase(), n(3));
            w.last_rx = n(4);
            w.expires = Some(n(5)).filter(|e| *e != 0);
            let set = self.st.entry(station).or_default();
            if set.len() < MAX_PER_STATION {
                set.push(w);
            }
        }
        true
    }

    /// "... IN FORCE ..." lists: warnings of this station whose references
    /// use a listed year but are not named leave the set.
    fn apply_in_force(&mut self, station: char, text: &str, rx: i64, out: &mut Vec<NavtexChange>) -> bool {
        let (named, years) = in_force_list(text);
        if named.is_empty() {
            return false;
        }
        self.st.entry(station).or_default().retain(|w| {
            let year_listed = w.refs.iter().any(|r| r.split_once('/').is_some_and(|x| years.contains(x.1)));
            let in_list = w.refs.iter().any(|r| r.contains('/') && named.contains(r));
            let drop = year_listed && !in_list && w.last_rx < rx;
            if drop {
                out.push(NavtexChange { kind: NavtexChangeKind::Dropped, w: w.clone(), by: String::new(), t: rx });
            }
            !drop
        });
        true
    }
}
