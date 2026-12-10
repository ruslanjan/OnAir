// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A claimed score of a contest log. The rules are simple and the same
//! for all contests: one point for each QSO that is not a dupe, times the
//! multipliers. The multipliers come from the exchange: the CQ or ITU zone
//! per band, the state, province or ARRL section once, the WPX prefix once.
//! The contest robot computes the real score from the Cabrillo file.

use super::*;
use std::collections::HashSet;

/// The claimed score.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Score {
    pub qsos: usize,
    pub dupes: usize,
    pub points: u64,
    pub mults: usize,
    pub total: u64,
}

/// The WPX prefix of a call: "LY1ABC" -> "LY1", "2E0XYZ" -> "2E0".
pub fn wpx_prefix(call: &str) -> String {
    let b = base_call(call);
    match b.rfind(|c: char| c.is_ascii_digit()) {
        Some(d) => b[..=d].to_owned(),
        None => format!("{}0", b.chars().take(2).collect::<String>()),
    }
}

/// The multiplier of one QSO, or None when the contest has none.
fn mult_of(d: &ContestDef, q: &ContestQso) -> Option<String> {
    let ex = parse_exchange(d, &q.rcvd).unwrap_or_default();
    let has = |f: ContestField| d.fields.contains(&f);
    if has(F::CqZone) {
        return Some(format!("{}|{}", q.band, ex.get(F::CqZone)));
    }
    if has(F::ItuZone) {
        return Some(format!("{}|{}", q.band, ex.get(F::ItuZone)));
    }
    for f in [F::Section, F::State, F::StateOrSerial] {
        let v = ex.get(f);
        if has(f) && !v.is_empty() && !v.bytes().all(|c| c.is_ascii_digit()) {
            return Some(v);
        }
    }
    if has(F::Serial) && d.id != "serial" {
        return Some(wpx_prefix(&q.call));
    }
    None
}

/// The claimed score of a contest log.
pub fn score(log: &ContestLog) -> Score {
    let d = log.def;
    let mut s = Score::default();
    let mut seen = HashSet::new();
    let mut mults = HashSet::new();
    let mut any_mult = false;
    for q in log.qsos() {
        if !seen.insert((base_call(&q.call), q.band.clone(), q.mode.clone())) {
            s.dupes += 1;
            continue;
        }
        s.qsos += 1;
        s.points += 1;
        if let Some(m) = mult_of(d, q) {
            any_mult = true;
            if !m.ends_with('|') && !m.is_empty() {
                mults.insert(m);
            }
        }
    }
    s.mults = mults.len();
    s.total = if any_mult {
        s.points * s.mults as u64
    } else {
        s.points
    };
    s
}
