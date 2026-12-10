// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What the Hunt tab shows, as plain data (port of C++
//! `app/scan/hunt_vm.h` and the choices of `fastscan/hunt_ui.h`): the
//! Found list with its filters and sort, the Catch card for each state of
//! the hunt with the hang countdown, the "Look for" choices and the ranges
//! typed by the user.

use crate::lists::ListItem;
use serde::{Deserialize, Serialize};

/// One row of the Found list.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Row {
    pub freq_hz: f64,
    /// Empty: not proven yet.
    pub mode: String,
    /// Why it counts (a decode, a receiver lock), or the numbers of an
    /// unknown row.
    pub proof: String,
    pub hits: u32,
    /// Clock of the last time it was heard.
    pub last_s: f64,
    pub proven: bool,
    pub locked: bool,
    /// Priority (the star).
    pub star: bool,
    pub tag: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Filter {
    #[default]
    All,
    Proven,
    Unknown,
    LockedOut,
}

impl Filter {
    pub const ALL: [Filter; 4] = [Filter::All, Filter::Proven, Filter::Unknown, Filter::LockedOut];
    pub fn name(self) -> &'static str {
        match self {
            Filter::All => "All",
            Filter::Proven => "Proven",
            Filter::Unknown => "Unknown",
            Filter::LockedOut => "Locked out",
        }
    }
    pub fn matches(self, r: &Row) -> bool {
        match self {
            Filter::All => true,
            Filter::Proven => r.proven && !r.locked,
            Filter::Unknown => !r.proven && !r.locked,
            Filter::LockedOut => r.locked,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Sort {
    #[default]
    LastHeard,
    Frequency,
    Hits,
}

impl Sort {
    pub const ALL: [Sort; 3] = [Sort::LastHeard, Sort::Frequency, Sort::Hits];
    pub fn name(self) -> &'static str {
        match self {
            Sort::LastHeard => "Last heard",
            Sort::Frequency => "Frequency",
            Sort::Hits => "Hits",
        }
    }
}

pub fn count(v: &[Row], f: Filter) -> usize {
    v.iter().filter(|r| f.matches(r)).count()
}

/// The indices of the rows to show, in order: stars first, then the sort
/// (ties by frequency).
pub fn visible(v: &[Row], f: Filter, s: Sort) -> Vec<usize> {
    let mut ix: Vec<usize> = (0..v.len()).filter(|&i| f.matches(&v[i])).collect();
    ix.sort_by(|&a, &b| {
        let (x, y) = (&v[a], &v[b]);
        y.star
            .cmp(&x.star)
            .then_with(|| match s {
                Sort::Frequency => std::cmp::Ordering::Equal,
                Sort::Hits => y.hits.cmp(&x.hits),
                Sort::LastHeard => y.last_s.total_cmp(&x.last_s),
            })
            .then_with(|| x.freq_hz.total_cmp(&y.freq_hz))
    });
    ix
}

/// "now", "12 s", "1 min", "2 h".
pub fn last_text(ago_s: f64) -> String {
    if !(ago_s >= 2.0) {
        "now".into()
    } else if ago_s < 60.0 {
        format!("{} s", ago_s as i64)
    } else if ago_s < 3600.0 {
        format!("{} min", (ago_s / 60.0) as i64)
    } else {
        format!("{} h", (ago_s / 3600.0) as i64)
    }
}

/// Rows closer than this are one frequency.
const SAME_HZ: f64 = 4000.0;
/// Most rows kept (the oldest unstarred row goes).
pub const MAX_ROWS: usize = 2000;

/// Everything the hunt heard: one row per frequency.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct FoundBook {
    rows: Vec<Row>,
}

impl FoundBook {
    /// A hit: proven when `mode` is not empty (a decode or a lock).
    pub fn seen(&mut self, freq_hz: f64, mode: &str, proof: &str, now: f64) -> &mut Row {
        let i = match self.rows.iter().position(|r| (r.freq_hz - freq_hz).abs() < SAME_HZ) {
            Some(i) => i,
            None => {
                if self.rows.len() >= MAX_ROWS
                    && let Some(old) = (0..self.rows.len()).filter(|&i| !self.rows[i].star).min_by(|&a, &b| self.rows[a].last_s.total_cmp(&self.rows[b].last_s))
                {
                    self.rows.remove(old);
                }
                self.rows.push(Row { freq_hz, ..Row::default() });
                self.rows.len() - 1
            }
        };
        let r = &mut self.rows[i];
        r.hits += 1;
        r.last_s = now;
        if !mode.is_empty() {
            r.mode = mode.to_owned();
            r.proven = true;
        }
        if !proof.is_empty() {
            r.proof = proof.to_owned();
        }
        r
    }
    pub fn find(&self, freq_hz: f64) -> Option<&Row> {
        self.rows.iter().find(|r| (r.freq_hz - freq_hz).abs() < SAME_HZ)
    }
    pub fn find_mut(&mut self, freq_hz: f64) -> Option<&mut Row> {
        self.rows.iter_mut().find(|r| (r.freq_hz - freq_hz).abs() < SAME_HZ)
    }
    pub fn rows(&self) -> &[Row] {
        &self.rows
    }
    pub fn clear(&mut self) {
        self.rows.clear();
    }
}

/// The state of the Catch card.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CatchKind {
    Idle,
    Scanning,
    Caught,
    Holding,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatchCard {
    pub kind: CatchKind,
    pub word: &'static str,
    /// Frequency, mode, proof and level are filled in.
    pub show_signal: bool,
    pub hang_left_s: f64,
    /// 1 full .. 0 empty.
    pub ring: f64,
}

/// The card: `open` = the squelch is open now, `in_hang` = the signal went
/// and the hang runs (it ends at `hang_end`), `held` = the user pressed Hold.
pub fn catch_card(running: bool, open: bool, in_hang: bool, held: bool, now: f64, hang_end: f64, hang_s: f64) -> CatchCard {
    let mut c = CatchCard { kind: CatchKind::Idle, word: "Idle", show_signal: false, hang_left_s: 0.0, ring: 0.0 };
    if !running {
        return c;
    }
    if !open && !held {
        c.kind = CatchKind::Scanning;
        c.word = "Scanning";
        return c;
    }
    c.show_signal = true;
    if held {
        c.kind = CatchKind::Holding;
        c.word = "Holding";
        c.ring = 1.0;
        c.hang_left_s = hang_s;
    } else if !in_hang {
        c.kind = CatchKind::Caught;
        c.word = "Caught";
        c.ring = 1.0;
        c.hang_left_s = hang_s;
    } else {
        c.kind = CatchKind::Holding;
        c.word = "Holding";
        c.hang_left_s = (hang_end - now).clamp(0.0, hang_s.max(0.0));
        c.ring = if hang_s > 0.0 { c.hang_left_s / hang_s } else { 0.0 };
    }
    c
}

/// "Look for": id and label. `""` = any signal, [`SWEEP_ONLY`] = never stops.
pub const SWEEP_ONLY: &str = "sweep";
pub const LOOK_FOR: &[(&str, &str)] = &[
    ("am", "AM voice"),
    ("nfm", "FM voice"),
    ("wfm", "FM broadcast"),
    (SWEEP_ONLY, "Sweep only (never stops)"),
    ("", "Any signal"),
    ("dmr", "DMR"),
    ("p25", "P25"),
    ("nxdn", "NXDN"),
    ("dpmr", "dPMR"),
    ("tetra", "TETRA"),
    ("m17", "M17"),
    ("ysf", "YSF"),
    ("dstar", "D-STAR"),
    ("pocsag", "POCSAG"),
    ("flex", "FLEX"),
    ("adsb", "ADS-B"),
    ("acars", "ACARS"),
    ("vdl2", "VDL2"),
    ("lora", "LoRa"),
    ("meshtastic", "Meshtastic"),
];

pub fn look_for_label(id: &str) -> &'static str {
    LOOK_FOR.iter().find(|x| x.0 == id).map_or("Any signal", |x| x.1)
}

/// A range typed as "120-150" (MHz) or "121.5" (one channel, 25 kHz).
pub fn parse_range(text: &str) -> Option<(f64, f64)> {
    let t = text.trim();
    if let Some((a, b)) = t.split_once('-') {
        let (a, b) = (a.trim().parse::<f64>().ok()?, b.trim().parse::<f64>().ok()?);
        return (a > 0.0 && b > a && b.is_finite()).then_some((a * 1e6, b * 1e6));
    }
    let a = t.parse::<f64>().ok().filter(|a| *a > 0.0 && a.is_finite())?;
    Some(((a - 0.0125) * 1e6, (a + 0.0125) * 1e6))
}

/// "118 - 137 MHz".
pub fn range_text(lo: f64, hi: f64) -> String {
    let f = |v: f64| {
        let t = format!("{:.4}", v / 1e6);
        t.trim_end_matches('0').trim_end_matches('.').to_owned()
    };
    format!("{} - {} MHz", f(lo), f(hi))
}

/// The list items of the hunt's ranges: each range in steps of `step_hz`
/// in the mode looked for ("" for any signal and sweep only).
pub fn range_items(ranges: &[(f64, f64)], look_for: &str, step_hz: f64) -> Vec<ListItem> {
    let mode = if look_for == SWEEP_ONLY { "" } else { look_for };
    ranges.iter().map(|&(lo, hi)| ListItem::range(lo, hi, step_hz, mode, &range_text(lo, hi))).collect()
}

#[cfg(test)]
#[path = "huntbook_tests.rs"]
mod tests;
