// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! APRS network health from the packets this receiver decodes (port of
//! `aprs_health.h`): over-beaconing, long paths, duplicate floods and
//! silent digipeaters. Paths are AX.25 path texts ("LY2X*,WIDE2-1"; the
//! star marks the last digipeater that repeated the packet).

use super::{Insight, distance_km, dur_text, median};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// The limits of the APRS checks.
#[derive(Debug, Clone, Copy)]
pub struct AprsHealthLimits {
    pub fixed_min_sec: f64,
    pub moving_min_sec: f64,
    pub beacons_needed: usize,
    /// Further than this between beacons: moving.
    pub moved_m: f64,
    /// More digipeaters than this for one packet: a flood.
    pub flood_digis: usize,
    pub flood_window_sec: f64,
    /// WIDEn-N above this.
    pub max_hops: u32,
    /// Relays before a digipeater counts as regular.
    pub digi_regular: u32,
    pub digi_silent_min_sec: f64,
}

impl Default for AprsHealthLimits {
    fn default() -> Self {
        AprsHealthLimits {
            fixed_min_sec: 600.0,
            moving_min_sec: 60.0,
            beacons_needed: 6,
            moved_m: 200.0,
            flood_digis: 4,
            flood_window_sec: 30.0,
            max_hops: 2,
            digi_regular: 10,
            digi_silent_min_sec: 1800.0,
        }
    }
}

fn split_path(p: &str) -> Vec<String> {
    p.split(',')
        .filter(|t| !t.is_empty())
        .map(|t| t.trim().to_ascii_uppercase())
        .collect()
}

fn wide_hops(t: &str) -> Option<u32> {
    let t = t.trim_end_matches('*');
    let b = t.as_bytes();
    (t.starts_with("WIDE") && b.len() >= 5 && b[4].is_ascii_digit()).then(|| u32::from(b[4] - b'0'))
}

fn is_alias(t: &str) -> bool {
    let t = t.trim_end_matches('*');
    ["WIDE", "RELAY", "TRACE", "TCPIP", "RFONLY"]
        .iter()
        .any(|p| t.starts_with(p))
        || t == "NOGATE"
}

/// What is wrong with a path; empty when nothing.
pub fn path_problem(path: &str, max_hops: u32) -> String {
    for tok in split_path(path) {
        let t = tok.trim_end_matches('*');
        if t.starts_with("RELAY") {
            return "RELAY (obsolete)".into();
        }
        if t.starts_with("TRACE") {
            return format!("{t} (obsolete)");
        }
        if t == "WIDE" {
            return "WIDE (obsolete)".into();
        }
        if wide_hops(t).is_some_and(|n| n > max_hops) {
            return format!("{t} (more than {max_hops} hops)");
        }
    }
    String::new()
}

/// The call sign digipeaters that did repeat the packet (up to the star).
pub fn used_digis(path: &str) -> Vec<String> {
    let toks = split_path(path);
    let Some(star) = toks.iter().rposition(|t| t.ends_with('*')) else {
        return Vec::new();
    };
    toks[..=star]
        .iter()
        .map(|t| t.trim_end_matches('*'))
        .filter(|t| !is_alias(t))
        .map(String::from)
        .collect()
}

/// One station of the APRS table.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AprsStationHealth {
    pub call: String,
    pub beacons: u32,
    pub median_sec: f64,
    pub moving: bool,
    pub over_beacon: bool,
    pub path_issue: String,
    pub last_time: f64,
}

/// One digipeater of the APRS table.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AprsDigiHealth {
    pub call: String,
    pub relays: u32,
    pub last_time: f64,
    pub median_gap_sec: f64,
    pub silent: bool,
}

#[derive(Default)]
struct Station {
    path_issue: String,
    last: f64,
    last_pos_t: f64,
    pos: Option<(f64, f64)>,
    over: bool,
    beacons: u32,
    gaps: VecDeque<f64>,
    moved: VecDeque<bool>,
}

impl Station {
    fn moving(&self) -> bool {
        let m = self.moved.iter().filter(|&&b| b).count();
        !self.moved.is_empty() && m * 2 > self.moved.len()
    }
}

#[derive(Default)]
struct Digi {
    last: f64,
    relays: u32,
    gaps: VecDeque<f64>,
    silent_said: bool,
}

#[derive(Default)]
struct Flood {
    first: f64,
    via: BTreeSet<String>,
    said: bool,
}

/// The APRS health analyser.
#[derive(Default)]
pub struct AprsHealth {
    pub limits: AprsHealthLimits,
    st: BTreeMap<String, Station>,
    dg: BTreeMap<String, Digi>,
    flood: BTreeMap<String, Flood>,
}

const MAX_STATIONS: usize = 20_000;

fn push_gap(q: &mut VecDeque<f64>, g: f64, max: usize) {
    q.push_back(g);
    if q.len() > max {
        q.pop_front();
    }
}

impl AprsHealth {
    /// One decoded packet; `out` gets what is new (each problem once per
    /// station until it goes away).
    pub fn add(
        &mut self,
        t: f64,
        from: &str,
        path: &str,
        info: &str,
        pos: Option<(f64, f64)>,
        out: &mut Vec<Insight>,
    ) {
        let call = from.trim().to_ascii_uppercase();
        if call.is_empty() || (self.st.len() >= MAX_STATIONS && !self.st.contains_key(&call)) {
            return;
        }
        let l = self.limits;
        let mk = |kind: &str, sev: u8, text: String, p: Option<(f64, f64)>| {
            let mut i = Insight::new(t, "ham", kind, sev, &call, text);
            i.position = p;
            i
        };
        let s = self.st.entry(call.clone()).or_default();
        s.last = t;
        let pp = path_problem(path, l.max_hops);
        if !pp.is_empty() && s.path_issue.is_empty() {
            out.push(mk("aprs_path", 0, format!("{call} uses {pp}"), pos));
        }
        s.path_issue = pp;
        let digis = used_digis(path);
        for d in &digis {
            if self.dg.len() >= MAX_STATIONS && !self.dg.contains_key(d) {
                break;
            }
            let g = self.dg.entry(d.clone()).or_default();
            if g.last > 0.0 && t > g.last {
                push_gap(&mut g.gaps, t - g.last, 60);
            }
            g.last = t;
            g.relays += 1;
            g.silent_said = false;
        }
        let fl = self.flood.entry(format!("{call}\x1f{info}")).or_default();
        if fl.first == 0.0 || t - fl.first > l.flood_window_sec {
            *fl = Flood {
                first: t,
                ..Flood::default()
            };
        }
        fl.via
            .insert(digis.last().cloned().unwrap_or_else(|| path.to_string()));
        if fl.via.len() > l.flood_digis && !fl.said {
            fl.said = true;
            let text = format!(
                "{call}: one packet through {} digipeaters in {} s",
                fl.via.len(),
                (t - fl.first) as i64
            );
            out.push(mk("aprs_flood", 1, text, pos));
        }
        if self.flood.len() > 4000 {
            self.flood.retain(|_, f| t - f.first <= l.flood_window_sec);
        }
        if let Some((lat, lon)) = pos {
            if let Some((pl, po)) = s.pos {
                let m = distance_km(pl, po, lat, lon) * 1000.0;
                s.moved.push_back(m > l.moved_m);
                if s.moved.len() > 12 {
                    s.moved.pop_front();
                }
                if t > s.last_pos_t {
                    push_gap(&mut s.gaps, t - s.last_pos_t, 12);
                }
            }
            s.pos = Some((lat, lon));
            s.last_pos_t = t;
            s.beacons += 1;
            let was = s.over;
            s.over = over_beacon(&l, s);
            if s.over && !was {
                let mv = s.moving();
                let text = format!(
                    "{call} beacons every {}{} (limit {})",
                    dur_text(median(&s.gaps)),
                    if mv {
                        " while moving"
                    } else {
                        " from a fixed place"
                    },
                    dur_text(if mv {
                        l.moving_min_sec
                    } else {
                        l.fixed_min_sec
                    })
                );
                out.push(mk("aprs_overbeacon", 1, text, pos));
            }
        }
    }

    /// Digipeaters gone quiet; call now and then.
    pub fn tick(&mut self, now: f64, out: &mut Vec<Insight>) {
        let l = self.limits;
        for (call, g) in &mut self.dg {
            if g.relays < l.digi_regular || g.gaps.is_empty() || g.silent_said {
                continue;
            }
            let med = median(&g.gaps);
            if now - g.last > l.digi_silent_min_sec.max(6.0 * med) {
                g.silent_said = true;
                let text = format!(
                    "Digipeater {call} silent for {} (it relayed every {})",
                    dur_text(now - g.last),
                    dur_text(med)
                );
                out.push(Insight::new(now, "ham", "aprs_digi_silent", 1, call, text));
            }
        }
    }

    pub fn stations(&self) -> Vec<AprsStationHealth> {
        self.st
            .iter()
            .map(|(call, s)| AprsStationHealth {
                call: call.clone(),
                beacons: s.beacons,
                median_sec: median(&s.gaps),
                moving: s.moving(),
                over_beacon: s.over,
                path_issue: s.path_issue.clone(),
                last_time: s.last,
            })
            .collect()
    }

    pub fn digis(&self, now: f64) -> Vec<AprsDigiHealth> {
        let l = self.limits;
        self.dg
            .iter()
            .map(|(call, g)| {
                let med = median(&g.gaps);
                AprsDigiHealth {
                    call: call.clone(),
                    relays: g.relays,
                    last_time: g.last,
                    median_gap_sec: med,
                    silent: g.relays >= l.digi_regular
                        && !g.gaps.is_empty()
                        && now - g.last > l.digi_silent_min_sec.max(6.0 * med),
                }
            })
            .collect()
    }

    pub fn clear(&mut self) {
        self.st.clear();
        self.dg.clear();
        self.flood.clear();
    }
}

fn over_beacon(l: &AprsHealthLimits, s: &Station) -> bool {
    let need = l.beacons_needed.saturating_sub(1);
    if (s.beacons as usize) < l.beacons_needed || s.gaps.len() < need {
        return false;
    }
    // under 5 s apart is one beacon heard twice (a digipeated copy)
    let g: Vec<f64> = s.gaps.iter().copied().filter(|&x| x >= 5.0).collect();
    if g.len() < need {
        return false;
    }
    median(&g)
        < if s.moving() {
            l.moving_min_sec
        } else {
            l.fixed_min_sec
        } * 0.95
}
