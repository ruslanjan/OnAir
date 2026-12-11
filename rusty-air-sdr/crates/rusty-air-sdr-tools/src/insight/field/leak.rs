// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Leak check for the user's own water meter (port of
//! `dect2/wmbus/wmbus_leak.h`), from the volume register that a wireless
//! M-Bus meter sends. Only meters that the user marks as their own are
//! followed. Nothing is cracked.
//!  - night flow: the use between `night_start_h` and `night_end_h` local
//!    time, in litres per hour; the baseline is the median of the nights
//!    before. "leak_night" when the flow of a night is `min_leak_lph` or
//!    more and twice the baseline plus 0.5 L/h.
//!  - continuous flow: a register that never stands still. Two readings
//!    `quiet_sec` or more apart with the same value prove a quiet time.
//!    "leak_continuous" when there was none for `continuous_h` hours.
//!
//! A register that steps back starts the readings again. Pure logic, no
//! clock. Kept between runs (`save` / `load`).

use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;

#[derive(Debug, Clone, PartialEq)]
pub struct LeakFinding {
    pub kind: &'static str,
    pub text: String,
    pub severity: u8,
    pub value: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Reading {
    t: i64,
    v: f64,
}

pub struct WaterLeakCheck {
    pub tz_offset_sec: i64,
    pub night_start_h: i64,
    pub night_end_h: i64,
    pub min_leak_lph: f64,
    pub quiet_sec: i64,
    pub continuous_h: f64,
    pub alarm_h: f64,
    pub max_gap_sec: i64,
    r: VecDeque<Reading>,
    nights: BTreeMap<i64, f64>,
    last_quiet: i64,
    first_utc: i64,
    last_night_done: i64,
    last_cont_alert: i64,
    streak: u32,
    resets: u32,
    last_cont_sev: u8,
}

impl Default for WaterLeakCheck {
    fn default() -> Self {
        WaterLeakCheck {
            tz_offset_sec: 0,
            night_start_h: 1,
            night_end_h: 5,
            min_leak_lph: 1.0,
            quiet_sec: 1800,
            continuous_h: 24.0,
            alarm_h: 72.0,
            max_gap_sec: 7200,
            r: VecDeque::new(),
            nights: BTreeMap::new(),
            last_quiet: 0,
            first_utc: 0,
            last_night_done: 0,
            last_cont_alert: 0,
            streak: 0,
            resets: 0,
            last_cont_sev: 0,
        }
    }
}

/// The register in litres from a number and its unit ("m3", "l").
pub fn litres_from(number: f64, unit: &str) -> Option<f64> {
    match unit.trim() {
        "m3" | "m^3" | "m\u{b3}" => Some(number * 1000.0),
        "l" | "L" => Some(number),
        _ => None,
    }
}

impl WaterLeakCheck {
    /// A reading of the cumulative register in litres.
    pub fn add(&mut self, utc: i64, litres: f64, out: &mut Vec<LeakFinding>) {
        if !litres.is_finite() || litres < 0.0 || self.r.back().is_some_and(|b| utc <= b.t) {
            return;
        }
        if self.r.back().is_some_and(|b| litres < b.v - 1e-6) {
            self.r.clear();
            self.resets += 1;
        }
        // keep a reading when it changed or 5 minutes passed; the last of a run of equal values is kept up to date (it ends a quiet time)
        let n = self.r.len();
        if n >= 2 && self.r[n - 1].v == litres && self.r[n - 2].v == litres && utc - self.r[n - 2].t < 300 {
            self.r[n - 1].t = utc;
        } else {
            self.r.push_back(Reading { t: utc, v: litres });
        }
        while self.r.front().is_some_and(|f| utc - f.t > 9 * 86400) {
            self.r.pop_front();
        }
        // a quiet time that ends now
        for x in self.r.iter().rev() {
            if x.v != litres {
                break;
            }
            if utc - x.t >= self.quiet_sec {
                self.last_quiet = utc;
                break;
            }
        }
        if self.first_utc == 0 {
            self.first_utc = utc;
        }
        self.check(utc, out);
    }

    /// About once a minute: the night that just ended and the
    /// continuous-flow test.
    pub fn tick(&mut self, now: i64, out: &mut Vec<LeakFinding>) {
        self.check(now, out);
    }

    pub fn hours_since_quiet(&self, now: i64) -> f64 {
        let from = if self.last_quiet != 0 { self.last_quiet } else { self.first_utc };
        if from != 0 { (now - from) as f64 / 3600.0 } else { 0.0 }
    }

    /// Readings at least each `max_gap_sec` in [from, to].
    pub fn coverage_ok(&self, from: i64, to: i64) -> bool {
        let (mut prev, mut any) = (from, false);
        for x in self.r.iter().filter(|x| x.t >= from) {
            if x.t > to {
                break;
            }
            if x.t - prev > self.max_gap_sec {
                return false;
            }
            prev = x.t;
            any = true;
        }
        any && to - prev <= self.max_gap_sec
    }

    /// Night flows: the local day number of the morning -> L/h.
    pub fn nights(&self) -> &BTreeMap<i64, f64> {
        &self.nights
    }

    /// The median of the night flows of the 14 days before; `None` with
    /// less than 3 nights.
    pub fn baseline_lph(&self, before_day: i64) -> Option<f64> {
        let mut v: Vec<f64> = self.nights.range(before_day - 14..before_day).map(|x| *x.1).collect();
        if v.len() < 3 {
            return None;
        }
        v.sort_by(f64::total_cmp);
        Some(v[v.len() / 2])
    }

    pub fn resets(&self) -> u32 {
        self.resets
    }
    pub fn readings(&self) -> usize {
        self.r.len()
    }
    pub fn last_litres(&self) -> f64 {
        self.r.back().map_or(0.0, |x| x.v)
    }

    pub fn save(&self) -> String {
        let mut o = String::from("waterleak 1\n");
        for x in &self.r {
            let _ = writeln!(o, "R {} {}", x.t, x.v);
        }
        for (d, f) in &self.nights {
            let _ = writeln!(o, "N {d} {f}");
        }
        let _ = writeln!(o, "Q {} {} {} {}", self.last_quiet, self.first_utc, self.streak, self.last_night_done);
        o
    }

    /// Read what `save` wrote. False when the text is not that format.
    pub fn load(&mut self, text: &str) -> bool {
        let mut lines = text.lines();
        if !lines.next().is_some_and(|l| l.starts_with("waterleak 1")) {
            return false;
        }
        for l in lines.take(100_000) {
            let w: Vec<&str> = l.split_whitespace().collect();
            let int = |i: usize| w.get(i).and_then(|x| x.parse::<i64>().ok());
            let num = |i: usize| w.get(i).and_then(|x| x.parse::<f64>().ok()).filter(|x| x.is_finite());
            match w.first().copied() {
                Some("R") => {
                    if let (Some(t), Some(v)) = (int(1), num(2)) {
                        self.r.push_back(Reading { t, v });
                    }
                }
                Some("N") => {
                    if let (Some(d), Some(f)) = (int(1), num(2)) {
                        self.nights.insert(d, f);
                    }
                }
                Some("Q") => {
                    self.last_quiet = int(1).unwrap_or(0);
                    self.first_utc = int(2).unwrap_or(0);
                    self.streak = int(3).and_then(|x| u32::try_from(x).ok()).unwrap_or(0);
                    self.last_night_done = int(4).unwrap_or(0);
                }
                _ => {}
            }
        }
        true
    }

    fn day_of(&self, utc: i64) -> i64 {
        (utc + self.tz_offset_sec).div_euclid(86400)
    }

    fn night(&mut self, d: i64, ns: i64, ne: i64, now: i64, out: &mut Vec<LeakFinding>) {
        let a = self.r.iter().find(|x| (ns - 1800..=ns + 1800).contains(&x.t)).copied();
        let b = self.r.iter().rev().find(|x| (ne - 1800..=ne + 1800).contains(&x.t) && x.t <= now).copied();
        let (Some(a), Some(b)) = (a, b) else { return };
        if b.t - a.t < 2 * 3600 || !self.coverage_ok(a.t, b.t) {
            return;
        }
        let lph = (b.v - a.v) / ((b.t - a.t) as f64 / 3600.0);
        let base = self.baseline_lph(d);
        self.nights.insert(d, lph);
        while self.nights.len() > 60 {
            self.nights.pop_first();
        }
        let limit = self.min_leak_lph.max(base.map_or(self.min_leak_lph, |x| 2.0 * x + 0.5));
        if lph < limit {
            self.streak = 0;
            return;
        }
        self.streak += 1;
        let again = if self.streak >= 2 { ", second night in a row: possible leak" } else { "" };
        let usual = base.map_or(String::new(), |x| format!(" (usual {x:.1} L/h)"));
        out.push(LeakFinding {
            kind: "leak_night",
            text: format!(
                "Water at night: {lph:.1} L/h between {:02}:00 and {:02}:00{usual}{again}",
                self.night_start_h, self.night_end_h
            ),
            severity: u8::from(self.streak >= 2),
            value: lph,
        });
    }

    fn check(&mut self, now: i64, out: &mut Vec<LeakFinding>) {
        // the night of today (local), when it is over
        let d = self.day_of(now);
        let ns = d * 86400 + self.night_start_h * 3600 - self.tz_offset_sec;
        let ne = d * 86400 + self.night_end_h * 3600 - self.tz_offset_sec;
        if now >= ne && self.last_night_done < d {
            self.last_night_done = d;
            self.night(d, ns, ne, now, out);
        }
        // continuous flow
        let h = self.hours_since_quiet(now);
        let from = if self.last_quiet != 0 { self.last_quiet } else { self.first_utc };
        if h >= self.continuous_h && from != 0 && self.coverage_ok(from, now) {
            let sev = if h >= self.alarm_h { 2 } else { 1 };
            if sev > self.last_cont_sev || now - self.last_cont_alert >= 86400 {
                self.last_cont_sev = sev;
                self.last_cont_alert = now;
                out.push(LeakFinding {
                    kind: "leak_continuous",
                    text: format!("Water flowing without a pause for {h:.0} h: a running toilet, a dripping tap or a leak?"),
                    severity: sev,
                    value: h,
                });
            }
        } else if h < self.continuous_h {
            self.last_cont_sev = 0;
        }
    }
}
