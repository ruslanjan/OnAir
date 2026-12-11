// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The talkgroup heatmap (port of `TalkgroupHeatmap` of
//! `voice_activity.h`): weekday x hour airtime per talkgroup, decayed over
//! weeks; the next busy hour; "busier than usual now". Per talkgroup, never
//! per radio.

use super::Insight;
use std::collections::{BTreeMap, BTreeSet};

/// "TG 1234/slot1" gives "TG 1234"; group keys of other systems stay as
/// they are; a private call or a radio id gives "".
pub fn talkgroup_of(key: &str) -> String {
    let u = key.to_ascii_uppercase();
    if ["PRIVATE", "UNIT", "RADIO", "INDIVIDUAL", "ISSI"]
        .iter()
        .any(|w| u.contains(w))
    {
        return String::new();
    }
    let k = match u.find("/SLOT") {
        Some(s) => &key[..s],
        None => key,
    };
    if u.starts_with("TG")
        || ["GROUP", "GSSI", "CHANNEL", "REFLECTOR", "ROOM", "CH "]
            .iter()
            .any(|w| u.contains(w))
    {
        k.to_string()
    } else {
        String::new()
    }
}

/// Unix seconds to the slot of the week (weekday 0 Monday .. 6 Sunday, x 24
/// plus the hour), with the offset of the user from UTC.
pub fn week_hour(t: f64, tz: i32) -> usize {
    let lt = t + f64::from(tz);
    let day = (lt / 86400.0).floor() as i64;
    let wd = ((day + 3) % 7 + 7) % 7; // 1970-01-01 was a Thursday
    let hr = ((lt % 86400.0 + 86400.0) % 86400.0 / 3600.0).floor() as i64;
    (wd * 24 + hr.clamp(0, 23)) as usize
}

pub fn weekday_name(wd: usize) -> &'static str {
    ["Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"][wd % 7]
}

const SLOTS: usize = 7 * 24;

/// The limits of the heatmap.
#[derive(Debug, Clone, Copy)]
pub struct HeatLimits {
    pub half_life_weeks: f64,
    pub busy_factor: f64,
    pub busy_min_sec: f64,
    pub min_exposure: f64,
}

impl Default for HeatLimits {
    fn default() -> Self {
        HeatLimits {
            half_life_weeks: 4.0,
            busy_factor: 3.0,
            busy_min_sec: 120.0,
            min_exposure: 2.0,
        }
    }
}

struct Tg {
    air: [f64; SLOTS],
    cur_hour: i64,
    cur_air: f64,
    said_this_hour: bool,
    calls: u32,
}

impl Default for Tg {
    fn default() -> Self {
        Tg {
            air: [0.0; SLOTS],
            cur_hour: -1,
            cur_air: 0.0,
            said_this_hour: false,
            calls: 0,
        }
    }
}

/// Weekday x hour airtime per talkgroup.
pub struct TalkgroupHeatmap {
    pub limits: HeatLimits,
    tz: i32,
    week: i64,
    exposure: [f64; SLOTS],
    heard_hours: BTreeSet<i64>,
    tg: BTreeMap<String, Tg>,
}

impl Default for TalkgroupHeatmap {
    fn default() -> Self {
        Self::new(0)
    }
}

const MAX_TG: usize = 5000;

impl TalkgroupHeatmap {
    pub const SLOTS: usize = SLOTS;

    pub fn new(tz: i32) -> Self {
        TalkgroupHeatmap {
            limits: HeatLimits::default(),
            tz,
            week: 0,
            exposure: [0.0; SLOTS],
            heard_hours: BTreeSet::new(),
            tg: BTreeMap::new(),
        }
    }

    pub fn set_tz_offset(&mut self, sec: i32) {
        self.tz = sec;
    }

    fn hour_index(&self, t: f64) -> i64 {
        ((t + f64::from(self.tz)) / 3600.0).floor() as i64
    }

    /// A call that ran from `start` for `dur` seconds; the airtime is split
    /// over the hours that it spans.
    pub fn add_call(&mut self, start: f64, dur: f64, tg: &str, out: Option<&mut Vec<Insight>>) {
        if tg.is_empty() || !(dur >= 0.0) || !start.is_finite() || dur > 86400.0 {
            return;
        }
        if self.tg.len() >= MAX_TG && !self.tg.contains_key(tg) {
            return;
        }
        self.decay_to(start + dur);
        self.mark_heard(start, start + dur);
        let tz = self.tz;
        let end = start + dur.max(0.5);
        let mut t = start;
        let h = self.tg.entry(tg.to_string()).or_default();
        while t < end {
            let hour_end = (((t + f64::from(tz)) / 3600.0).floor() + 1.0) * 3600.0 - f64::from(tz);
            let piece = end.min(hour_end) - t;
            h.air[week_hour(t, tz)] += piece;
            let hi = ((t + f64::from(tz)) / 3600.0).floor() as i64;
            if hi != h.cur_hour {
                h.cur_hour = hi;
                h.cur_air = 0.0;
                h.said_this_hour = false;
            }
            h.cur_air += piece;
            t = end.min(hour_end);
        }
        h.calls += 1;
        if let Some(out) = out {
            self.check_busy(tg, end, out);
        }
    }

    /// The receiver listened during `start` .. `end`.
    pub fn mark_heard(&mut self, start: f64, end: f64) {
        if !(end - start < 86400.0 * 7.0) {
            return;
        }
        let tz = f64::from(self.tz);
        let mut t = ((start + tz) / 3600.0).floor() * 3600.0 - tz;
        while t < end {
            let hi = self.hour_index(t);
            if self.heard_hours.insert(hi) {
                self.exposure[week_hour(t + 1.0, self.tz)] += 1.0;
                if self.heard_hours.len() > 24 * 7 * 60 {
                    self.heard_hours.pop_first();
                }
            }
            t += 3600.0;
        }
    }

    /// The usual airtime of the talkgroup in the hour of the week of `t`
    /// (seconds per hour); None when that hour was hardly listened to.
    pub fn expected(&self, tg: &str, t: f64) -> Option<f64> {
        let s = week_hour(t, self.tz);
        let h = self.tg.get(tg)?;
        (self.exposure[s] >= self.limits.min_exposure).then(|| h.air[s] / self.exposure[s])
    }

    /// The start of the next hour (after `now`) in which this talkgroup is
    /// usually busy.
    pub fn next_busy(&self, tg: &str, now: f64) -> Option<f64> {
        let h = self.tg.get(tg)?;
        let rate = |s: usize| {
            if self.exposure[s] >= 1.0 {
                Some(h.air[s] / self.exposure[s])
            } else {
                None
            }
        };
        let peak = (0..SLOTS).filter_map(rate).fold(0.0, f64::max);
        let lim = (peak * 0.5).max(60.0);
        let tz = f64::from(self.tz);
        let h0 = (((now + tz) / 3600.0).floor() + 1.0) * 3600.0 - tz;
        (0..SLOTS)
            .map(|k| h0 + k as f64 * 3600.0)
            .find(|&t| rate(week_hour(t + 1.0, self.tz)).is_some_and(|r| r >= lim))
    }

    /// The hours of the week, busiest first.
    pub fn busiest(&self, tg: &str, n: usize) -> Vec<(usize, f64)> {
        let Some(h) = self.tg.get(tg) else {
            return Vec::new();
        };
        let mut v: Vec<(usize, f64)> = (0..SLOTS)
            .filter(|&s| self.exposure[s] >= 1.0)
            .map(|s| (s, h.air[s] / self.exposure[s]))
            .collect();
        v.sort_by(|a, b| b.1.total_cmp(&a.1));
        v.truncate(n);
        v
    }

    /// Seconds per hour of the week, normalised by how often each hour was
    /// listened to (the heatmap).
    pub fn grid(&self, tg: &str) -> [f64; SLOTS] {
        let mut g = [0.0; SLOTS];
        if let Some(h) = self.tg.get(tg) {
            for s in 0..SLOTS {
                if self.exposure[s] > 0.0 {
                    g[s] = h.air[s] / self.exposure[s];
                }
            }
        }
        g
    }

    pub fn talkgroups(&self) -> Vec<String> {
        self.tg.keys().cloned().collect()
    }

    pub fn calls(&self, tg: &str) -> u32 {
        self.tg.get(tg).map_or(0, |h| h.calls)
    }

    /// Text kept between sessions: "W week", "E slot value",
    /// "T name|slot|value".
    pub fn save(&self) -> String {
        let mut o = format!("W {}\n", self.week);
        for s in 0..SLOTS {
            if self.exposure[s] > 0.0 {
                o += &format!("E {s} {}\n", self.exposure[s]);
            }
        }
        for (k, h) in &self.tg {
            for s in 0..SLOTS {
                if h.air[s] > 0.0 {
                    o += &format!("T {k}|{s}|{}\n", h.air[s]);
                }
            }
        }
        o
    }

    /// Read the text of [`TalkgroupHeatmap::save`]; bad lines are skipped.
    pub fn load(&mut self, text: &str) {
        for line in text.lines() {
            let Some(rest) = line.get(2..) else { continue };
            match line.as_bytes()[0] {
                b'W' => self.week = rest.trim().parse().unwrap_or(self.week),
                b'E' => {
                    let mut it = rest.split_whitespace();
                    if let (Some(Ok(s)), Some(Ok(v))) = (
                        it.next().map(str::parse::<usize>),
                        it.next().map(str::parse::<f64>),
                    ) && s < SLOTS
                        && v.is_finite()
                    {
                        self.exposure[s] = v.max(0.0);
                    }
                }
                b'T' => {
                    let mut p = rest.rsplitn(3, '|');
                    let (Some(v), Some(s), Some(name)) = (p.next(), p.next(), p.next()) else {
                        continue;
                    };
                    if let (Ok(s), Ok(v)) = (s.parse::<usize>(), v.parse::<f64>())
                        && s < SLOTS
                        && v.is_finite()
                        && (self.tg.len() < MAX_TG || self.tg.contains_key(name))
                    {
                        self.tg.entry(name.to_string()).or_default().air[s] = v.max(0.0);
                    }
                }
                _ => {}
            }
        }
    }

    fn check_busy(&mut self, tg: &str, t: f64, out: &mut Vec<Insight>) {
        let l = self.limits;
        let s = week_hour(t - 1.0, self.tz);
        let exp = self.exposure[s];
        let Some(h) = self.tg.get_mut(tg) else { return };
        if h.said_this_hour || exp < l.min_exposure + 1.0 {
            return;
        }
        let usual = (h.air[s] - h.cur_air).max(0.0) / (exp - 1.0).max(1.0);
        if h.cur_air >= l.busy_min_sec && h.cur_air > l.busy_factor * usual {
            h.said_this_hour = true;
            let text = format!(
                "{tg} busier than usual: {:.0} s of calls this hour (usually {usual:.0} s, {} {:02}:00)",
                h.cur_air,
                weekday_name(s / 24),
                s % 24
            );
            out.push(Insight::new(t, "voice", "voice_busy", 0, tg, text));
        }
    }

    fn decay_to(&mut self, t: f64) {
        let w = ((t + f64::from(self.tz)) / (7.0 * 86400.0)).floor() as i64;
        if self.week == 0 {
            self.week = w;
            return;
        }
        if w <= self.week {
            return;
        }
        let f = 0.5f64.powf((w - self.week) as f64 / self.limits.half_life_weeks);
        self.exposure.iter_mut().for_each(|e| *e *= f);
        for h in self.tg.values_mut() {
            h.air.iter_mut().for_each(|a| *a *= f);
        }
        self.week = w;
    }
}
