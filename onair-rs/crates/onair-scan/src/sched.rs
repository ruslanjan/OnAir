// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scheduler (C++ `sched/sched.cpp`): when a job is due (once, every N
//! seconds, daily, weekly, cron), how overlapping jobs are resolved, what
//! happens to runs that were missed while the program was closed, the disk
//! guard, the recording file name and the JSON of the jobs and the history.
//!
//! No clocks and no radio in the core: time comes in as UTC seconds and the
//! radio is behind [`Host`], so everything is tested without a receiver.
//! [`SchedRunner`] runs the core on its own thread with the wall clock and
//! sends the tune requests to the panel through a bounded queue.

use crate::util::{civil_from_days, days_from_civil, weekday_from_days};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

// ---------------------------------------------------------------- zones

/// The time zone: an offset east of UTC and an optional daylight-saving rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Zone {
    #[default]
    Utc,
    /// A fixed offset, seconds east of UTC.
    Fixed(i32),
    /// EU summer time: last Sunday of March 01:00 UTC to the last Sunday of
    /// October 01:00 UTC; the value is the standard offset.
    Eu(i32),
    /// US daylight time: second Sunday of March 02:00 standard time to the
    /// first Sunday of November 02:00 daylight time.
    Us(i32),
}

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

// ---------------------------------------------------------------- cron

/// The parsed fields of a cron line.
#[derive(Debug, Clone, PartialEq)]
pub struct CronFields {
    pub min: [bool; 60],
    pub hour: [bool; 24],
    /// 1..=31 (index 0 unused).
    pub dom: [bool; 32],
    /// 1..=12 (index 0 unused).
    pub mon: [bool; 13],
    /// 0 = Sunday (7 is also Sunday).
    pub dow: [bool; 7],
    pub dom_any: bool,
    pub dow_any: bool,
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

// ---------------------------------------------------------------- schedules

/// When a job is due.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
pub enum Schedule {
    /// At this UTC instant.
    Once { at: i64 },
    /// From `at` on, every `every_s` seconds.
    Every { at: i64, every_s: i64 },
    /// Each day at this local time.
    Daily { hour: u32, minute: u32 },
    /// On the weekdays of the mask (bit 0 = Sunday) at this local time.
    Weekly {
        hour: u32,
        minute: u32,
        weekdays: u8,
    },
    /// A cron line, local time.
    Cron { line: String },
    /// A satellite pass (the times come from the host).
    Pass {
        satellite: String,
        min_elevation_deg: f64,
        lead_s: i64,
    },
}

impl Default for Schedule {
    fn default() -> Self {
        Schedule::Daily { hour: 6, minute: 0 }
    }
}

impl Schedule {
    fn fields(&self) -> Option<CronFields> {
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

// ---------------------------------------------------------------- file names

/// The default recording name pattern.
pub const DEFAULT_NAME_PATTERN: &str = "{date}_{time}_{mode}_{freq}";

/// The values of a recording name.
#[derive(Debug, Clone, Default)]
pub struct NameFields {
    pub utc: i64,
    pub zone_offset_s: i32,
    pub mode: String,
    pub job: String,
    pub kind: String,
    pub satellite: String,
    pub freq_hz: f64,
    pub counter: u32,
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

// ---------------------------------------------------------------- jobs

/// What a job does.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Action {
    /// 0: leave the tuning.
    pub freq_hz: f64,
    /// Empty: leave the mode.
    pub mode: String,
    /// Below 0: leave the gain.
    pub gain_db: f64,
    pub record_audio: bool,
    pub record_iq: bool,
    pub record_log: bool,
    pub name_pattern: String,
    pub folder: String,
}

impl Default for Action {
    fn default() -> Self {
        Action {
            freq_hz: 0.0,
            mode: String::new(),
            gain_db: -1.0,
            record_audio: false,
            record_iq: false,
            record_log: false,
            name_pattern: String::new(),
            folder: String::new(),
        }
    }
}

impl Action {
    pub fn records(&self) -> bool {
        self.record_audio || self.record_iq || self.record_log
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Missed {
    #[default]
    Skip,
    RunLate,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Job {
    pub id: String,
    pub name: String,
    pub enabled: bool,
    /// Higher wins a conflict.
    pub priority: i32,
    pub when: Schedule,
    /// Seconds; 0 = until the pass ends (pass jobs) or 600.
    pub duration_s: i64,
    pub action: Action,
    pub missed: Missed,
    /// RunLate: only when the start is not older than this.
    pub grace_s: i64,
    /// The run ends at its planned time even when it starts late.
    pub fixed_end: bool,
}

impl Default for Job {
    fn default() -> Self {
        Job {
            id: String::new(),
            name: "Job".into(),
            enabled: true,
            priority: 0,
            when: Schedule::default(),
            duration_s: 600,
            action: Action::default(),
            missed: Missed::Skip,
            grace_s: 900,
            fixed_end: false,
        }
    }
}

fn duration_of(j: &Job) -> i64 {
    if j.duration_s > 0 { j.duration_s } else { 600 }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct FileResult {
    pub path: String,
    pub kind: String,
    pub bytes: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum RunResult {
    #[default]
    Done,
    Error,
    Missed,
    Skipped,
    Preempted,
    DiskFull,
    Stopped,
}

impl RunResult {
    pub fn name(self) -> &'static str {
        match self {
            RunResult::Done => "done",
            RunResult::Error => "error",
            RunResult::Missed => "missed",
            RunResult::Skipped => "skipped",
            RunResult::Preempted => "preempted",
            RunResult::DiskFull => "disk full",
            RunResult::Stopped => "stopped",
        }
    }
}

/// One line of the history.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct RunRecord {
    pub job_id: String,
    pub job_name: String,
    pub planned: i64,
    pub start: i64,
    pub end: i64,
    pub result: RunResult,
    pub error: String,
    pub files: Vec<FileResult>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RunState {
    #[default]
    Runs,
    Delayed,
    Shortened,
    Dropped,
}

/// A run on a time line.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PlannedRun {
    pub job_id: String,
    pub start: i64,
    pub end: i64,
    pub priority: i32,
    pub fixed_end: bool,
    pub state: RunState,
    pub note: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ConflictPolicy {
    /// A run that loses waits for the winner (else it is dropped).
    pub queue: bool,
    pub max_delay_s: i64,
    /// A run shorter than this after a cut or a wait is dropped.
    pub min_run_s: i64,
}

impl Default for ConflictPolicy {
    fn default() -> Self {
        ConflictPolicy {
            queue: true,
            max_delay_s: 1800,
            min_run_s: 30,
        }
    }
}

/// Overlaps: the higher priority wins; a later start of a higher priority
/// cuts the running run short; equal priority: the earlier one keeps its
/// slot. The loser waits (`queue`) or is dropped.
pub fn resolve_overlaps(mut runs: Vec<PlannedRun>, p: &ConflictPolicy) -> Vec<PlannedRun> {
    runs.sort_by(|a, b| {
        a.start
            .cmp(&b.start)
            .then(b.priority.cmp(&a.priority))
            .then(a.job_id.cmp(&b.job_id))
    });
    let mut out: Vec<PlannedRun> = Vec::new();
    let mut cur: Option<usize> = None;
    for mut r in runs {
        let Some(ci) = cur.filter(|&c| r.start < out[c].end) else {
            out.push(r);
            cur = Some(out.len() - 1);
            continue;
        };
        if r.priority > out[ci].priority {
            let c = &mut out[ci];
            c.end = r.start;
            if c.end - c.start < p.min_run_s {
                c.state = RunState::Dropped;
                c.note = format!("cut by {}, too short to run", r.job_id);
            } else {
                c.state = RunState::Shortened;
                c.note = format!("cut short by {}", r.job_id);
            }
            out.push(r);
            cur = Some(out.len() - 1);
            continue;
        }
        let c = &out[ci];
        let delay = c.end - r.start;
        let ns = c.end;
        let ne = if r.fixed_end { r.end } else { r.end + delay };
        if p.queue && delay <= p.max_delay_s && ne - ns >= p.min_run_s {
            r.note = format!("waits for {}", c.job_id);
            r.start = ns;
            r.end = ne;
            r.state = RunState::Delayed;
            out.push(r);
            cur = Some(out.len() - 1);
        } else {
            r.note = format!("overlaps {}", c.job_id);
            r.state = RunState::Dropped;
            out.push(r);
        }
    }
    out
}

/// The missed run of a job to run late (RunLate, inside the grace time).
pub fn missed_runs(j: &Job, missed: &[PlannedRun], now: i64, min_run_s: i64) -> Vec<PlannedRun> {
    if j.missed != Missed::RunLate {
        return Vec::new();
    }
    let Some(m) = missed.last() else {
        return Vec::new();
    };
    if now - m.start > j.grace_s {
        return Vec::new();
    }
    let dur = m.end - m.start;
    let ne = if m.end > now + min_run_s {
        m.end
    } else if j.fixed_end || matches!(j.when, Schedule::Pass { .. }) {
        return Vec::new();
    } else {
        now + dur
    };
    vec![PlannedRun {
        start: now,
        end: ne,
        state: RunState::Delayed,
        note: "missed, run late".into(),
        ..m.clone()
    }]
}

/// A tick gap this long (or the clock going back) means the machine slept.
pub fn woke_up(last_tick: i64, now: i64, tick_s: i64) -> bool {
    last_tick > 0 && (now < last_tick || now - last_tick > (3 * tick_s).max(30))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiskState {
    Ok,
    Warn,
    Stop,
}

/// Warn when the free space falls below the limit within `warn_s` at this
/// rate; stop when it already is below.
pub fn disk_guard(free: i64, limit: i64, bytes_per_s: f64, warn_s: i64) -> DiskState {
    if free < limit {
        DiskState::Stop
    } else if bytes_per_s > 0.0 && ((free - limit) as f64) < bytes_per_s * warn_s as f64 {
        DiskState::Warn
    } else {
        DiskState::Ok
    }
}

pub fn estimate_bytes_per_s(a: &Action, iq_rate_hz: f64, iq_bytes_per_sample: f64) -> f64 {
    let mut b = 0.0;
    if a.record_iq {
        b += iq_rate_hz * iq_bytes_per_sample;
    }
    if a.record_audio {
        b += 48_000.0 * 2.0;
    }
    if a.record_log {
        b += 200.0;
    }
    b
}

// ---------------------------------------------------------------- the host

/// The radio as the scheduler sees it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct RadioState {
    pub freq_hz: f64,
    pub mode: String,
    pub gain_db: f64,
    pub running: bool,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct RecordSpec {
    pub audio: bool,
    pub iq: bool,
    pub log: bool,
    pub dir: String,
    pub base_name: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PassWindow {
    pub aos: i64,
    pub los: i64,
    pub max_el_deg: f64,
}

/// What the scheduler needs from the program.
pub trait Host {
    fn snapshot(&mut self) -> RadioState;
    /// Tune, set the mode and the gain.
    fn apply(&mut self, a: &Action) -> Result<(), String>;
    fn start_recording(&mut self, r: &RecordSpec) -> Result<(), String>;
    fn stop_recording(&mut self) -> Vec<FileResult>;
    fn restore(&mut self, before: &RadioState);
    fn free_bytes(&mut self, dir: &str) -> i64;
    fn passes(&mut self, satellite: &str, min_el_deg: f64, from: i64, to: i64) -> Vec<PassWindow>;
    fn iq_bytes_per_s(&mut self) -> f64 {
        0.0
    }
    fn warn(&mut self, _w: &str) {}
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub conflict: ConflictPolicy,
    /// Stop recording below this much free space.
    pub min_free_bytes: i64,
    pub tick_s: i64,
    pub history_max: usize,
    pub pass_horizon_s: i64,
    /// The last tick before the program closed: runs due since then are
    /// missed at the next start.
    pub last_seen: i64,
    pub zone: Zone,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            conflict: ConflictPolicy::default(),
            min_free_bytes: 2 << 30,
            tick_s: 5,
            history_max: 500,
            pass_horizon_s: 6 * 3600,
            last_seen: 0,
            zone: Zone::Utc,
        }
    }
}

/// The scheduler core.
#[derive(Debug, Clone, Default)]
pub struct Scheduler {
    pub jobs: Vec<Job>,
    /// Newest last.
    pub history: Vec<RunRecord>,
    pub settings: Settings,
    active: bool,
    cur: RunRecord,
    cur_end: i64,
    cur_priority: i32,
    before: RadioState,
    last_tick: i64,
    next_due: HashMap<String, i64>,
    pass_end: HashMap<String, i64>,
    next_query: HashMap<String, i64>,
    counter: u32,
    pending: Vec<PlannedRun>,
    warning: String,
    rate: f64,
}

impl Scheduler {
    pub fn new(jobs: Vec<Job>, settings: Settings) -> Scheduler {
        Scheduler {
            jobs,
            settings,
            ..Scheduler::default()
        }
    }

    /// After a job was edited.
    pub fn reschedule(&mut self) {
        self.next_due.clear();
        self.pass_end.clear();
        self.next_query.clear();
    }

    pub fn active(&self) -> bool {
        self.active
    }
    pub fn active_job_id(&self) -> &str {
        &self.cur.job_id
    }
    pub fn active_end(&self) -> i64 {
        self.cur_end
    }
    pub fn last_warning(&self) -> &str {
        &self.warning
    }
    pub fn queued(&self) -> usize {
        self.pending.len()
    }

    fn find(&self, id: &str) -> Option<&Job> {
        self.jobs.iter().find(|j| j.id == id)
    }

    fn add_record(&mut self, r: RunRecord) {
        self.history.push(r);
        let max = self.settings.history_max.max(1);
        if self.history.len() > max {
            let n = self.history.len() - max;
            self.history.drain(..n);
        }
    }

    fn warn(&mut self, host: &mut dyn Host, w: String) {
        host.warn(&w);
        self.warning = w;
    }

    fn begin(&mut self, j: &Job, planned: i64, now: i64, end: i64, host: &mut dyn Host) -> bool {
        let mut rec = RunRecord {
            job_id: j.id.clone(),
            job_name: j.name.clone(),
            planned,
            start: now,
            end: now,
            ..RunRecord::default()
        };
        let dir = j.action.folder.clone();
        if j.action.records() && host.free_bytes(&dir) < self.settings.min_free_bytes {
            rec.result = RunResult::DiskFull;
            rec.error = "not enough free disk space to start".into();
            self.warn(host, format!("{} ({})", rec.error, j.name));
            self.add_record(rec);
            return false;
        }
        self.before = host.snapshot();
        if let Err(e) = host.apply(&j.action) {
            rec.result = RunResult::Error;
            rec.error = if e.is_empty() {
                "could not tune the radio".into()
            } else {
                e
            };
            let b = self.before.clone();
            host.restore(&b);
            self.add_record(rec);
            return false;
        }
        if j.action.records() {
            self.counter += 1;
            let mut nf = NameFields {
                utc: now,
                zone_offset_s: self.settings.zone.offset(now),
                mode: j.action.mode.clone(),
                job: j.name.clone(),
                freq_hz: j.action.freq_hz,
                counter: self.counter,
                kind: "rec".into(),
                ..NameFields::default()
            };
            if let Schedule::Pass { satellite, .. } = &j.when {
                nf.satellite = satellite.clone();
            }
            if nf.mode.is_empty() || nf.freq_hz <= 0.0 {
                let rs = host.snapshot();
                if nf.mode.is_empty() {
                    nf.mode = rs.mode;
                }
                if nf.freq_hz <= 0.0 {
                    nf.freq_hz = rs.freq_hz;
                }
            }
            let spec = RecordSpec {
                audio: j.action.record_audio,
                iq: j.action.record_iq,
                log: j.action.record_log,
                dir,
                base_name: expand_name(&j.action.name_pattern, &nf),
            };
            if let Err(e) = host.start_recording(&spec) {
                rec.result = RunResult::Error;
                rec.error = if e.is_empty() {
                    "could not start the recording".into()
                } else {
                    e
                };
                let b = self.before.clone();
                host.restore(&b);
                self.add_record(rec);
                return false;
            }
        }
        let iq = host.iq_bytes_per_s();
        self.rate = estimate_bytes_per_s(&j.action, iq, 1.0);
        self.cur = rec;
        self.cur.end = 0;
        self.cur_end = end;
        self.cur_priority = j.priority;
        self.active = true;
        true
    }

    fn finish(&mut self, now: i64, host: &mut dyn Host, why: RunResult, err: &str) {
        if !self.active {
            return;
        }
        if self
            .find(&self.cur.job_id)
            .is_some_and(|j| j.action.records())
        {
            self.cur.files = host.stop_recording();
        }
        let b = self.before.clone();
        host.restore(&b);
        let mut r = std::mem::take(&mut self.cur);
        r.end = now.max(r.start);
        r.result = why;
        r.error = err.to_owned();
        self.add_record(r);
        self.active = false;
    }

    pub fn stop_active(&mut self, now: i64, host: &mut dyn Host, why: RunResult) {
        self.finish(now, host, why, "");
    }

    fn next_pass(&self, j: &Job, host: &mut dyn Host, from: i64, now: i64) -> Option<(i64, i64)> {
        let Schedule::Pass {
            satellite,
            min_elevation_deg,
            lead_s,
        } = &j.when
        else {
            return None;
        };
        host.passes(
            satellite,
            *min_elevation_deg,
            from,
            now + self.settings.pass_horizon_s,
        )
        .into_iter()
        .map(|w| (w.aos - lead_s, w.los))
        .find(|(st, _)| *st > from)
    }

    fn collect_due(&mut self, now: i64, host: &mut dyn Host) {
        let base0 = if self.last_tick > 0 {
            self.last_tick
        } else if self.settings.last_seen > 0 && self.settings.last_seen < now {
            self.settings.last_seen
        } else {
            now
        };
        let late_ok = (2 * self.settings.tick_s).max(10);
        let zone = self.settings.zone;
        for j in self.jobs.clone() {
            if !j.enabled || j.when.problem().is_some() {
                continue;
            }
            let pass = matches!(j.when, Schedule::Pass { .. });
            if !self.next_due.contains_key(&j.id) {
                if pass {
                    if self.next_query.get(&j.id).is_some_and(|&q| q > now) {
                        continue;
                    }
                    match self.next_pass(&j, host, base0, now) {
                        Some((st, los)) => {
                            self.next_due.insert(j.id.clone(), st);
                            self.pass_end.insert(j.id.clone(), los);
                        }
                        None => {
                            self.next_query.insert(j.id.clone(), now + 600);
                            continue;
                        }
                    }
                } else {
                    match j.when.next_run(zone, base0) {
                        Some(n) => {
                            self.next_due.insert(j.id.clone(), n);
                        }
                        None => continue,
                    }
                }
            }
            let first = self.next_due[&j.id];
            if first > now {
                continue;
            }
            let starts = if pass {
                vec![first]
            } else {
                j.when.runs_between(zone, first - 1, now, 200)
            };
            let mut missed = Vec::new();
            for st in starts {
                let r = PlannedRun {
                    job_id: j.id.clone(),
                    priority: j.priority,
                    fixed_end: j.fixed_end || pass,
                    start: st,
                    end: if pass {
                        self.pass_end.get(&j.id).copied().unwrap_or(st + 600)
                    } else {
                        st + duration_of(&j)
                    },
                    ..PlannedRun::default()
                };
                if now - st <= late_ok {
                    self.pending.push(r);
                } else {
                    missed.push(r);
                }
            }
            if !missed.is_empty() {
                let late = missed_runs(&j, &missed, now, self.settings.conflict.min_run_s);
                let keep = if late.is_empty() {
                    None
                } else {
                    missed.last().map(|m| m.start)
                };
                for m in missed.iter().filter(|m| Some(m.start) != keep).take(20) {
                    self.add_record(RunRecord {
                        job_id: j.id.clone(),
                        job_name: j.name.clone(),
                        planned: m.start,
                        result: RunResult::Missed,
                        error: "the program was not running or the computer was asleep".into(),
                        ..RunRecord::default()
                    });
                }
                self.pending.extend(late);
            }
            if pass {
                self.next_due.remove(&j.id);
                let from = now.max(self.pass_end.get(&j.id).copied().unwrap_or(now));
                match self.next_pass(&j, host, from, now) {
                    Some((st, los)) if st > now => {
                        self.next_due.insert(j.id.clone(), st);
                        self.pass_end.insert(j.id.clone(), los);
                    }
                    _ => {
                        self.next_query.insert(j.id.clone(), now + 600);
                    }
                }
            } else {
                let n = j.when.next_run(zone, now.max(first)).unwrap_or(i64::MAX);
                self.next_due.insert(j.id.clone(), n);
            }
        }
    }

    /// Call about every `tick_s`: starts due runs, ends finished ones,
    /// applies the conflict and missed-run rules and the disk guard.
    pub fn tick(&mut self, now: i64, host: &mut dyn Host) {
        if woke_up(self.last_tick, now, self.settings.tick_s) {
            let w = if now < self.last_tick {
                "the clock went back".to_owned()
            } else {
                format!("woke up after {} min", (now - self.last_tick) / 60)
            };
            self.warn(host, w);
        }
        self.collect_due(now, host);
        self.last_tick = now;
        self.settings.last_seen = now;
        let cp = self.settings.conflict.clone();
        if self.active {
            if now >= self.cur_end {
                self.finish(now, host, RunResult::Done, "");
            } else if let Some(j) = self.find(&self.cur.job_id).cloned()
                && j.action.records()
            {
                match disk_guard(
                    host.free_bytes(&j.action.folder),
                    self.settings.min_free_bytes,
                    self.rate,
                    120,
                ) {
                    DiskState::Stop => {
                        self.warn(
                            host,
                            format!("free disk space is below the limit: the recording of {} was stopped", j.name),
                        );
                        self.finish(
                            now,
                            host,
                            RunResult::DiskFull,
                            "free disk space below the limit",
                        );
                    }
                    DiskState::Warn if !self.warning.contains("running out") => {
                        self.warn(host, format!("disk space is running out during {}", j.name));
                    }
                    _ => {}
                }
            }
        }
        let mut i = 0;
        while i < self.pending.len() {
            let p = self.pending[i].clone();
            let j = self.find(&p.job_id).cloned();
            let window_over = p.fixed_end && p.end - now < cp.min_run_s;
            let stale = j.as_ref().is_none_or(|j| !j.enabled)
                || now - p.start > cp.max_delay_s
                || window_over;
            if stale {
                if let Some(j) = j {
                    self.add_record(RunRecord {
                        job_id: j.id.clone(),
                        job_name: j.name.clone(),
                        planned: p.start,
                        result: RunResult::Skipped,
                        error: if window_over {
                            "the window was over before it could start".into()
                        } else {
                            "waited too long behind another job".into()
                        },
                        ..RunRecord::default()
                    });
                }
                self.pending.remove(i);
            } else {
                i += 1;
            }
        }
        if self.pending.is_empty() {
            return;
        }
        self.pending
            .sort_by(|a, b| b.priority.cmp(&a.priority).then(a.start.cmp(&b.start)));
        if self.active && self.pending[0].priority > self.cur_priority {
            self.finish(
                now,
                host,
                RunResult::Preempted,
                "cut short by a higher priority job",
            );
        }
        while !self.pending.is_empty() && !self.active {
            let p = self.pending.remove(0);
            let Some(j) = self.find(&p.job_id).cloned() else {
                continue;
            };
            let end = if p.fixed_end {
                p.end
            } else {
                now + (p.end - p.start)
            };
            if end - now < cp.min_run_s {
                continue;
            }
            self.begin(&j, p.start, now, end, host);
        }
        if !cp.queue {
            for p in std::mem::take(&mut self.pending) {
                if let Some(j) = self.find(&p.job_id).cloned() {
                    self.add_record(RunRecord {
                        job_id: j.id,
                        job_name: j.name,
                        planned: p.start,
                        result: RunResult::Skipped,
                        error: "another job was running".into(),
                        ..RunRecord::default()
                    });
                }
            }
        }
    }

    /// "Run now": the job starts at once for its duration, over a running
    /// run of lower priority.
    pub fn run_now(&mut self, id: &str, now: i64, host: &mut dyn Host) -> bool {
        let Some(j) = self.find(id).cloned() else {
            return false;
        };
        if self.active {
            if j.priority <= self.cur_priority {
                return false;
            }
            self.finish(
                now,
                host,
                RunResult::Preempted,
                &format!("cut short by {}", j.name),
            );
        }
        self.begin(&j, now, now, now + duration_of(&j), host)
    }

    /// The next run of a job (UTC).
    pub fn next_run_of(&self, j: &Job, now: i64, host: &mut dyn Host) -> Option<i64> {
        if matches!(j.when, Schedule::Pass { .. }) {
            return self.next_pass(j, host, now, now).map(|p| p.0);
        }
        j.when.next_run(self.settings.zone, now)
    }

    /// The runs of the enabled jobs inside the horizon, after the conflict
    /// rules.
    pub fn upcoming(&self, now: i64, horizon_s: i64, host: &mut dyn Host) -> Vec<PlannedRun> {
        let mut all = Vec::new();
        for j in self.jobs.iter().filter(|j| j.enabled) {
            if let Schedule::Pass {
                satellite,
                min_elevation_deg,
                lead_s,
            } = &j.when
            {
                for w in host.passes(satellite, *min_elevation_deg, now, now + horizon_s) {
                    if w.aos - lead_s > now {
                        all.push(PlannedRun {
                            job_id: j.id.clone(),
                            priority: j.priority,
                            fixed_end: true,
                            start: w.aos - lead_s,
                            end: w.los,
                            ..PlannedRun::default()
                        });
                    }
                }
            } else {
                for st in j
                    .when
                    .runs_between(self.settings.zone, now, now + horizon_s, 60)
                {
                    all.push(PlannedRun {
                        job_id: j.id.clone(),
                        priority: j.priority,
                        fixed_end: j.fixed_end,
                        start: st,
                        end: st + duration_of(j),
                        ..PlannedRun::default()
                    });
                }
            }
        }
        resolve_overlaps(all, &self.settings.conflict)
    }
}

/// The jobs and settings as JSON text.
pub fn to_json(jobs: &[Job], s: &Settings) -> String {
    serde_json::to_string_pretty(&serde_json::json!({ "jobs": jobs, "settings": s }))
        .unwrap_or_default()
}

pub fn from_json(text: &str) -> Result<(Vec<Job>, Settings), String> {
    #[derive(Deserialize)]
    struct F {
        #[serde(default)]
        jobs: Vec<Job>,
        #[serde(default)]
        settings: Settings,
    }
    let f: F = serde_json::from_str(text).map_err(|e| e.to_string())?;
    Ok((f.jobs, f.settings))
}

/// A new job id that is not in `jobs`.
pub fn new_job_id(jobs: &[Job]) -> String {
    (1..)
        .map(|n| format!("job{n}"))
        .find(|id| jobs.iter().all(|j| &j.id != id))
        .unwrap_or_default()
}

// ---------------------------------------------------------------- the thread

/// What the scheduler thread asks of the panel (it owns the engine).
#[derive(Debug, Clone, PartialEq)]
pub enum HostRequest {
    Apply(Action),
    Restore(RadioState),
    Warn(String),
}

/// Commands to the scheduler thread.
#[derive(Debug, Clone)]
pub enum SchedCmd {
    SetJobs(Vec<Job>),
    SetSettings(Settings),
    RunNow(String),
    StopActive,
    ClearHistory,
}

/// What the panel shows.
#[derive(Debug, Clone, Default)]
pub struct SchedView {
    pub jobs: Vec<Job>,
    pub history: Vec<RunRecord>,
    pub upcoming: Vec<PlannedRun>,
    pub active: Option<(String, i64)>,
    pub warning: String,
    pub settings: Settings,
}

/// The host of the thread: requests go to the panel; the radio state is
/// what the panel last wrote.
struct ChannelHost {
    tx: crossbeam_channel::Sender<HostRequest>,
    radio: Arc<Mutex<RadioState>>,
    waker: Option<Arc<dyn Fn() + Send + Sync>>,
}

impl ChannelHost {
    fn send(&self, r: HostRequest) -> Result<(), String> {
        let ok = self.tx.try_send(r).is_ok();
        if let Some(w) = &self.waker {
            w();
        }
        if ok {
            Ok(())
        } else {
            Err("the app did not take the request (queue full)".into())
        }
    }
}

impl Host for ChannelHost {
    fn snapshot(&mut self) -> RadioState {
        self.radio.lock().map(|r| r.clone()).unwrap_or_default()
    }
    fn apply(&mut self, a: &Action) -> Result<(), String> {
        self.send(HostRequest::Apply(a.clone()))
    }
    fn start_recording(&mut self, _r: &RecordSpec) -> Result<(), String> {
        Err("recording is not available yet (it comes with the audio package)".into())
    }
    fn stop_recording(&mut self) -> Vec<FileResult> {
        Vec::new()
    }
    fn restore(&mut self, before: &RadioState) {
        let _ = self.send(HostRequest::Restore(before.clone()));
    }
    fn free_bytes(&mut self, _dir: &str) -> i64 {
        // not known without a system call: the disk guard is off
        i64::MAX
    }
    fn passes(&mut self, _s: &str, _e: f64, _f: i64, _t: i64) -> Vec<PassWindow> {
        // satellite passes come with the geo package
        Vec::new()
    }
    fn warn(&mut self, w: &str) {
        let _ = self.send(HostRequest::Warn(w.to_owned()));
    }
}

/// The scheduler on its own thread with the wall clock.
pub struct SchedRunner {
    cmd: crossbeam_channel::Sender<SchedCmd>,
    req: crossbeam_channel::Receiver<HostRequest>,
    radio: Arc<Mutex<RadioState>>,
    view: Arc<Mutex<SchedView>>,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl SchedRunner {
    /// Start the thread. `waker` is called when a request is queued (the
    /// panel uses it to ask for a repaint).
    pub fn spawn(sched: Scheduler, waker: Option<Arc<dyn Fn() + Send + Sync>>) -> SchedRunner {
        let (cmd_tx, cmd_rx) = crossbeam_channel::bounded::<SchedCmd>(64);
        let (req_tx, req_rx) = crossbeam_channel::bounded(64);
        let radio = Arc::new(Mutex::new(RadioState::default()));
        let view = Arc::new(Mutex::new(SchedView::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let (r2, v2, s2) = (radio.clone(), view.clone(), stop.clone());
        let thread = std::thread::Builder::new()
            .name("onair-sched".into())
            .spawn(move || {
                let mut s = sched;
                let mut host = ChannelHost {
                    tx: req_tx,
                    radio: r2,
                    waker,
                };
                let now = || crate::util::wall_now() as i64;
                let mut next_tick = 0i64;
                while !s2.load(Ordering::Relaxed) {
                    let mut changed = false;
                    for c in cmd_rx.try_iter() {
                        changed = true;
                        match c {
                            SchedCmd::SetJobs(j) => {
                                s.jobs = j;
                                s.reschedule();
                            }
                            SchedCmd::SetSettings(st) => {
                                let last = s.settings.last_seen;
                                s.settings = st;
                                s.settings.last_seen = last;
                                s.reschedule();
                            }
                            SchedCmd::RunNow(id) => {
                                s.run_now(&id, now(), &mut host);
                            }
                            SchedCmd::StopActive => {
                                s.stop_active(now(), &mut host, RunResult::Stopped)
                            }
                            SchedCmd::ClearHistory => s.history.clear(),
                        }
                    }
                    let t = now();
                    if t >= next_tick {
                        s.tick(t, &mut host);
                        next_tick = t + s.settings.tick_s.clamp(1, 60);
                        changed = true;
                    }
                    if changed {
                        let up = s.upcoming(t, 24 * 3600, &mut host);
                        if let Ok(mut v) = v2.lock() {
                            v.jobs = s.jobs.clone();
                            v.history = s.history.clone();
                            v.upcoming = up;
                            v.active = s
                                .active()
                                .then(|| (s.active_job_id().to_owned(), s.active_end()));
                            v.warning = s.last_warning().to_owned();
                            v.settings = s.settings.clone();
                        }
                    }
                    std::thread::sleep(std::time::Duration::from_millis(100));
                }
            })
            .ok();
        SchedRunner {
            cmd: cmd_tx,
            req: req_rx,
            radio,
            view,
            stop,
            thread,
        }
    }

    pub fn send(&self, c: SchedCmd) -> bool {
        self.cmd.try_send(c).is_ok()
    }
    /// The requests since the last call.
    pub fn take_requests(&self) -> Vec<HostRequest> {
        self.req.try_iter().take(64).collect()
    }
    /// The panel writes the radio state each frame.
    pub fn set_radio(&self, r: RadioState) {
        if let Ok(mut g) = self.radio.try_lock() {
            *g = r;
        }
    }
    pub fn view(&self) -> SchedView {
        self.view.lock().map(|v| v.clone()).unwrap_or_default()
    }
}

impl Drop for SchedRunner {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn utc(y: i64, m: u32, d: u32, h: u32, mi: u32) -> i64 {
        days_from_civil(y, m, d) * 86_400 + i64::from(h * 3600 + mi * 60)
    }

    #[test]
    fn cron_parsing() {
        let c = parse_cron("*/15 6-8 * * 1-5").unwrap();
        assert!(c.min[0] && c.min[15] && c.min[45] && !c.min[1]);
        assert!(c.hour[6] && c.hour[8] && !c.hour[9]);
        assert!(c.dom_any && !c.dow_any);
        assert!(c.dow[1] && c.dow[5] && !c.dow[0]);
        assert!(parse_cron("0 0 * * 7").unwrap().dow[0]);
        assert!(parse_cron("5/10 * * * *").unwrap().min[55]);
        for bad in [
            "",
            "* * * *",
            "60 * * * *",
            "* * 0 * *",
            "*/0 * * * *",
            "a * * * *",
            "1,,2 * * * *",
            "5-1 * * * *",
        ] {
            assert!(parse_cron(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn next_runs() {
        let z = Zone::Utc;
        let t = utc(2026, 10, 22, 14, 5);
        let d = Schedule::Daily {
            hour: 6,
            minute: 30,
        };
        assert_eq!(d.next_run(z, t), Some(utc(2026, 10, 23, 6, 30)));
        assert_eq!(
            d.next_run(z, utc(2026, 10, 23, 6, 29)),
            Some(utc(2026, 10, 23, 6, 30))
        );
        assert_eq!(
            d.next_run(z, utc(2026, 10, 23, 6, 30)),
            Some(utc(2026, 10, 24, 6, 30))
        );
        // 2026-10-22 is a Thursday; next Monday is the 26th
        let w = Schedule::Weekly {
            hour: 9,
            minute: 0,
            weekdays: 1 << 1,
        };
        assert_eq!(w.next_run(z, t), Some(utc(2026, 10, 26, 9, 0)));
        let c = Schedule::Cron {
            line: "0 */6 * * *".into(),
        };
        assert_eq!(c.next_run(z, t), Some(utc(2026, 10, 22, 18, 0)));
        // day of month or weekday: the 1st, or a Sunday
        let c2 = Schedule::Cron {
            line: "0 0 1 * 0".into(),
        };
        assert_eq!(c2.next_run(z, t), Some(utc(2026, 10, 25, 0, 0)));
        assert_eq!(
            c2.next_run(z, utc(2026, 10, 25, 0, 0)),
            Some(utc(2026, 11, 1, 0, 0))
        );
        let e = Schedule::Every {
            at: 1000,
            every_s: 3600,
        };
        assert_eq!(e.next_run(z, 0), Some(1000));
        assert_eq!(e.next_run(z, 1000), Some(4600));
        assert_eq!(Schedule::Once { at: 50 }.next_run(z, 50), None);
        assert_eq!(c.runs_between(z, t, t + 86_400, 100).len(), 4);
        // February 30 never comes
        assert_eq!(
            Schedule::Cron {
                line: "0 0 30 2 *".into()
            }
            .next_run(z, t),
            None
        );
    }

    #[test]
    fn zones_and_daylight_saving() {
        let eu = Zone::Eu(3600);
        assert_eq!(eu.offset(utc(2026, 1, 15, 12, 0)), 3600);
        assert_eq!(eu.offset(utc(2026, 7, 15, 12, 0)), 7200);
        // 2026-03-29 is the last Sunday of March: 02:30 local does not exist
        assert_eq!(
            local_to_utc(eu, 2026, 3, 29, 2, 30, 0),
            utc(2026, 3, 29, 1, 30)
        );
        // 2026-10-25: 02:30 local is there twice; the first is 00:30 UTC
        assert_eq!(
            local_to_utc(eu, 2026, 10, 25, 2, 30, 0),
            utc(2026, 10, 25, 0, 30)
        );
        let d = Schedule::Daily { hour: 6, minute: 0 };
        assert_eq!(
            d.next_run(eu, utc(2026, 7, 1, 0, 0)),
            Some(utc(2026, 7, 1, 4, 0))
        );
        let us = Zone::Us(-5 * 3600);
        assert_eq!(us.offset(utc(2026, 7, 1, 12, 0)), -4 * 3600);
        assert_eq!(us.offset(utc(2026, 12, 1, 12, 0)), -5 * 3600);
        // 2026-03-08 02:00 EST -> 07:00 UTC
        assert_eq!(us.offset(utc(2026, 3, 8, 6, 59)), -5 * 3600);
        assert_eq!(us.offset(utc(2026, 3, 8, 7, 0)), -4 * 3600);
        assert_eq!(Zone::Fixed(19_800).describe(), "UTC+5:30");
    }

    #[test]
    fn names() {
        let f = NameFields {
            utc: utc(2026, 10, 22, 14, 5) + 9,
            zone_offset_s: 3600,
            mode: "fm".into(),
            job: "Morning: news".into(),
            freq_hz: 93.9e6,
            counter: 7,
            ..NameFields::default()
        };
        assert_eq!(expand_name("", &f), "2026-10-22_15-05-09_fm_93.900MHz");
        assert_eq!(
            expand_name("{job}/{utctime}_{n:3}", &f),
            "Morning_ news/14-05-09_007"
        );
        assert_eq!(expand_name("../{mode}/./x..", &f), "fm/x");
        assert_eq!(expand_name("{bogus}", &f), "recording");
        assert_eq!(validate_name("{date}_{n:2}"), None);
        assert!(validate_name("{date").is_some());
        assert!(validate_name("x}").is_some());
        assert!(validate_name("{nope}").is_some());
        assert!(validate_name("{date:2}").is_some());
    }

    fn run(id: &str, s: i64, e: i64, p: i32) -> PlannedRun {
        PlannedRun {
            job_id: id.into(),
            start: s,
            end: e,
            priority: p,
            ..PlannedRun::default()
        }
    }

    #[test]
    fn overlaps() {
        let p = ConflictPolicy::default();
        let r = resolve_overlaps(vec![run("a", 0, 600, 0), run("b", 300, 900, 1)], &p);
        assert_eq!(r[0].state, RunState::Shortened);
        assert_eq!(r[0].end, 300);
        assert_eq!(r[1].state, RunState::Runs);
        let r = resolve_overlaps(vec![run("a", 0, 600, 1), run("b", 300, 900, 0)], &p);
        assert_eq!(r[1].state, RunState::Delayed);
        assert_eq!((r[1].start, r[1].end), (600, 1200));
        let r = resolve_overlaps(vec![run("a", 0, 6000, 1), run("b", 300, 900, 0)], &p);
        assert_eq!(r[1].state, RunState::Dropped);
        let r = resolve_overlaps(vec![run("a", 0, 600, 0), run("b", 10, 900, 1)], &p);
        assert_eq!(r[0].state, RunState::Dropped);
    }

    #[derive(Default)]
    struct FakeHost {
        radio: RadioState,
        applied: Vec<Action>,
        restored: usize,
        free: i64,
        warns: Vec<String>,
    }

    impl Host for FakeHost {
        fn snapshot(&mut self) -> RadioState {
            self.radio.clone()
        }
        fn apply(&mut self, a: &Action) -> Result<(), String> {
            if a.freq_hz < 0.0 {
                return Err("bad".into());
            }
            self.applied.push(a.clone());
            self.radio.freq_hz = a.freq_hz;
            Ok(())
        }
        fn start_recording(&mut self, _r: &RecordSpec) -> Result<(), String> {
            Ok(())
        }
        fn stop_recording(&mut self) -> Vec<FileResult> {
            vec![FileResult {
                path: "x.wav".into(),
                kind: "audio".into(),
                bytes: 10,
            }]
        }
        fn restore(&mut self, b: &RadioState) {
            self.restored += 1;
            self.radio = b.clone();
        }
        fn free_bytes(&mut self, _d: &str) -> i64 {
            self.free
        }
        fn passes(&mut self, _s: &str, _e: f64, from: i64, to: i64) -> Vec<PassWindow> {
            // a pass every 6000 s, 600 s long
            let mut v = Vec::new();
            let mut a = (from / 6000 + 1) * 6000;
            while a < to {
                v.push(PassWindow {
                    aos: a,
                    los: a + 600,
                    max_el_deg: 40.0,
                });
                a += 6000;
            }
            v
        }
        fn warn(&mut self, w: &str) {
            self.warns.push(w.into());
        }
    }

    fn job(id: &str, when: Schedule, dur: i64, prio: i32, f: f64) -> Job {
        Job {
            id: id.into(),
            name: id.into(),
            when,
            duration_s: dur,
            priority: prio,
            action: Action {
                freq_hz: f,
                ..Action::default()
            },
            ..Job::default()
        }
    }

    #[test]
    fn scheduler_runs_preempts_and_restores() {
        let t0 = 1_000_000;
        let mut s = Scheduler::new(
            vec![
                job(
                    "a",
                    Schedule::Every {
                        at: t0 + 10,
                        every_s: 100_000,
                    },
                    300,
                    0,
                    100e6,
                ),
                job("b", Schedule::Once { at: t0 + 100 }, 60, 5, 200e6),
            ],
            Settings::default(),
        );
        let mut h = FakeHost {
            free: i64::MAX,
            radio: RadioState {
                freq_hz: 1e6,
                ..RadioState::default()
            },
            ..FakeHost::default()
        };
        let mut t = t0;
        while t < t0 + 1000 {
            s.tick(t, &mut h);
            t += 5;
        }
        let res: Vec<(String, RunResult)> = s
            .history
            .iter()
            .map(|r| (r.job_id.clone(), r.result))
            .collect();
        assert_eq!(
            res,
            vec![
                ("a".into(), RunResult::Preempted),
                ("b".into(), RunResult::Done)
            ]
        );
        assert_eq!(h.applied.len(), 2);
        assert_eq!(h.radio.freq_hz, 1e6, "tuned back");
        assert_eq!(s.history[1].end - s.history[1].start, 60);
    }

    #[test]
    fn missed_runs_while_closed() {
        let t0 = 2_000_000;
        let mut j = job(
            "a",
            Schedule::Every {
                at: t0,
                every_s: 3600,
            },
            1200,
            0,
            1e6,
        );
        j.missed = Missed::RunLate;
        let st = Settings {
            last_seen: t0 - 10,
            ..Settings::default()
        };
        let mut s = Scheduler::new(vec![j.clone()], st.clone());
        let mut h = FakeHost {
            free: i64::MAX,
            ..FakeHost::default()
        };
        // the program comes back 2.1 h later: runs at t0, t0+3600 and t0+7200 were missed
        s.tick(t0 + 7600, &mut h);
        let missed = s
            .history
            .iter()
            .filter(|r| r.result == RunResult::Missed)
            .count();
        assert_eq!(missed, 2);
        assert!(s.active(), "the last one runs late");
        // Skip: all three are missed, nothing runs
        j.missed = Missed::Skip;
        let mut s = Scheduler::new(vec![j], st);
        s.tick(t0 + 7600, &mut h);
        assert_eq!(s.history.len(), 3);
        assert!(!s.active());
        assert!(woke_up(100, 1000, 5));
        assert!(!woke_up(100, 105, 5));
    }

    #[test]
    fn disk_and_errors() {
        assert_eq!(disk_guard(100, 200, 0.0, 120), DiskState::Stop);
        assert_eq!(disk_guard(1000, 200, 10.0, 120), DiskState::Warn);
        assert_eq!(disk_guard(10_000, 200, 10.0, 120), DiskState::Ok);
        let mut j = job("a", Schedule::Once { at: 10 }, 60, 0, 1e6);
        j.action.record_audio = true;
        let mut s = Scheduler::new(
            vec![j, job("b", Schedule::Once { at: 1000 }, 60, 0, -1.0)],
            Settings::default(),
        );
        let mut h = FakeHost {
            free: 0,
            ..FakeHost::default()
        };
        for t in (0..1100).step_by(5) {
            s.tick(t, &mut h);
        }
        assert_eq!(s.history[0].result, RunResult::DiskFull);
        assert_eq!(s.history[1].result, RunResult::Error);
        assert!(!h.warns.is_empty());
    }

    #[test]
    fn pass_jobs_and_upcoming() {
        let mut s = Scheduler::new(
            vec![job(
                "p",
                Schedule::Pass {
                    satellite: "ISS".into(),
                    min_elevation_deg: 10.0,
                    lead_s: 60,
                },
                0,
                0,
                145.8e6,
            )],
            Settings::default(),
        );
        let mut h = FakeHost {
            free: i64::MAX,
            ..FakeHost::default()
        };
        let up = s.upcoming(100, 20_000, &mut h);
        assert_eq!(up.len(), 3);
        assert_eq!((up[0].start, up[0].end), (5940, 6600));
        for t in (100..7000).step_by(5) {
            s.tick(t, &mut h);
        }
        assert_eq!(s.history.len(), 1);
        assert_eq!(s.history[0].result, RunResult::Done);
        assert_eq!(s.history[0].end, 6600);
    }

    #[test]
    fn json_round_trip() {
        let jobs = vec![
            job(
                "a",
                Schedule::Cron {
                    line: "0 6 * * *".into(),
                },
                60,
                1,
                1e6,
            ),
            job(
                "b",
                Schedule::Weekly {
                    hour: 1,
                    minute: 2,
                    weekdays: 3,
                },
                60,
                1,
                1e6,
            ),
        ];
        let st = Settings {
            zone: Zone::Eu(3600),
            ..Settings::default()
        };
        let (j2, s2) = from_json(&to_json(&jobs, &st)).unwrap();
        assert_eq!(j2, jobs);
        assert_eq!(s2, st);
        assert!(from_json("{").is_err());
        assert_eq!(new_job_id(&jobs), "job1");
        assert_eq!(jobs[1].when.describe(), "Sun,Mon 01:02");
    }

    #[test]
    fn runner_thread_sends_requests() {
        let mut s = Scheduler::default();
        s.jobs
            .push(job("a", Schedule::Once { at: i64::MAX - 10 }, 60, 0, 7e6));
        let r = SchedRunner::spawn(s, None);
        assert!(r.send(SchedCmd::RunNow("a".into())));
        let mut got = Vec::new();
        for _ in 0..100 {
            got.extend(r.take_requests());
            if !got.is_empty() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        assert!(matches!(&got[0], HostRequest::Apply(a) if a.freq_hz == 7e6));
    }
}
