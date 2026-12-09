// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Sferics (lightning): the radio impulses of lightning discharges, seen as short wideband bursts above the noise
//! floor. Port of core/src/sferics/sferics_rx.cpp, sferics_gen.cpp and sferics_storm.h.
//!
//! Smoothed power |x|^2 (25 us, at least 16 samples), a noise floor from the median of 1 ms block means over the
//! last 4 s, a threshold over it, and a small state machine that turns each crossing into an impulse (start, peak,
//! width). Pulses closer than the merge time are one strike. An impulse that repeats at a multiple of the 100 / 120 Hz
//! mains half period is mains interference: the receiver waits 0.5 s before it counts an impulse so a regular train
//! can be recognised and left out. Impulses longer than 5 ms are not lightning.

use crate::util::{Rng, bar_chart, clean, now_utc, utc_text};
use onair_core::{
    Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::collections::{BTreeMap, VecDeque};

pub const ID: ModeId = ModeId("sferics_lightning");
/// The receiver's input rate.
pub const RATE: f64 = 500_000.0;

const SMOOTH_US: f64 = 25.0;
const HOLD_US: f64 = 100.0;
const MAX_WIDTH_S: f64 = 0.005;
const COMMIT_DELAY_S: f64 = 0.5;
const FLASH_GAP_S: f64 = 0.5;
const FLOOR_BLOCKS: usize = 4000;
const FLOOR_WARM: usize = 500;
const MAINS_WINDOW: usize = 32;
const MAINS_ON: usize = 24;
const MAINS_OFF: usize = 12;
const RECENT_MAX: usize = 100;
const MINUTES: usize = 60;

/// none / low / moderate / high from strikes per minute.
pub fn activity(per_min: f64) -> &'static str {
    if per_min < 0.2 {
        "none"
    } else if per_min < 3.0 {
        "low"
    } else if per_min < 15.0 {
        "moderate"
    } else {
        "high"
    }
}

// ---------------------------------------------------------------------------------------------- storm trend
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StormPhase {
    None,
    Distant,
    Approaching,
    Overhead,
    Receding,
    Steady,
}

impl StormPhase {
    pub fn name(self) -> &'static str {
        match self {
            StormPhase::Distant => "distant storm",
            StormPhase::Approaching => "storm approaching",
            StormPhase::Overhead => "storm overhead",
            StormPhase::Receding => "storm receding",
            StormPhase::Steady => "storm steady",
            StormPhase::None => "no storm",
        }
    }
}

/// Is the storm coming or going, from one station: strike rate and median strike strength over two five-minute
/// halves of the last ten minutes. A trend, not a position.
#[derive(Clone, Debug, Default)]
pub struct StormTrend {
    s: VecDeque<(f64, f32)>,
    best: f32,
    pub rate_now: f64,
    pub rate_prev: f64,
    pub med_now: f32,
    pub med_prev: f32,
    pub db_change: f32,
}

impl StormTrend {
    pub fn reset(&mut self) {
        *self = StormTrend::default();
    }
    pub fn add(&mut self, t: f64, db: f32) {
        self.s.push_back((t, db));
        self.best = self.best.max(db);
        if self.s.len() > 100_000 {
            self.s.pop_front();
        }
    }
    fn med(mut v: Vec<f32>) -> f32 {
        if v.is_empty() {
            return 0.0;
        }
        let m = v.len() / 2;
        v.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        v[m]
    }
    pub fn update(&mut self, now: f64) -> StormPhase {
        while self.s.front().is_some_and(|e| e.0 < now - 600.0) {
            self.s.pop_front();
        }
        let (mut a, mut b) = (Vec::new(), Vec::new());
        for &(t, db) in &self.s {
            if t < now - 300.0 { &mut a } else { &mut b }.push(db);
        }
        self.rate_now = b.len() as f64 / 5.0;
        self.rate_prev = a.len() as f64 / 5.0;
        let (na, nb) = (a.len(), b.len());
        self.med_now = Self::med(b);
        self.med_prev = Self::med(a);
        self.db_change = if na >= 4 && nb >= 4 {
            self.med_now - self.med_prev
        } else {
            0.0
        };
        if self.s.len() < 5 {
            return StormPhase::None;
        }
        if self.rate_now >= 12.0 && self.best - self.med_now <= 6.0 {
            return StormPhase::Overhead;
        }
        if na >= 4 && nb >= 4 {
            let stronger = self.db_change >= 2.5;
            let weaker = self.db_change <= -2.5;
            let more = self.rate_now >= self.rate_prev * 1.4;
            let fewer = self.rate_now <= self.rate_prev * 0.6;
            if (stronger && !fewer) || (more && !weaker && self.db_change >= 0.5) {
                return StormPhase::Approaching;
            }
            if (weaker && !more) || (fewer && self.db_change <= -0.5) {
                return StormPhase::Receding;
            }
            return StormPhase::Steady;
        }
        if self.rate_now < 3.0 {
            StormPhase::Distant
        } else {
            StormPhase::Steady
        }
    }
}

// ---------------------------------------------------------------------------------------------- detector
/// One strike counted.
#[derive(Clone, Debug, PartialEq)]
pub struct Strike {
    /// Seconds of signal since the start (sample clock).
    pub time_s: f64,
    pub utc: i64,
    pub peak_db: f32,
    pub width_us: f32,
    pub flash: u32,
}

#[derive(Clone, Copy, Debug, Default)]
struct Ev {
    t: f64,
    peak_db: f64,
    width_s: f64,
    hit: bool,
    end_t: f64,
}

fn matches_mains(dt: f64) -> bool {
    if dt <= 0.0 || dt > 0.05 {
        return false;
    }
    for t in [0.010, 1.0 / 120.0] {
        for k in 1..=5 {
            let e = f64::from(k) * t;
            if (dt - e).abs() <= 0.0003f64.max(0.04 * e) {
                return true;
            }
        }
    }
    false
}

/// The sferics detector (the C++ SfericsReceiver without the engine glue).
#[derive(Clone, Debug)]
pub struct Detector {
    rate: f64,
    pub threshold_db: f64,
    pub merge_s: f64,
    pub mains_filter: bool,
    start_utc: i64,
    w: usize,
    b: usize,
    hold: usize,
    win: Vec<f32>,
    wpos: usize,
    wsum: f64,
    block_sum: f64,
    block_n: usize,
    blocks: VecDeque<f32>,
    since_median: usize,
    floor_lin: f64,
    floor_valid: bool,
    n: u64,
    active: bool,
    start_n: u64,
    peak: f64,
    below: usize,
    pending: VecDeque<Ev>,
    last_times: VecDeque<f64>,
    hits: VecDeque<bool>,
    mains_on: bool,
    grid_p: f64,
    grid_t0: f64,
    pub strikes: u64,
    pub flashes: u64,
    pub mains: u64,
    pub too_long: u64,
    last_strike_t: f64,
    flash_no: u32,
    per_minute: BTreeMap<i64, u32>,
    strike_times: VecDeque<f64>,
    /// Newest at the back.
    pub recent: VecDeque<Strike>,
    pub last_peak_db: f32,
    storm: StormTrend,
    pub phase: StormPhase,
    /// Strikes counted since the last `take_new`.
    new: Vec<Strike>,
}

impl Detector {
    pub fn new(rate: f64) -> Detector {
        let rate = if rate.is_finite() && rate >= 20_000.0 {
            rate
        } else {
            20_000.0
        };
        let w = ((rate * SMOOTH_US * 1e-6).round() as usize).max(16);
        let mut d = Detector {
            rate,
            threshold_db: 10.0,
            merge_s: 0.0005,
            mains_filter: true,
            start_utc: now_utc(),
            w,
            b: ((rate * 1e-3).round() as usize).max(1),
            hold: ((rate * HOLD_US * 1e-6).round() as usize).max(1),
            win: vec![0.0; w],
            wpos: 0,
            wsum: 0.0,
            block_sum: 0.0,
            block_n: 0,
            blocks: VecDeque::new(),
            since_median: 0,
            floor_lin: 0.0,
            floor_valid: false,
            n: 0,
            active: false,
            start_n: 0,
            peak: 0.0,
            below: 0,
            pending: VecDeque::new(),
            last_times: VecDeque::new(),
            hits: VecDeque::new(),
            mains_on: false,
            grid_p: 0.0,
            grid_t0: 0.0,
            strikes: 0,
            flashes: 0,
            mains: 0,
            too_long: 0,
            last_strike_t: -1.0,
            flash_no: 0,
            per_minute: BTreeMap::new(),
            strike_times: VecDeque::new(),
            recent: VecDeque::new(),
            last_peak_db: 0.0,
            storm: StormTrend::default(),
            phase: StormPhase::None,
            new: Vec::new(),
        };
        d.clear_counts();
        d
    }

    /// Zero the counters and lists, keep the noise floor.
    pub fn clear_counts(&mut self) {
        self.strikes = 0;
        self.flashes = 0;
        self.mains = 0;
        self.too_long = 0;
        self.last_strike_t = -1.0;
        self.flash_no = 0;
        self.last_peak_db = 0.0;
        self.per_minute.clear();
        self.strike_times.clear();
        self.recent.clear();
        self.pending.clear();
        self.storm.reset();
        self.phase = StormPhase::None;
        self.new.clear();
    }

    pub fn now_s(&self) -> f64 {
        self.n as f64 / self.rate
    }
    pub fn floor_db(&self) -> Option<f64> {
        self.floor_valid
            .then(|| 10.0 * self.floor_lin.max(1e-30).log10())
    }
    pub fn mains_active(&self) -> bool {
        self.mains_on && self.mains_filter
    }
    pub fn samples(&self) -> u64 {
        self.n
    }
    pub fn take_new(&mut self) -> Vec<Strike> {
        std::mem::take(&mut self.new)
    }

    fn add_event(&mut self, t_start: f64, t_end: f64, peak_db: f64) {
        if let Some(e) = self.pending.back_mut()
            && t_start - e.end_t < self.merge_s
        {
            e.peak_db = e.peak_db.max(peak_db);
            e.end_t = t_end;
            e.width_s = t_end - e.t;
            return;
        }
        let mut e = Ev {
            t: t_start,
            end_t: t_end,
            peak_db,
            width_s: t_end - t_start,
            hit: false,
        };
        let mut nominal = 0.0;
        if self
            .last_times
            .iter()
            .any(|&lt| matches_mains(t_start - lt))
        {
            e.hit = true;
        }
        if let Some(&lt) = self.last_times.back() {
            let dt = t_start - lt;
            for t in [0.010, 1.0 / 120.0] {
                if (dt - t).abs() <= 0.0003f64.max(0.04 * t) {
                    nominal = t;
                }
            }
        }
        if self.mains_on && self.grid_p > 0.0 {
            // a train is being ignored: only an impulse on its grid is part of it (a strike falls anywhere)
            let k = ((t_start - self.grid_t0) / self.grid_p).round();
            e.hit = k >= 1.0 && (t_start - self.grid_t0 - k * self.grid_p).abs() <= 0.0005;
        }
        if e.hit {
            self.grid_t0 = t_start;
        }
        if nominal > 0.0 && e.hit {
            self.grid_p = nominal;
        }
        self.last_times.push_back(t_start);
        if self.last_times.len() > 4 {
            self.last_times.pop_front();
        }
        self.hits.push_back(e.hit);
        if self.hits.len() > MAINS_WINDOW {
            self.hits.pop_front();
        }
        if self.hits.len() >= MAINS_WINDOW {
            let h = self.hits.iter().filter(|&&b| b).count();
            if !self.mains_on && h >= MAINS_ON {
                self.mains_on = true;
            } else if self.mains_on && h < MAINS_OFF {
                self.mains_on = false;
                self.grid_p = 0.0;
            }
        }
        if self.pending.len() < 100_000 {
            self.pending.push_back(e);
        }
    }

    fn commit(&mut self, now_t: f64) {
        while self
            .pending
            .front()
            .is_some_and(|e| e.t < now_t - COMMIT_DELAY_S)
        {
            let Some(e) = self.pending.pop_front() else {
                break;
            };
            if self.mains_filter && self.mains_on && e.hit {
                self.mains += 1;
                continue;
            }
            self.strikes += 1;
            if self.last_strike_t < 0.0 || e.t - self.last_strike_t > FLASH_GAP_S {
                self.flashes += 1;
                self.flash_no += 1;
            }
            self.last_strike_t = e.t;
            self.last_peak_db = e.peak_db as f32;
            self.strike_times.push_back(e.t);
            if self.strike_times.len() > 200_000 {
                self.strike_times.pop_front();
            }
            *self
                .per_minute
                .entry((e.t / 60.0).floor() as i64)
                .or_insert(0) += 1;
            let s = Strike {
                time_s: e.t,
                utc: self.start_utc + e.t.round() as i64,
                peak_db: e.peak_db as f32,
                width_us: (e.width_s * 1e6) as f32,
                flash: self.flash_no,
            };
            self.storm.add(e.t, e.peak_db as f32);
            self.recent.push_back(s.clone());
            if self.recent.len() > RECENT_MAX {
                self.recent.pop_front();
            }
            if self.new.len() < 10_000 {
                self.new.push(s);
            }
        }
    }

    fn update_floor(&mut self) {
        let v: Vec<f32> = self.blocks.iter().copied().collect();
        self.floor_lin = f64::from(crate::util::median_f32(&v)).max(1e-14);
        self.floor_valid = self.blocks.len() >= FLOOR_WARM;
    }

    fn finish(&mut self, end_n: u64) {
        let w = end_n.saturating_sub(self.start_n) as f64 / self.rate;
        let t_start = self.start_n as f64 / self.rate;
        self.active = false;
        if w > MAX_WIDTH_S {
            self.too_long += 1;
            return;
        }
        let db = 10.0 * (self.peak / self.floor_lin).max(1e-30).log10();
        self.add_event(t_start, end_n as f64 / self.rate, db);
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        let thr_of = |f: f64, d: f64| f * 10f64.powf(d / 10.0);
        let mut thr = thr_of(self.floor_lin, self.threshold_db);
        let mut end_thr = thr_of(self.floor_lin, self.threshold_db - 3.0);
        for &v in x {
            let pw = clean(v).norm_sqr();
            self.wsum += f64::from(pw) - f64::from(self.win[self.wpos]);
            self.win[self.wpos] = pw;
            self.wpos = (self.wpos + 1) % self.w;
            self.n += 1;
            if self.n.is_multiple_of(1 << 20) {
                // the running sum drifts by rounding: sum the window again now and then
                self.wsum = self.win.iter().map(|&p| f64::from(p)).sum();
            }
            let sp = self.wsum.max(0.0) / self.w as f64;
            self.block_sum += sp;
            self.block_n += 1;
            if self.block_n >= self.b {
                self.blocks
                    .push_back((self.block_sum / self.block_n as f64) as f32);
                if self.blocks.len() > FLOOR_BLOCKS {
                    self.blocks.pop_front();
                }
                self.block_sum = 0.0;
                self.block_n = 0;
                self.since_median += 1;
                if self.since_median >= 100 || !self.floor_valid {
                    if self.blocks.len() >= 20 || self.floor_valid {
                        self.update_floor();
                        self.since_median = 0;
                    }
                    thr = thr_of(self.floor_lin, self.threshold_db);
                    end_thr = thr_of(self.floor_lin, self.threshold_db - 3.0);
                }
            }
            if !self.floor_valid {
                continue;
            }
            if !self.active {
                if sp > thr {
                    self.active = true;
                    self.start_n = self.n;
                    self.peak = sp;
                    self.below = 0;
                }
            } else {
                if sp > self.peak {
                    self.peak = sp;
                }
                if sp < end_thr {
                    self.below += 1;
                    if self.below >= self.hold {
                        self.finish(self.n - self.below as u64 + 1);
                    }
                } else {
                    self.below = 0;
                }
            }
        }
        self.commit(self.now_s());
    }

    /// Strikes per minute over the last 60 s and over the last 10 minutes.
    pub fn rates(&mut self) -> (f64, f64) {
        let now = self.now_s();
        while self.strike_times.front().is_some_and(|&t| t < now - 600.0) {
            self.strike_times.pop_front();
        }
        let last60 = self
            .strike_times
            .iter()
            .rev()
            .take_while(|&&t| t >= now - 60.0)
            .count();
        let span10 = 600f64.min(now.max(60.0));
        (
            last60 as f64,
            self.strike_times.len() as f64 / (span10 / 60.0),
        )
    }

    /// The 60 minute histogram, oldest first, the last bin is the running minute.
    pub fn histogram(&mut self) -> Vec<f64> {
        let cur = (self.now_s() / 60.0).floor() as i64;
        let mut h = vec![0.0; MINUTES];
        for (&m, &c) in &self.per_minute {
            let age = cur - m;
            if (0..MINUTES as i64).contains(&age) {
                h[MINUTES - 1 - age as usize] += f64::from(c);
            }
        }
        self.per_minute.retain(|&m, _| cur - m < MINUTES as i64);
        h
    }

    pub fn update_storm(&mut self) -> StormPhase {
        self.phase = self.storm.update(self.now_s());
        self.phase
    }
    pub fn storm_db_change(&self) -> f32 {
        self.storm.db_change
    }
    pub fn last_strike_ago(&self) -> Option<f64> {
        (self.last_strike_t >= 0.0).then(|| self.now_s() - self.last_strike_t)
    }
}

// ---------------------------------------------------------------------------------------------- receiver
pub struct SfericsRx {
    det: Detector,
    rate: f64,
    since_out: u64,
    centre: Hz,
}

impl SfericsRx {
    pub fn new(rate: f64) -> SfericsRx {
        SfericsRx {
            det: Detector::new(rate),
            rate,
            since_out: 0,
            centre: 0.0,
        }
    }

    fn state_text(&self) -> String {
        let d = &self.det;
        if d.samples() == 0 {
            return "Sferics: waiting for samples".into();
        }
        if d.floor_db().is_none() {
            return "Sferics: measuring the noise floor".into();
        }
        let mains = if d.mains_active() {
            ", mains interference ignored"
        } else {
            ""
        };
        if d.strikes == 0 {
            format!("Sferics: quiet{mains}")
        } else {
            let last60 = d
                .strike_times
                .iter()
                .rev()
                .take_while(|&&t| t >= d.now_s() - 60.0)
                .count() as f64;
            format!(
                "Sferics: {} strikes, {} flashes, {:.0} / min ({}){mains}",
                d.strikes,
                d.flashes,
                last60,
                activity(last60)
            )
        }
    }

    fn report(&mut self, out: &mut RxOutput) {
        let (m1, m10) = self.det.rates();
        let phase = self.det.update_storm();
        let d = &self.det;
        let ago = d
            .last_strike_ago()
            .map(|a| format!("{a:.1} s"))
            .unwrap_or_else(|| "-".into());
        let rows = vec![
            vec!["Strikes".into(), d.strikes.to_string()],
            vec!["Flashes".into(), d.flashes.to_string()],
            vec!["Per minute (last 60 s)".into(), format!("{m1:.0}")],
            vec!["Per minute (10 min average)".into(), format!("{m10:.1}")],
            vec!["Activity".into(), activity(m1).into()],
            vec![
                "Storm".into(),
                format!("{} ({:+.1} dB)", phase.name(), d.storm_db_change()),
            ],
            vec!["Last strike".into(), ago],
            vec![
                "Mains impulses ignored".into(),
                format!(
                    "{}{}",
                    d.mains,
                    if d.mains_active() { " (active)" } else { "" }
                ),
            ],
            vec!["Too long (> 5 ms)".into(), d.too_long.to_string()],
            vec![
                "Noise floor".into(),
                d.floor_db()
                    .map(|f| format!("{f:.1} dBFS"))
                    .unwrap_or_else(|| "measuring".into()),
            ],
            vec!["Threshold".into(), format!("{:.0} dB", d.threshold_db)],
        ];
        out.tables.push(TableOut {
            key: "sferics_stats".into(),
            title: "Sferics".into(),
            columns: vec!["".into(), "".into()],
            rows,
        });
        out.tables.push(TableOut {
            key: "sferics_strikes".into(),
            title: "Strikes (newest first)".into(),
            columns: ["Time (UTC)", "Signal s", "Peak dB", "Width us", "Flash"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: d
                .recent
                .iter()
                .rev()
                .map(|s| {
                    vec![
                        utc_text(s.utc),
                        format!("{:.4}", s.time_s),
                        format!("{:.1}", s.peak_db),
                        format!("{:.0}", s.width_us),
                        s.flash.to_string(),
                    ]
                })
                .collect(),
        });
        let h = self.det.histogram();
        if let Some(img) = bar_chart(
            "sferics_minutes",
            "Strikes per minute, last 60 minutes",
            &h,
            360,
            100,
        ) {
            out.images.push(img);
        }
    }
}

impl Receiver for SfericsRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.det.feed(iq);
        for s in self.det.take_new() {
            out.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "strike {:.1} dB, {:.0} us, flash {}",
                        s.peak_db, s.width_us, s.flash
                    ),
                )
                .field("time_s", format!("{:.6}", s.time_s))
                .field("utc", utc_text(s.utc))
                .field("peak_db", format!("{:.1}", s.peak_db))
                .field("width_us", format!("{:.0}", s.width_us))
                .field("flash", s.flash),
            );
        }
        self.since_out += iq.len() as u64;
        if self.since_out as f64 >= self.rate {
            self.since_out = 0;
            self.report(out);
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.det.floor_db().is_some(),
            level_db: self.det.floor_db().unwrap_or(-200.0) as f32,
            snr_db: (self.det.strikes > 0).then_some(self.det.last_peak_db),
            text: self.state_text(),
            decodes: self.det.strikes,
        }
    }

    fn reset(&mut self) {
        let (t, m, mf) = (
            self.det.threshold_db,
            self.det.merge_s,
            self.det.mains_filter,
        );
        self.det = Detector::new(self.rate);
        self.det.threshold_db = t;
        self.det.merge_s = m;
        self.det.mains_filter = mf;
        self.since_out = 0;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "threshold_db",
                "Threshold over the noise floor, dB",
                self.det.threshold_db,
                6.0,
                30.0,
            ),
            Param::bool(
                "mains_filter",
                "Ignore a 100 / 120 Hz impulse train",
                self.det.mains_filter,
            ),
            Param::float(
                "merge_ms",
                "Pulses closer than this are one strike, ms",
                self.det.merge_s * 1e3,
                0.1,
                5.0,
            ),
            Param::bool("clear", "Clear the counts", false),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let f = || value.trim().parse::<f64>().unwrap_or(0.0);
        match key {
            "threshold_db" => self.det.threshold_db = f().clamp(6.0, 30.0),
            "mains_filter" => self.det.mains_filter = value == "true",
            "merge_ms" => self.det.merge_s = f().clamp(0.1, 5.0) * 1e-3,
            "clear" if value == "true" => self.det.clear_counts(),
            _ => {}
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() {
            self.centre = f;
        }
    }
}

// ---------------------------------------------------------------------------------------------- generator
/// What the test signal holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scene {
    Storm,
    MainsOnly,
    StormAndMains,
    Quiet,
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    /// Peak SNR of the strongest strikes (each strike is 0 .. 8 dB below it).
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub scene: Scene,
    /// 60 Hz mains (120 impulses per second) instead of 50 Hz.
    pub mains60: bool,
    pub strikes_per_s: f64,
    pub seed: u64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            snr_db: 30.0,
            cfo_hz: 0.0,
            scene: Scene::Storm,
            mains60: false,
            strikes_per_s: 1.5,
            seed: 11,
        }
    }
}

/// Test signal: complex noise (rms 0.03) plus sferics (damped oscillations, 40 us) at random times in flashes of
/// 1 to 3 strokes, optionally with a regular mains impulse train. Rendered one second at a time.
pub struct SfericsGen {
    rate: f64,
    c: GenConfig,
    rng: Rng,
    cur: Vec<Complex32>,
    pos: usize,
    sec: u64,
    phase: f64,
    /// Every strike placed so far: (time in seconds from the first sample, SNR dB).
    pub truth: Vec<(f64, f64)>,
    pub mains_placed: u64,
}

const NOISE_RMS: f64 = 0.03;

fn add_sferic(
    out: &mut [Complex32],
    i0: usize,
    rate: f64,
    amp: f64,
    tau_us: f64,
    osc: f64,
    phase: f64,
) {
    let tau = tau_us * 1e-6 * rate;
    let len = (tau * 7.0) as usize + 2;
    for k in 0..len {
        let Some(o) = out.get_mut(i0 + k) else { break };
        let e = (-(k as f64) / tau).exp() * ((k + 1) as f64 / 2.0).min(1.0);
        let ph = 2.0 * std::f64::consts::PI * osc * k as f64 + phase;
        *o += Complex32::new((amp * e * ph.cos()) as f32, (amp * e * ph.sin()) as f32);
    }
}

impl SfericsGen {
    pub fn new(rate: f64, c: GenConfig) -> SfericsGen {
        let seed = c.seed;
        SfericsGen {
            rate: if rate.is_finite() && rate > 1000.0 {
                rate
            } else {
                RATE
            },
            c,
            rng: Rng::new(seed),
            cur: Vec::new(),
            pos: 0,
            sec: 0,
            phase: 0.0,
            truth: Vec::new(),
            mains_placed: 0,
        }
    }

    fn next(&mut self) {
        let rate = self.rate;
        let n = rate.round() as usize;
        let mut out = vec![Complex32::default(); n];
        let snr = self.c.snr_db.clamp(0.0, 60.0);
        let amp_for = |db: f64| (NOISE_RMS * 10f64.powf(db / 20.0)).min(0.9);
        let t_base = self.sec as f64;
        if matches!(self.c.scene, Scene::Storm | Scene::StormAndMains) {
            let r = if self.c.strikes_per_s > 0.0 {
                self.c.strikes_per_s
            } else {
                1.5
            };
            let mut t = self.rng.exp(r / 1.7);
            while t < 0.9 {
                let mut ts = t;
                let strokes = 1 + (self.rng.uni() * 3.0) as usize;
                for _ in 0..strokes.min(3) {
                    if ts < 0.95 {
                        let db = snr - 8.0 * self.rng.uni();
                        let ph = self.rng.uni() * 2.0 * std::f64::consts::PI;
                        add_sferic(
                            &mut out,
                            (ts * rate).round() as usize,
                            rate,
                            amp_for(db),
                            40.0,
                            0.15,
                            ph,
                        );
                        self.truth.push((t_base + ts, db));
                    }
                    ts += 0.04 + 0.04 * self.rng.uni();
                }
                t += self.rng.exp(r / 1.7);
            }
        }
        if matches!(self.c.scene, Scene::MainsOnly | Scene::StormAndMains) {
            let mr = if self.c.mains60 { 120.0 } else { 100.0 };
            let mut t = 0.0037;
            while t < 1.0 {
                let ph = self.rng.uni() * 2.0 * std::f64::consts::PI;
                add_sferic(
                    &mut out,
                    (t * rate).round() as usize,
                    rate,
                    amp_for(20.0),
                    30.0,
                    0.2,
                    ph,
                );
                self.mains_placed += 1;
                t += 1.0 / mr;
            }
        }
        let w = 2.0 * std::f64::consts::PI * self.c.cfo_hz / rate;
        for v in out.iter_mut() {
            let mut s = *v + self.rng.cgauss(NOISE_RMS);
            if self.c.cfo_hz != 0.0 {
                self.phase = (self.phase + w).rem_euclid(2.0 * std::f64::consts::PI);
                s *= Complex32::new(self.phase.cos() as f32, self.phase.sin() as f32);
            }
            *v = s;
        }
        self.sec += 1;
        self.cur = out;
        self.pos = 0;
    }
}

impl Generator for SfericsGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            if self.pos >= self.cur.len() {
                self.next();
            }
            *o = self.cur[self.pos];
            self.pos += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(c: GenConfig, secs: f64, block: usize) -> (SfericsRx, SfericsGen, Vec<f64>) {
        let mut g = SfericsGen::new(RATE, c);
        let mut rx = SfericsRx::new(RATE);
        let total = (secs * RATE) as usize;
        let mut buf = vec![Complex32::default(); block];
        let mut out = RxOutput::default();
        let mut times = Vec::new();
        let mut done = 0;
        while done < total {
            let n = block.min(total - done);
            g.generate(&mut buf[..n]);
            out.clear();
            rx.process(&buf[..n], &mut out);
            for d in &out.decodes {
                let t = d.fields.iter().find(|f| f.0 == "time_s").unwrap();
                times.push(t.1.parse::<f64>().unwrap());
            }
            for i in &out.images {
                assert!(i.is_valid());
            }
            done += n;
        }
        (rx, g, times)
    }

    /// Strikes of the truth that are found (within 1 ms), and false strikes.
    fn score(truth: &[(f64, f64)], got: &[f64], until: f64) -> (usize, usize, usize) {
        let truth: Vec<f64> = truth
            .iter()
            .map(|t| t.0)
            .filter(|&t| t > 0.6 && t < until - 0.6)
            .collect();
        let found = truth
            .iter()
            .filter(|&&t| got.iter().any(|&g| (g - t).abs() < 1e-3))
            .count();
        let false_ = got
            .iter()
            .filter(|&&g| g > 0.6 && g < until - 0.6)
            .filter(|&&g| !truth.iter().any(|&t| (g - t).abs() < 1e-3))
            .count();
        (truth.len(), found, false_)
    }

    #[test]
    fn storm_counts_strikes_at_30_db() {
        let (rx, g, times) = run(GenConfig::default(), 12.0, 4096);
        let (n, found, false_) = score(&g.truth, &times, 12.0);
        assert!(n > 8, "{n}");
        assert_eq!(found, n, "{times:?} {:?}", g.truth);
        assert_eq!(false_, 0);
        assert!(rx.det.flashes > 0 && rx.det.flashes <= rx.det.strikes);
    }

    #[test]
    fn storm_at_18_db_with_offset() {
        // strikes 10 .. 18 dB peak over the noise; the 32 us smoothing takes about 3 dB off the peak of a 40 us
        // sferic, so the strikes of 13 dB and more cross the 10 dB threshold
        let c = GenConfig {
            snr_db: 18.0,
            cfo_hz: 12_345.0,
            seed: 3,
            ..GenConfig::default()
        };
        let (_rx, g, times) = run(c, 12.0, 4096);
        let strong: Vec<(f64, f64)> = g.truth.iter().copied().filter(|t| t.1 >= 13.5).collect();
        let (n, found, _) = score(&strong, &times, 12.0);
        assert!(n >= 5, "{n}");
        assert!(found * 10 >= n * 9, "{found} of {n}");
        // every detection is a real strike (of any strength)
        let (_, _, false_) = score(&g.truth, &times, 12.0);
        assert_eq!(false_, 0);
    }

    #[test]
    fn noise_only_gives_no_strike() {
        let c = GenConfig {
            scene: Scene::Quiet,
            ..GenConfig::default()
        };
        let (rx, _, times) = run(c, 6.0, 4096);
        assert!(times.is_empty(), "{times:?}");
        assert!(rx.det.floor_db().is_some());
    }

    #[test]
    fn mains_train_is_ignored() {
        for mains60 in [false, true] {
            let c = GenConfig {
                scene: Scene::StormAndMains,
                mains60,
                ..GenConfig::default()
            };
            let (rx, g, times) = run(c, 10.0, 4096);
            assert!(rx.det.mains_active());
            assert!(rx.det.mains as f64 > 0.8 * g.mains_placed as f64 - 150.0);
            let (n, found, _) = score(&g.truth, &times, 10.0);
            assert!(found * 10 >= n * 7, "{found} of {n}");
            // nearly all counted impulses are real strikes
            assert!(
                times.len() <= g.truth.len() + 20,
                "{} {}",
                times.len(),
                g.truth.len()
            );
        }
    }

    #[test]
    fn block_sizes_give_the_same_strikes() {
        let a = run(GenConfig::default(), 4.0, 4096).2;
        let b = run(GenConfig::default(), 4.0, 37).2;
        let c = run(GenConfig::default(), 1.2, 1).2;
        assert!(!a.is_empty());
        assert_eq!(a, b);
        assert_eq!(&a[..c.len()], &c[..]);
    }

    #[test]
    fn bad_input_does_not_panic() {
        let mut rx = SfericsRx::new(RATE);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut r = Rng::new(9);
        let v: Vec<Complex32> = (0..300_000)
            .map(|i| match i % 7 {
                0 => Complex32::new(f32::NAN, 0.0),
                1 => Complex32::new(f32::INFINITY, 1e30),
                _ => Complex32::new(r.gauss() as f32 * 1e6, 0.0),
            })
            .collect();
        rx.process(&v, &mut out);
        rx.set_param("threshold_db", "15").unwrap();
        assert!(rx.set_param("threshold_db", "99").is_err());
        assert!(rx.set_param("nope", "1").is_err());
        let _ = rx.status();
        rx.reset();
    }

    #[test]
    fn storm_trend() {
        let mut s = StormTrend::default();
        // five minutes of weak strikes then five of strong, more frequent ones: approaching
        for i in 0..20 {
            s.add(f64::from(i) * 15.0, 12.0);
        }
        for i in 0..40 {
            s.add(300.0 + f64::from(i) * 7.0, 20.0);
        }
        assert_eq!(s.update(600.0), StormPhase::Approaching);
        let mut r = StormTrend::default();
        for i in 0..40 {
            r.add(f64::from(i) * 7.0, 20.0);
        }
        for i in 0..10 {
            r.add(300.0 + f64::from(i) * 30.0, 12.0);
        }
        assert_eq!(r.update(600.0), StormPhase::Receding);
        assert_eq!(StormTrend::default().update(10.0), StormPhase::None);
    }
}
