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
use rusty_air_sdr_core::{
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

mod detector;
mod rx;

pub use detector::*;
pub use rx::*;

#[cfg(test)]
mod tests;
