// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF beacon detection. Port of core/src/hfbeacon/hfbeacon_dsp.cpp.
//!
//! Stage 1 is a Hann-windowed FFT of N samples without overlap (N the largest power of two <= rate / 1500): bin k of
//! successive frames is the signal around fc + k * rate / N at 1500 .. 3000 Hz. Stage 2 takes 32 of those samples per
//! watched bin, hops 16, and makes a 32 point spectrum. For each beacon the power of the three bins at its frequency is
//! compared with a low quantile of the other bins (the local noise floor): x = (S3 - 3 Nb) / Nb, and
//! SNR(100 Hz) = x * gain / 32 * rate1 / 100, gain = 1.5 / (the Hann passband shape at the tone's place in the bin).
//! Beacons of one kind are then told from random carriers by their keying:
//!  - NCDXF/IARU: the 10 s slot of the band gives the beacon; the callsign must be keyed and the first dash (100 W) seen;
//!    the four dash windows give the power steps.
//!  - single letters: the on/off runs are fitted to the Morse of the marker (unit from the short gaps), two clean repeats.
//!  - Long Dashes: runs of 2.2 .. 3.6 s repeating at the 27 s cycle (or in step with another frequency's dash).
//!  - carriers (user entries): steady energy.

use super::list::{
    BAND_NAMES, Beacon, Kind, NCDXF_SLOT_SEC, band_index_of, morse_of, ncdxf_beacon_at, search_of,
};
use crate::common::{FftPlan, clean, great_circle};
use rusty_air_sdr_core::Complex32;
use std::collections::{HashMap, VecDeque};

const KM: usize = 32;
const KHOP: usize = 16;
const RING_CAP: usize = 4096;
const SNR_DASH: f64 = 1.0;
const DAY: f64 = 86_400.0;

/// The mean of n unit exponentials over the expected value of their r-th smallest (1-based).
fn rank_to_mean(n: usize, r: usize) -> f64 {
    let e: f64 = (0..r).map(|i| 1.0 / (n - i) as f64).sum();
    1.0 / e
}

/// Stage 1 passband of a Hann window at a fraction `d` of a bin from the bin centre, power relative to the centre.
fn hann_shape(d: f64) -> f64 {
    let pd = std::f64::consts::PI * d;
    let r = (if d.abs() < 1e-9 { 1.0 } else { pd.sin() / pd }) / (1.0 - d * d);
    r * r
}
fn gain_at(d: f64) -> f64 {
    1.5 / hann_shape(d)
}

/// SNR in 100 Hz from the mean excess x (in noise bins) at the stage 2 settings.
pub fn snr_from_excess(x: f64, rate1: f64, gain: f64) -> f64 {
    let v = x.max(1e-3) * gain / KM as f64 * rate1 / 100.0;
    10.0 * v.log10()
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HistPt {
    pub t: f64,
    pub snr: f32,
    pub heard: bool,
}

#[derive(Debug, Clone, Copy, Default)]
struct Run {
    t0: f64,
    dur: f64,
    on: bool,
    mean: f32,
}

#[derive(Debug, Clone, Copy)]
struct DashEv {
    t0: f64,
    snr: f32,
}

#[derive(Debug, Clone)]
struct Stat {
    last_heard: f64,
    last_energy: f64,
    snr: f32,
    conf: i32,
    steps: i32,
    step_snr: [f32; 4],
    hist: VecDeque<HistPt>,
    minute: f64,
    min_snr: f32,
    min_heard: bool,
    dash: VecDeque<DashEv>,
    note: String,
}

impl Default for Stat {
    fn default() -> Self {
        Stat {
            last_heard: 0.0,
            last_energy: 0.0,
            snr: f32::NAN,
            conf: 0,
            steps: 0,
            step_snr: [f32::NAN; 4],
            hist: VecDeque::new(),
            minute: -1.0,
            min_snr: f32::NAN,
            min_heard: false,
            dash: VecDeque::new(),
            note: String::new(),
        }
    }
}

#[derive(Debug, Clone)]
struct Meas {
    wide: bool,
    j0: usize,
    w: i32,
    kind: Kind,
    band: i32,
    bs: Vec<usize>,
    xr: Vec<f32>,
    nb: f64,
    nb_count: u64,
    on_thr: f32,
    off_thr: f32,
    on: bool,
    streak: i32,
    streak_t: f64,
    on_t0: f64,
    last_end: f64,
    on_sum: f64,
    on_cnt: i32,
    runs: VecDeque<Run>,
    first_fi: u64,
    gain: f64,
    slot_done: f64,
    carrier_t: f64,
    jlock: i32,
    x1: f32,
    x2: f32,
}

#[derive(Debug, Clone)]
struct Group {
    k: usize,
    y: [Complex32; KM],
    wr: usize,
    count: usize,
    since: usize,
    meas: Vec<usize>,
}

/// What the analyser knows of one beacon.
#[derive(Debug, Clone, Default)]
pub struct HfbState {
    pub in_span: bool,
    pub heard: bool,
    /// 0 nothing, 1 energy or a partial match, 2 identified by its keying.
    pub conf: i32,
    pub snr: f32,
    pub steps: i32,
    pub step_snr: [f32; 4],
    pub last_heard: f64,
    pub best1h: f32,
    pub best24h: f32,
    pub spark: Vec<f32>,
    pub note: String,
    pub dist_km: f64,
    pub bearing: f64,
}

#[derive(Debug, Clone, Default)]
pub struct HfbBand {
    pub name: &'static str,
    pub total: i32,
    pub in_span: i32,
    pub heard: i32,
    pub best_km: f64,
}

/// A snapshot of the analyser.
#[derive(Debug, Clone, Default)]
pub struct HfbTelemetry {
    pub configured: bool,
    pub now_utc: f64,
    pub span_lo_hz: f64,
    pub span_hi_hz: f64,
    pub channels: usize,
    pub power_db: f64,
    pub heard_now: i32,
    pub beacons: Vec<HfbState>,
    pub bands: Vec<HfbBand>,
    pub history: Vec<HistPt>,
}

/// The HF beacon analyser (usable on its own: the tests drive it directly).
pub struct Analyzer {
    list: Vec<Beacon>,
    stat: Vec<Stat>,
    meas: Vec<Meas>,
    groups: Vec<Group>,
    rate: f64,
    center: f64,
    t_start: f64,
    ppm: f64,
    clock_off: f64,
    dt: f64,
    r1: f64,
    clock_valid: bool,
    obs: Option<(f64, f64)>,
    sel: Option<usize>,
    n: usize,
    fi: u64,
    frames: u64,
    false_runs: u64,
    power_db: f64,
    w1: Vec<f32>,
    w2: [f32; KM],
    fft1: Option<FftPlan>,
    fft2: FftPlan,
    fbuf: Vec<Complex32>,
    tmp2: Vec<Complex32>,
    fpos: usize,
    configured: bool,
    all_dash: VecDeque<(usize, DashEv)>,
}

impl Default for Analyzer {
    fn default() -> Self {
        Self::new()
    }
}

mod analyzer;
mod analyzer_eval_slot;
mod analyzer_fill;
