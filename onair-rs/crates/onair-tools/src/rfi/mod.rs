// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Interference (RFI) hunter: watches the noise floor and the spurs of
//! repeated spectra, tells new interference from the baseline, guesses the
//! kind of source from the shape of the spectrum, and turns spectra into a
//! loud / quiet reading for a walk, with a log of readings by time and
//! (optional) position.
//!
//! The input is a [`Sweep`]: one dB value per bin. [`sweep_from_clip`] makes
//! one from captured IQ; a sweep of the `scan` package fits too. The
//! classification is a set of rules of thumb, not a measurement: it names
//! the likeliest kind with a confidence.

use crate::util::{Cf, psd};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

mod classify;
mod monitor;
mod spurs;
mod walk;

pub use classify::{classify, find_comb};
pub use spurs::{find_humps, find_spurs, sweep_from_clip};
use spurs::{median_of, near_clock, ok_sweep};
pub use walk::{iso_time, parse_nmea};

/// A spectrum: dB per bin from `start_hz` with a spacing of `bin_hz`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sweep {
    pub start_hz: f64,
    pub bin_hz: f64,
    /// Seconds since 1970 at the start.
    pub time_sec: f64,
    pub db: Vec<f32>,
    /// Noise floor per bin (may be empty: then `floor_overall_db`).
    pub floor_db: Vec<f32>,
    pub floor_overall_db: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Kind {
    #[default]
    Unknown,
    SwitchingSupply,
    LedLamp,
    Powerline,
    LoLeak,
    /// A broadcast transmitter (an FM station): not interference.
    Broadcast,
}

/// A narrow signal and its level above its surroundings.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Spur {
    pub freq_hz: f64,
    pub bw_hz: f64,
    pub level_db: f32,
}

/// A wide raised region (broadband noise).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Hump {
    pub start_hz: f64,
    pub stop_hz: f64,
    pub rise_db: f32,
    pub notches: usize,
    pub ham_notches: usize,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SpurConfig {
    pub threshold_db: f64,
    pub max_bw_hz: f64,
    pub local_window_hz: f64,
}

const HAM: [(f64, f64); 9] = [
    (1.8e6, 2.0e6),
    (3.5e6, 4.0e6),
    (7.0e6, 7.3e6),
    (10.1e6, 10.15e6),
    (14.0e6, 14.35e6),
    (18.068e6, 18.168e6),
    (21.0e6, 21.45e6),
    (24.89e6, 24.99e6),
    (28.0e6, 29.7e6),
];

/// Common reference clocks (MHz) whose harmonics leak from radios and
/// digital boards.
const CLOCKS_MHZ: [f64; 17] = [
    10.0, 12.0, 16.0, 19.2, 20.0, 24.0, 25.0, 26.0, 27.0, 30.0, 32.0, 38.4, 40.0, 48.0, 50.0,
    100.0, 125.0,
];

/// Spurs on a regular grid.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Comb {
    pub spacing_hz: f64,
    pub start_hz: f64,
    pub hits: usize,
    pub expected: usize,
    /// Indices into the given spurs.
    pub members: Vec<usize>,
}

/// One guess of a source.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Finding {
    pub kind: Kind,
    pub confidence: f32,
    pub start_hz: f64,
    pub stop_hz: f64,
    pub spacing_hz: f64,
    pub count: usize,
    pub level_db: f32,
    /// LO leak: the common clock it is a harmonic of (0: none).
    pub clock_hz: f64,
    pub ham_notches: usize,
    pub members: Vec<f64>,
}

// ------------------------------------------------------------------ monitor

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MonitorConfig {
    pub learn_sweeps: usize,
    pub confirm_sweeps: usize,
    pub clear_sweeps: usize,
    pub floor_rise_db: f64,
    pub hump_rise_db: f64,
    pub hump_min_width_hz: f64,
    pub max_history: usize,
    pub spur: SpurConfig,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FloorPoint {
    pub time: f64,
    pub floor_db: f32,
    pub delta_db: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AlertType {
    #[default]
    NewSpur,
    FloorRise,
    NewHump,
    Cleared,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Alert {
    pub kind_of_alert: AlertType,
    pub time: f64,
    pub freq_hz: f64,
    pub bw_hz: f64,
    /// dB above the baseline (floor rise: the rise).
    pub level_db: f32,
    pub kind: Kind,
    pub confidence: f32,
    pub spacing_hz: f64,
    pub count: usize,
}

#[derive(Debug, Clone, Default)]
struct Cand {
    hump: bool,
    freq_hz: f64,
    bw_hz: f64,
    level_db: f32,
    hits: usize,
    miss: usize,
    alerted: bool,
    kind: Kind,
    conf: f32,
    spacing: f64,
    count: usize,
    ham: usize,
    notch: usize,
}

/// Learns a baseline from the first sweeps, then raises alerts for new
/// spurs, new humps and a rise of the noise floor.
#[derive(Debug, Clone, Default)]
pub struct Monitor {
    cfg: MonitorConfig,
    ready: bool,
    learn: Vec<Sweep>,
    base_sweep: Sweep,
    base: Vec<f32>,
    base_spurs: Vec<Spur>,
    floor_base: f32,
    cands: Vec<Cand>,
    floor_hits: usize,
    floor_clear: usize,
    floor_alerted: bool,
    hist: VecDeque<FloorPoint>,
    log: Vec<Alert>,
    active: Vec<Finding>,
    last: Sweep,
}

// ------------------------------------------------------------------ walk

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Reading {
    pub time: f64,
    pub pos: Option<(f64, f64)>,
    /// Band power (dBFS, without the ignored signals).
    pub power_db: f32,
    /// Above the reference.
    pub level_db: f32,
    pub floor_db: f32,
    pub peak_hz: f64,
    pub peak_db: f32,
    pub kind: Kind,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct WalkConfig {
    /// The meter is full at this many dB above the reference.
    pub range_db: f64,
    pub attack: f64,
    pub decay: f64,
    pub spur: SpurConfig,
}

/// Turns sweeps into a loud / quiet meter while you walk, and logs them.
#[derive(Debug, Clone, Default)]
pub struct Walk {
    cfg: WalkConfig,
    rd: Vec<Reading>,
    ignore: Vec<Spur>,
    recent: VecDeque<f32>,
    smoothed: f32,
    min_smoothed: f32,
    reference: f32,
    meter: f32,
    manual_ref: bool,
    have: bool,
    last: Sweep,
}

/// The most readings that a walk keeps.
pub const MAX_READINGS: usize = 100_000;

/// A position from an NMEA 0183 sentence.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct GpsFix {
    pub valid: bool,
    pub lat: f64,
    pub lon: f64,
    pub sats: u32,
    /// Seconds of the UTC day (-1: none).
    pub utc_sec: f64,
}

#[cfg(test)]
mod tests;
