// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sweep (C++ `sweep/sweep.cpp`, `sweep_io.cpp`, `panorama.cpp`): an
//! engine tap that steps the centre frequency over a range, averages the
//! engine's spectrum frames of each step, joins the steps into one trace on
//! a fixed bin grid (rtl_power style), measures the noise floor of each step
//! and finds the signals above it.
//!
//! The C++ captured IQ and made its own FFT per step. Here the engine makes
//! the spectrum: the tap only waits for the frames of the new centre, so a
//! sweep costs no more DSP than the normal spectrum. The pure parts
//! ([`noise_floor_db`], [`find_signals`], [`flatten_hop_gains`],
//! [`SignalLog`], the CSV files, [`compare_sweeps`]) are as in the C++.

use crate::scanner::{Clock, steady_clock};
use crate::util::{civil_of_ms, days_from_civil, wall_now};
use rusty_air_sdr_core::Hz;
use rusty_air_sdr_engine::{Command, Tap, TapCtx, TapEvent, TapMask, Tuning};
use serde::{Deserialize, Serialize};
use std::sync::{Arc, Mutex};

mod analysis;
mod tap;

pub use analysis::{
    find_signals, flatten_hop_gains, from_csv, noise_floor_db, panorama_config, plan_hops, to_csv,
};
pub use tap::{compare_sweeps, freq_at, panorama_columns, signals_csv};

/// The sweep settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SweepConfig {
    pub start_hz: f64,
    pub stop_hz: f64,
    /// Bin width of the joined trace.
    pub bin_hz: f64,
    /// Fraction of the rate dropped at each edge of a step (filter roll-off).
    pub crop_frac: f64,
    /// Spectrum frames averaged per step.
    pub frames: u32,
    /// Wait after the tune is confirmed, seconds.
    pub settle_s: f64,
    /// Frames dropped after the settle time.
    pub settle_frames: u32,
    /// Remove the DC spike (the three bins round DC are interpolated).
    pub dc_skip: bool,
    /// Level-match the steps at their seams.
    pub flatten_hops: bool,
    /// Noise floor = this percentile of the bin power of a step.
    pub floor_percentile: f64,
    /// A bin is a signal this far above the floor, dB.
    pub threshold_db: f64,
    /// Sweep again and again.
    pub repeat: bool,
    /// The shortest time from the start of one sweep to the next, seconds.
    pub min_interval_s: f64,
    /// Stop after this many sweeps (0: no limit).
    pub max_sweeps: u32,
    /// Go on when no `Tuned` event comes in this time.
    pub tune_timeout_s: f64,
}

/// Most bins of one sweep.
pub const MAX_BINS: usize = 2_000_000;
/// Most steps of one sweep.
pub const MAX_HOPS: usize = 20_000;

/// The step centres of a sweep at this source rate.
#[derive(Debug, Clone, PartialEq)]
pub struct HopPlan {
    pub centers: Vec<f64>,
    /// Bins of the trace per step.
    pub bins_per_hop: usize,
    pub total_bins: usize,
    pub bin_hz: f64,
}

/// One signal found in a sweep.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Detection {
    pub freq_hz: f64,
    pub bw_hz: f64,
    pub peak_db: f32,
    pub snr_db: f32,
}

/// One whole sweep.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Sweep {
    /// Frequency of the centre of bin 0, and the bin spacing.
    pub start_hz: f64,
    pub bin_hz: f64,
    /// Unix seconds at the start.
    pub time_s: f64,
    pub elapsed_s: f64,
    pub hops: usize,
    pub bins_per_hop: usize,
    /// Frames (or FFTs) averaged per bin.
    pub averages: u32,
    pub db: Vec<f32>,
    pub floor_db: Vec<f32>,
    pub floor_overall_db: f32,
    pub signals: Vec<Detection>,
}

/// One entry of the activity log.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct SignalRecord {
    pub freq_hz: f64,
    pub bw_hz: f64,
    pub peak_db: f32,
    pub snr_db: f32,
    pub max_snr_db: f32,
    pub first_seen: f64,
    pub last_seen: f64,
    pub count: u32,
}

/// The signals seen over many sweeps.
#[derive(Debug, Clone, Default)]
pub struct SignalLog {
    rec: Vec<SignalRecord>,
}

/// Most records of the log (the oldest last-seen go first).
pub const MAX_SIGNALS: usize = 5000;

/// The difference of two sweeps of the same range (b at a's bins).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SweepDiff {
    pub delta_db: Vec<f32>,
    pub floor_change_db: f32,
    pub mean_change_db: f32,
    pub max_rise_db: f32,
    pub max_rise_hz: f64,
    pub max_fall_db: f32,
    pub max_fall_hz: f64,
}

// ---------------------------------------------------------------- the tap

/// Commands of the sweep tap.
#[derive(Debug, Clone)]
pub enum SweepCmd {
    Start(SweepConfig),
    Stop,
    ClearLog,
}

/// What the panel sees.
#[derive(Debug, Clone, Default)]
pub struct SweepStatus {
    pub running: bool,
    /// Step now / steps of a sweep.
    pub hop: usize,
    pub hops: usize,
    pub sweeps: u64,
    pub last: Option<Arc<Sweep>>,
    pub signals: Arc<Vec<SignalRecord>>,
    pub note: String,
}

/// Events of the sweep tap.
#[derive(Debug, Clone, PartialEq)]
pub enum SweepEvent {
    /// A sweep is complete.
    Done(Arc<Sweep>),
    /// A signal that was not in the log before.
    NewSignal(SignalRecord),
}

#[derive(Clone)]
pub struct SweepHandle {
    cmd: crossbeam_channel::Sender<SweepCmd>,
    events: crossbeam_channel::Receiver<SweepEvent>,
    status: Arc<Mutex<SweepStatus>>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum St {
    Idle,
    /// Waiting for the source rate (the first `Tuned` with a rate).
    NeedRate,
    Tuning {
        since: f64,
    },
    Settling {
        since: f64,
    },
    Measuring {
        frames: u32,
        used: u32,
    },
    Waiting {
        until: f64,
    },
}

/// The sweep tap (see the module text).
pub struct SweepTap {
    clock: Clock,
    cmd_rx: crossbeam_channel::Receiver<SweepCmd>,
    ev_tx: crossbeam_channel::Sender<SweepEvent>,
    shared: Arc<Mutex<SweepStatus>>,
    cfg: SweepConfig,
    plan: Option<HopPlan>,
    st: St,
    hop: usize,
    tuning: Option<Tuning>,
    before: Option<Tuning>,
    acc: Vec<f64>,
    per_cell: u32,
    cur: Sweep,
    hop_floors: Vec<f32>,
    started: f64,
    log: SignalLog,
    status: SweepStatus,
}

#[cfg(test)]
mod tests;
