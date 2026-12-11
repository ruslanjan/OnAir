// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Reception doctor: from a short IQ capture and the receiver state, says in
//! plain sentences why a mode does not decode (overload, too little signal,
//! a signal off the centre, a rate too narrow, an adjacent interferer, drops,
//! a DC spike, I/Q imbalance, a wrong mode), each with a one-click fix where
//! that is safe. Also: how far the decoder got (signal, carrier, sync, FEC),
//! when to open the doctor by itself, the clip of a failed signal, and the
//! antenna and gain coach.

use crate::util::{Cf, c64, fft};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::path::Path;

mod clips;
mod diagnose;

pub use clips::{auto_open_allowed, clip_bytes, clip_meta, coach, progress, write_clip};
pub use diagnose::diagnose;

const KN: usize = 4096;

/// A signal identifier: from the samples, the rate and the signal edges (Hz
/// from the centre), the likely mode as (mode id, name, confidence 0..1).
/// The `wide` package has one (`sig_ident`); the doctor takes it as a
/// parameter so that it does not depend on that crate.
pub type Identifier<'a> = &'a dyn Fn(&[Cf], f64, f64, f64) -> Option<(String, String, f64)>;

/// What the app knows besides the samples.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Context {
    /// Sample rate of the capture.
    pub rate_hz: f64,
    /// Width of the wanted channel (0: unknown, no width, offset or
    /// interferer checks).
    pub mode_bw_hz: f64,
    /// Where the wanted channel should sit from the centre of the capture.
    pub mode_offset_hz: f64,
    pub gain_db: f64,
    /// 0: unknown.
    pub gain_max_db: f64,
    /// A live radio (a file has no gain, drops or DC spike to fix).
    pub live: bool,
    /// The decoder is locked: only real hazards are reported.
    pub locked: bool,
    /// Samples the radio handed over, percent of its rate (-1 unknown).
    pub delivered_pct: f64,
    /// The radio side lost samples recently (USB).
    pub radio_drops: bool,
    /// The RustyAirSDR side lost samples recently.
    pub cpu_drops: bool,
    /// The current mode.
    pub mode_id: String,
    /// Run the signal identifier when nothing else explains it.
    pub identify: bool,
    pub rf_hz: f64,
    /// The radio sets its own output level whatever the gain (AirspyHF+).
    pub level_compensated: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Code {
    Clipping,
    WeakSignal,
    NoSignal,
    OffCentre,
    RateTooNarrow,
    Interferer,
    UsbDrops,
    CpuDrops,
    DcSpike,
    IqImbalance,
    WrongMode,
    LooksFine,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Fix {
    #[default]
    None,
    LowerGain,
    RaiseGain,
    ApplyOffset,
    WidenRate,
    SwitchMode,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Severity {
    Info,
    Warn,
    Bad,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Finding {
    pub code: Code,
    pub severity: Severity,
    /// One plain sentence.
    pub text: String,
    pub fix: Fix,
    /// LowerGain / RaiseGain: dB; ApplyOffset: Hz to add to the tune
    /// offset; WidenRate: the rate in Hz.
    pub value: f64,
    /// SwitchMode: the mode to open.
    pub mode_id: String,
    /// The numbers behind the sentence.
    pub a: f64,
    pub b: f64,
}

/// The numbers behind the findings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Measure {
    pub rms_dbfs: f64,
    pub peak: f64,
    pub clip_pct: f64,
    /// The median noise bin, dBFS per bin.
    pub floor_dbfs: f64,
    pub strongest_over_floor_db: f64,
    /// Centre of the strongest signal from the capture centre.
    pub strongest_hz: f64,
    pub strongest_bw_hz: f64,
    pub dc_over_db: f64,
    pub image_rej_db: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Report {
    /// The worst first; one LooksFine when nothing is wrong.
    pub findings: Vec<Finding>,
    pub m: Measure,
    pub valid: bool,
}

// ---------------------------------------------------------------- decode progress

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StageState {
    #[default]
    Unknown,
    No,
    Partial,
    Yes,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct StageInput {
    /// Samples arrive.
    pub samples: bool,
    /// The receiver's state: None not reported, 0 searching, 1 partly
    /// locked, 2 locked.
    pub sync_state: Option<u8>,
    /// Frames that passed / failed the error check, None not reported.
    pub blocks_ok: Option<u64>,
    pub blocks_bad: Option<u64>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Progress {
    pub signal: StageState,
    pub carrier: StageState,
    pub sync: StageState,
    pub fec: StageState,
    /// 0 signal, 1 carrier, 2 sync, 3 FEC: the last stage reached.
    pub furthest: Option<usize>,
}

/// Opens the doctor by itself once per mode and receiver start, when a live
/// radio has run for a while and the decoder got nowhere.
#[derive(Debug, Clone, Default)]
pub struct AutoOpen {
    since: Option<f64>,
    mode: String,
    done: bool,
}

/// No automatic opening within this time after a gain change by hand.
pub const QUIET_AFTER_GAIN_SEC: f64 = 60.0;

// ---------------------------------------------------------------- the clip of a failed signal

#[derive(Debug, Clone, Default)]
pub struct ClipInfo {
    pub rate_hz: f64,
    pub freq_hz: f64,
    pub mode_id: String,
    pub note: String,
}

/// 16 MB of ci8.
pub const MAX_CLIP_SAMPLES: usize = 8_000_000;

// ---------------------------------------------------------------- the antenna and gain coach

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Advice {
    GainDown,
    GainUp,
    GainGood,
    LnaHelps,
    NeedsAntennaForBand,
    AntennaOk,
    MoveAntenna,
    NoAdvice,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Coaching {
    pub advice: Vec<Advice>,
    /// GainDown / GainUp: how far, dB.
    pub gain_delta_db: f64,
}

#[cfg(test)]
mod tests;
