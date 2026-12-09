// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Receiver frequency self-calibration: measure the oscillator error of the
//! radio (ppm) against references of known frequency, and give the number
//! for the "ppm" setting of the radio.
//!
//! Sign: a positive ppm means that the clock of the radio runs fast, and a
//! signal shows below its true frequency. One oscillator sets the LO and the
//! sample clock, thus a tone of true frequency `fnom` shows at
//! `fnom / (1 + ppm 1e-6)`: `ppm = (fnom / measured - 1) * 1e6`.
//!
//! Parts: [`ToneMeter`] (a steady carrier in IQ), [`FmPilotMeter`] (the 19 kHz
//! stereo pilot of an FM station), [`from_freq_error`] (an error that another
//! decoder measured), [`combine`], [`Store`] (history per radio serial),
//! [`Wizard`] (the stages of the dialog), [`LiveCal`] (the live feed), and the
//! helpers of the calibration dialog: [`fit_tone_by_phase`], [`PpmAverager`],
//! [`check_ppm`], [`quick_check`], [`DriftTrack`] and the reference lists.

use crate::util::{Cf, fft};
use num_complex::Complex64 as Cd;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;

mod drift;
mod live;
mod meters;
#[cfg(feature = "engine")]
mod tap;
#[cfg(feature = "engine")]
pub use tap::{CalibrateHandle, CalibrateStatus, CalibrateTap};

pub use drift::{
    all_references, am_carrier, atsc_channels, check_ppm, dab_blocks, dvbt_channels,
    fit_tone_by_phase, fm_channels, gsm_channels, measure_clip, quick_check, time_carriers,
};
use live::fit_stage;
pub use live::{apply_ppm, parabolic_peak, peak_bin, ppm_from_observed};
pub use meters::{atsc_pilot_hz, combine, from_cell, from_freq_error, from_gps_carrier};
use meters::{clean, wrap_pi};

/// One measurement of the clock error.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Estimate {
    pub valid: bool,
    /// The error of the radio (positive: the clock is fast).
    pub ppm: f64,
    /// 1-sigma of `ppm` (without the error of the reference itself).
    pub sigma_ppm: f64,
    /// Signal time used.
    pub seconds: f64,
    /// Tone power against the noise in the block bandwidth (rough).
    pub snr_db: f64,
    /// Which reference.
    pub source: String,
}

// ------------------------------------------------------------------ ToneMeter

/// A steady tone in IQ (or in a real signal). `expected_hz`: where the tone
/// is in the baseband for a perfect clock (nominal - centre); `center_hz`:
/// the tuning of the radio; `search_ppm`: the largest error to look for.
#[derive(Debug, Clone)]
pub struct ToneMeter {
    fs: f64,
    exp: f64,
    ctr: f64,
    nom: f64,
    search_ppm: f64,
    dec: usize,
    fsd: f64,
    block_sec: f64,
    block_len: usize,
    acq_len: usize,
    up_acc: Cd,
    down_acc: Cd,
    prev_down: Cd,
    rot: Cd,
    step_rot: Cd,
    dec_n: usize,
    have_first: bool,
    mix_n: u64,
    mix_step: f64,
    ph: f64,
    seconds: f64,
    acquired: bool,
    fine: f64,
    acq: Vec<Cd>,
    blk: Cd,
    blk_n: usize,
    z: Vec<Cd>,
}

/// The most block sums that a meter keeps (at 50 ms a block: about 14 hours).
const MAX_BLOCKS: usize = 1 << 20;

// ------------------------------------------------------------------ FM pilot

/// The 19 kHz stereo pilot of an FM station. Baseband IQ centred on the
/// station, at least 76 kHz.
#[derive(Debug, Clone)]
pub struct FmPilotMeter {
    tone: ToneMeter,
    fs: f64,
    prev: Cf,
}

// ------------------------------------------------------------------ Store

/// One measurement in the history of a radio.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Entry {
    pub serial: String,
    pub utc: f64,
    pub ppm: f64,
    pub sigma_ppm: f64,
    /// -999: not known.
    pub temp_c: f64,
    pub source: String,
}

/// The history of each radio, as text lines (the same format as the C++
/// file: serial, utc, ppm, sigma, temperature, source; tab separated).
#[derive(Debug, Clone, Default)]
pub struct Store {
    e: Vec<Entry>,
}

// ------------------------------------------------------------------ LiveCal

/// The kind of live reference.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LiveKind {
    /// An FM station: mixed to the centre, filtered to about 200 kHz, and
    /// the stereo pilot measured.
    FmStation,
    /// A steady carrier (an ATSC pilot, a beacon, a test oscillator).
    Carrier,
}

/// The live feed of the calibration dialog: raw blocks from the radio (any
/// rate, any centre). A change of rate or centre starts again.
#[derive(Debug, Clone)]
pub struct LiveCal {
    kind: LiveKind,
    hz: f64,
    rate: f64,
    center: f64,
    fm: Option<FmPilotMeter>,
    tone: Option<ToneMeter>,
    taps: Vec<f32>,
    hist: Vec<Cf>,
    dec: usize,
    phase: usize,
    rot: Cd,
    step: Cd,
    n: u64,
    seconds: f64,
}

// ------------------------------------------------------------------ Wizard

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Stage {
    Idle,
    Searching,
    Integrating,
    Done,
    Failed,
}

/// The stages of the calibration dialog.
#[derive(Debug, Clone)]
pub struct Wizard {
    target: f64,
    give_up: f64,
    progress: f64,
    stage: Stage,
    res: Estimate,
}

/// The result of [`fit_tone_by_phase`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ToneFit {
    pub valid: bool,
    /// The tone frequency minus `approx_hz`.
    pub offset_hz: f64,
    pub sigma_hz: f64,
    pub snr_db: f64,
}

/// Inverse-variance running mean. The sigma of the mean is the larger of the
/// formal one and the scatter of the samples.
#[derive(Debug, Clone, Copy, Default)]
pub struct PpmAverager {
    n: usize,
    sw: f64,
    swx: f64,
    swxx: f64,
    sw2: f64,
}

/// Does the radio have a TCXO?
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Tcxo {
    Unknown,
    No,
    Yes,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sanity {
    pub accepted: bool,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuickVerdict {
    Good,
    Warm,
    Off,
}

#[derive(Debug, Clone, PartialEq)]
pub struct QuickResult {
    pub verdict: QuickVerdict,
    pub delta_ppm: f64,
    pub text: String,
}

/// The drift graph: a point every `interval` seconds, the slope by weighted
/// least squares.
#[derive(Debug, Clone)]
pub struct DriftTrack {
    dur: f64,
    iv: f64,
    t: Vec<f64>,
    p: Vec<f64>,
    s: Vec<f64>,
}

// ------------------------------------------------------------------ references

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RefKind {
    FmPilot,
    Carrier,
    DecoderOffset,
    GsmFcch,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RefChannel {
    pub group: String,
    pub label: String,
    /// The absolute frequency to compare against (FM: the station carrier).
    pub nominal_hz: f64,
    pub kind: RefKind,
    /// Not a main carrier: the error of the transmitter adds in.
    pub sub_carrier: bool,
    pub note: String,
}

#[cfg(test)]
mod tests;
