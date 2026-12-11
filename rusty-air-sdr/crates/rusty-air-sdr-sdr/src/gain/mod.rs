// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Gain helpers (port of `core/src/source/gain.cpp` and `optimise.cpp`):
//! the split of a total gain over the HackRF stages, the ADC level verdict,
//! the automatic gain control that keeps the ADC level in a healthy window,
//! the gain sweep that keeps the setting with the best SNR, and the signal
//! optimiser that tries one knob at a time.
//!
//! [`SoftAgc`] joins them for a driver: it measures the samples that `read`
//! gives and says when to change the gain of a radio without an AGC of its own.

use rusty_air_sdr_core::Complex32;

mod auto;
mod optimise;

pub use auto::{gain_for_total, generic_gain, measure};

/// The three HackRF gain stages (generic radios: one gain in `vga`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GainSetting {
    /// 0..40 dB in 8 dB steps.
    pub lna: i32,
    /// 0..62 dB in 2 dB steps.
    pub vga: i32,
    /// The +14 dB RF amplifier. A sensitive part: only the user switches it,
    /// nothing in this module turns it on or off.
    pub amp: bool,
}

/// ADC level statistics of a block of samples.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SignalStats {
    /// Largest |I| or |Q|, full scale 1.
    pub peak: f32,
    pub rms_dbfs: f32,
    /// Part of the samples within 1/128 of full scale.
    pub clip_fraction: f32,
}

/// The verdict on the ADC level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdcStatus {
    NoSignal,
    Low,
    Good,
    High,
    Overload,
}

/// The converter of a radio: its bits set what counts as "low".
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Adc {
    /// 8 (HackRF, RTL-SDR) .. 16.
    pub bits: i32,
    /// The radio's level does not follow its gain (Airspy HF+): never "low".
    pub compensated: bool,
}

/// Settings of [`AutoGain`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AutoGainConfig {
    pub target_dbfs: f64,
    pub low_dbfs: f64,
    pub high_dbfs: f64,
    /// Wait after each change before judging again (s).
    pub settle_sec: f64,
    pub max_step_db: f64,
    /// > 0: one overall gain of 0..generic_max_db instead of the HackRF stages.
    pub generic_max_db: i32,
    pub adc: Adc,
}

/// Keeps the ADC level in a healthy window (about -16 dBFS rms, no clipping).
#[derive(Debug, Clone)]
pub struct AutoGain {
    pub cfg: AutoGainConfig,
    rms: f64,
    peak: f64,
    clip: f64,
    last: f64,
    changed_at: f64,
    init: bool,
}

/// One measurement for [`GainSweep`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SweepSample {
    pub snr_db: f64,
    pub locked: bool,
    pub clip: f32,
    pub rms: f32,
    pub peak: f32,
}

/// One tried setting of a sweep and what it gave.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepEntry {
    pub g: GainSetting,
    /// RF state (-1: none).
    pub rf: i32,
    pub snr_db: f64,
    pub rms: f32,
    pub clip: f32,
    pub n: i32,
    pub done: bool,
    pub overload: bool,
}

/// Tries a set of gain settings and keeps the one with the best SNR (without
/// a lock: the ADC level nearest -16 dBFS).
#[derive(Debug, Clone, Default)]
pub struct GainSweep {
    e: Vec<SweepEntry>,
    idx: i32,
    t0: f64,
    active: bool,
    best: GainSetting,
    best_rf: i32,
    snr_sum: f64,
    rms_sum: f64,
    clip_max: f64,
    n_snr: i32,
    n_all: i32,
    pub adc: Adc,
}

/// One knob the optimiser may turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum OptCandidate {
    Gain(f64),
    Rate(f64),
    Bandwidth(f64),
}

/// The settings the optimiser works on.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct OptSettings {
    pub gain_db: f64,
    pub rate_hz: f64,
    pub bw_hz: f64,
}

/// One measurement of the current settings.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct OptMeasure {
    pub score: f64,
    pub locked: bool,
    pub overload: bool,
}

/// Tries one knob at a time against the best so far (port of `SignalOptimiser`).
#[derive(Debug, Clone, Default)]
pub struct SignalOptimiser {
    c: Vec<OptCandidate>,
    start: OptSettings,
    cur: OptSettings,
    best: OptSettings,
    min_gain: f64,
    best_score: f64,
    start_score: f64,
    i: usize,
    active: bool,
    done: bool,
    improved: bool,
    saw_overload: bool,
    any_locked: bool,
    got_start: bool,
}

/// Automatic gain in software for a radio without its own AGC: `read` passes
/// its samples to [`SoftAgc::feed`], which says when the gain must change.
#[derive(Debug, Clone)]
pub struct SoftAgc {
    pub agc: AutoGain,
    pub gain: GainSetting,
    t0: std::time::Instant,
    acc: Vec<Complex32>,
    block: usize,
}

#[cfg(test)]
mod tests;
