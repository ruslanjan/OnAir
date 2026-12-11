// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RF fingerprint of one NFM, WFM or AM transmitter.
//!
//! Measured from the channel of one carrier (mixed to 0 Hz by [`Channel`]):
//! * the carrier offset (lag-1 phase estimator) and its warm-up drift,
//! * the keying transient: rise time, overshoot, start-up chirp, settling
//!   time (the carrier must come on inside the capture),
//! * FM: the audio deviation, the pre-emphasis tilt, mains hum; WFM: the
//!   19 kHz pilot level, its exact frequency and its phase jitter; AM: the
//!   modulation depth,
//! * spurs and the I/Q image from a wideband spectrum ([`WidePsd`]).
//!
//! [`Library`] keeps named fingerprints; [`compare`] gives a similarity of
//! 0..100. The oscillator error of the receiver adds to each offset.

use crate::util::{Cf, fft};
use num_complex::Complex64 as Cd;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

mod analyse;
mod compare;
mod dsp;

pub use analyse::analyse;
pub use compare::{compare, fingerprint_clip};
use dsp::{highpass_box, kay, lowpass, pct, rms, tilt_of, tone_amp};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Kind {
    #[default]
    Nfm,
    Wfm,
    Am,
}

// ------------------------------------------------------------------ Channel

/// Mixes the carrier at `offset_hz` (from the capture centre) to 0 Hz and
/// decimates to a few times the channel width. Streaming.
#[derive(Debug, Clone)]
pub struct Channel {
    out_rate: f64,
    theta: f64,
    noise_lag1: f64,
    dec: usize,
    taps: Vec<Cf>,
    hist: Vec<Cf>,
    ph: f64,
    skip: usize,
}

// ------------------------------------------------------------------ features

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Spur {
    pub off_hz: f64,
    pub dbc: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Features {
    pub valid: bool,
    pub kind: Kind,
    pub tuned_hz: f64,
    pub rate: f64,
    pub duration_s: f64,
    pub cfo_hz: f64,
    pub cfo_std_hz: f64,
    pub drift_hz_per_s: f64,
    pub snr_db: f64,
    /// The known oscillator error of the receiver (0: unknown).
    pub rx_ppm: f64,
    pub carrier_only: bool,
    /// FM: audio deviation (Hz). AM: depth in percent.
    pub dev_rms_hz: f64,
    pub dev_p95_hz: f64,
    pub tilt_db_oct: f64,
    pub tilt_valid: bool,
    /// 50, 60, 100, 120 Hz (0: not significant).
    pub hum: [f64; 4],
    pub pilot: bool,
    pub pilot_dev_hz: f64,
    pub pilot_err_hz: f64,
    pub pilot_jitter_deg: f64,
    pub transient: bool,
    pub rise_us: f64,
    pub overshoot_pct: f64,
    pub chirp_hz: f64,
    pub settle_ms: f64,
    pub spur_valid: bool,
    pub rx_offset_hz: f64,
    pub spurs: Vec<Spur>,
    pub image_dbc: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Options {
    pub kind: Kind,
    pub tuned_hz: f64,
    /// 0: the default of the kind (NFM 300 Hz, WFM 500 Hz, AM 2 %).
    pub carrier_only_dev_hz: f64,
    /// [`Channel::noise_lag1`].
    pub noise_lag1: f64,
    /// Channel noise power when known; 0: estimated.
    pub noise_floor_pow: f64,
}

// ------------------------------------------------------------------ wideband spectrum

/// Decayed Welch spectrum of the wideband capture, for spurs and the I/Q
/// image.
#[derive(Debug, Clone)]
pub struct WidePsd {
    rate: f64,
    alpha: f64,
    win: Vec<f64>,
    p: Vec<f64>,
    discard: usize,
    skip_seg: usize,
    last_pow: f64,
    norm: f64,
    acc: Vec<Cf>,
    segs: usize,
}

// ------------------------------------------------------------------ compare

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Part {
    pub name: String,
    /// Normalised distance.
    pub d: f64,
    pub w: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Match {
    /// 0..100.
    pub score: f64,
    pub weight: f64,
    pub parts: Vec<Part>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MatchOptions {
    /// Receiver drift allowance for the carrier offset.
    pub cfo_tol_hz: f64,
}

// ------------------------------------------------------------------ library

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Entry {
    pub name: String,
    pub note: String,
    /// Unix seconds.
    pub created: i64,
    pub f: Features,
}

/// Named fingerprints, kept as JSON.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Library {
    pub items: Vec<Entry>,
}

#[cfg(test)]
mod tests;
