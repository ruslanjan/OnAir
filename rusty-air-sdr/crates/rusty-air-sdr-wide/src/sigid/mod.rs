// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signal identification: what is this carrier? Port of the core of the
//! C++ `sig_ident.cpp`.
//!
//! From a stretch of complex samples [`identify`] measures the signal's
//! centre and widths (-3 dB, -20 dB, 99 %), its SNR, whether it is
//! continuous or bursty (duty, burst length, burst period), the modulation
//! class (carrier, AM, FM, 2FSK / 4FSK / GMSK from the FM discriminator,
//! BPSK / QPSK / 8PSK / QAM from the lines of `(x/|x|)^n`, OFDM from the
//! cyclic prefix, pulses), the symbol rate (lines of `|x|^2` and of the
//! discriminator) and the FSK deviation. Then it scores each row of the
//! table ([`known::signatures`]) with the same rules as the C++ code, looks
//! for the POCSAG and AIS frame syncs, and turns the scores into
//! probabilities with a reject option ("unknown").
//!
//! [`find_regions`] lists the signals of a span, strongest first.
//! [`identify_at`] / [`identify_all`] are the one way every caller (the
//! identifier panel, the scan) names a signal of a radio's span.
//! `identify` is a pure function; the panel runs it on the worker thread.

pub mod known;

use known::{Known, Signature, Sync, signatures};
use rustfft::FftPlanner;
use rusty_air_sdr_core::{Complex32, ModeId};
use std::f64::consts::PI;

mod afsk;
mod features;
mod gsm;
mod identify;
mod psd;
mod score;
mod signal;
mod text;
mod verify;

use afsk::{afsk_spacing, afsk_test};
use features::{
    count_word, fsk_test, gate, ofdm_test, pi4_test, power_lines, related, smooth, snap,
};
pub use features::{find_regions, identify, region_at};
use gsm::{GSM_RATE, gsm_test};
use identify::identify_impl;
pub use psd::capture_seconds;
use psd::{find_line, kmeans, lin, median, power_spec, psd, quantile, rate_line};
use score::{calibrate, score};
pub use signal::{identify_all, identify_at, identify_region, identify_signal};
use text::{headline, summary};
pub use text::{hz_text, rate_text, to_text};
pub use verify::{MAX_TRIES, identify_verified, verify};

/// The modulation classes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mod {
    #[default]
    Unknown = 0,
    Noise,
    Carrier,
    Am,
    Fm,
    Fsk2,
    Fsk4,
    Gmsk,
    Bpsk,
    Qpsk,
    Pi4Dqpsk,
    Psk8,
    Qam,
    Ofdm,
    Chirp,
    Pulse,
}

/// What was measured.
#[derive(Debug, Clone, Default)]
pub struct Features {
    pub valid: bool,
    /// When not valid: what was wrong.
    pub why: String,
    /// The signal's centre from the samples' centre (the middle of its 99 % band), Hz.
    pub centre_hz: f64,
    /// The same in RF.
    pub rf_hz: f64,
    pub bw3_hz: f64,
    pub bw20_hz: f64,
    /// 99 % occupied bandwidth.
    pub obw_hz: f64,
    pub snr_db: f64,
    pub power_db: f64,
    /// Share of the time the signal is on (1: continuous).
    pub duty: f64,
    pub bursts: usize,
    pub burst_ms: f64,
    /// Start-to-start spacing of regular bursts, else 0.
    pub burst_period_ms: f64,
    pub capture_sec: f64,
    /// E|s|^4 / (E|s|^2)^2 without the noise: 1 constant envelope, 2 Gaussian.
    pub env_kurt: f64,
    /// A line at the centre over the signal's own spectrum, dB.
    pub carrier_db: f64,
    /// The strongest line of (x/|x|)^1, ^2, ^4, ^8 over the median, dB, and where.
    pub line_db: [f64; 4],
    pub line_hz: [f64; 4],
    pub module: Mod,
    /// Symbols per second, 0 = none found.
    pub sym_rate: f64,
    pub sym_line_db: f64,
    /// 2 or 4 for FSK.
    pub fsk_levels: usize,
    /// FSK levels, lowest first, Hz.
    pub dev_hz: [f64; 4],
    pub dev_spread: f64,
    /// OFDM: useful symbol length and the cyclic prefix correlation.
    pub ofdm_tu_sec: f64,
    pub ofdm_corr: f64,
    /// A 19 kHz pilot in the FM discriminator.
    pub fm_pilot: bool,
    /// Audio FSK: the two tones on the FM carrier, Hz (0: none).
    pub afsk_hz: [f64; 2],
    /// GSM: the signal's correlation with itself one TDMA frame (4.615 ms)
    /// and one slot later (0 ..= 1; 0: it does not repeat like GSM).
    pub gsm_frame: f64,
    pub gsm_slot: f64,
}

/// One candidate.
#[derive(Debug, Clone, Default)]
pub struct Candidate {
    pub name: String,
    /// The mode that decodes it, if the port has one.
    pub mode: Option<ModeId>,
    pub family: String,
    /// 0 ..= 100, the raw evidence.
    pub score: f64,
    /// 0 ..= 1: the probability that this is the signal.
    pub confidence: f64,
    /// One line per rule that moved the score.
    pub evidence: Vec<String>,
    pub sync_hits: usize,
    pub sync_tried: bool,
    /// The frames its decoder read from the capture ([`verify`]); None: not tried.
    pub decodes: Option<usize>,
    /// The row's description ("4FSK 4800 Bd, ...").
    pub why: String,
    /// 0 hand-written, 1 measured on its test signal, 2 the mode list only.
    pub source: u8,
}

/// Nothing fits well / several fit about the same / one stands out.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Verdict {
    #[default]
    Unknown,
    Ambiguous,
    Likely,
}

/// The answer.
#[derive(Debug, Clone, Default)]
pub struct IdResult {
    pub f: Features,
    /// Best first; only those that score something.
    pub cands: Vec<Candidate>,
    /// "4FSK, 4800 Bd, +-648 / +-1944 Hz, 9.6 kHz wide, continuous".
    pub summary: String,
    pub verdict: Verdict,
    /// One line for the panel.
    pub headline: String,
    /// Time the identification took, ms.
    pub ms: f64,
}

/// Options of [`identify`].
#[derive(Debug, Clone, Copy, Default)]
pub struct Options {
    /// The RF frequency of the samples' centre (a candidate's band counts).
    pub rf_hz: f64,
    /// The region from the samples' centre; lo == hi: the strongest signal.
    pub lo_hz: f64,
    pub hi_hz: f64,
}

/// A signal in a span, as the spectrum shows it (Hz from the samples' centre).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Region {
    pub lo_hz: f64,
    pub hi_hz: f64,
    pub centre_hz: f64,
    pub bw_hz: f64,
    pub snr_db: f64,
    pub power_db: f64,
}

#[derive(Debug, Clone, Copy, Default)]
struct Line {
    hz: f64,
    db: f64,
    ok: bool,
}

// ---------------------------------------------------------------- spectrum and regions

struct Psd {
    /// dB, DC in the middle.
    db: Vec<f64>,
    bin_hz: f64,
    floor_db: f64,
    /// The floor inside the radio's passband (finding signals in a span).
    band_floor_db: f64,
}

// ---------------------------------------------------------------- the steps

struct Work {
    y: Vec<Complex32>,
    fsd: f64,
    on: Vec<bool>,
    core: Vec<bool>,
    runs: Vec<(usize, usize)>,
    noise: f64,
    d: Vec<f32>,
    ds: Vec<f32>,
    p: [Vec<f64>; 4],
}

const B0: f64 = -3.42;
const B1: f64 = 3.23;
const B2: f64 = 5.09;
const B3: f64 = 7.64;
const UNKNOWN_BELOW: f64 = 0.30;
const LIKELY_FROM: f64 = 0.60;

#[cfg(test)]
mod mode_tests;
#[cfg(test)]
mod tests;
