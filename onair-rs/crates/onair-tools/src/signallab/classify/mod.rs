// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Stage 2: the modulation family from envelope statistics, power-law
//! spectral lines (x^n), the instantaneous-frequency histogram, a
//! cyclic-prefix autocorrelation (OFDM) and the spectral flatness. Each
//! family gets a score; the scores become confidences.

use super::channel::Burst;
use crate::util::{Cf, c64, fft, next_pow2, psd};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

mod decide;
mod features;

pub use decide::{classify, mod_features};
use features::line_score;
pub(crate) use features::segs_of;
pub use features::{inst_freq, kmeans1d, power_law_offset};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Mod {
    #[default]
    Unknown,
    Ook,
    Ask,
    Fsk,
    Msk,
    Gmsk,
    Psk,
    Qam,
    Ofdm,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ModFeatures {
    /// std / mean of |x| over the active samples.
    pub env_cv: f64,
    /// E|x|^4 / (E|x|^2)^2 (1 constant envelope, 2 complex Gaussian).
    pub env_kurt: f64,
    /// Fraction of active samples below 30 % of the strong level.
    pub low_frac: f64,
    /// Low level / high level of a two-level amplitude fit.
    pub ask2_ratio: f64,
    /// Power-law line strength for x^n, n = 1, 2, 4, 8 (index n).
    pub line: [f64; 9],
    /// Where the x^n line sits, Hz.
    pub line_hz: [f64; 9],
    /// Levels in the instantaneous-frequency histogram (2/4/8), 0 none.
    pub freq_clusters: usize,
    pub freq_levels: [f64; 8],
    /// Between- over within-cluster spread of the instantaneous frequency.
    pub freq_sep: f64,
    pub freq_sep_k: [f64; 9],
    /// Best normalised autocorrelation at an OFDM cyclic-prefix lag.
    pub cp_corr: f64,
    pub cp_lag: usize,
    /// Spectral flatness inside the band (1 = flat).
    pub flatness: f64,
    pub bw_hz: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ModGuess {
    pub modulation: Mod,
    pub order: usize,
    pub confidence: f64,
    pub why: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ModResult {
    pub f: ModFeatures,
    /// Best first; the confidences add up to at most 1.
    pub ranked: Vec<ModGuess>,
    /// FSK: peak deviation (half the outer tone spacing).
    pub deviation_hz: f64,
    /// FSK: spacing of adjacent tones.
    pub tone_spacing_hz: f64,
    /// FSK / MSK: tone spacing / symbol rate (set when the rate is known).
    pub mod_index: f64,
    /// Wide flat spectrum with no envelope structure: maybe DSSS.
    pub spread_hint: bool,
}

/// A power-law line stronger than this is real (noise peaks reach about
/// ln(N) ~ 11).
pub(crate) const K_LINE: f64 = 22.0;
/// x^8: the line is weaker, the bar lower.
pub(crate) const K_LINE8: f64 = 14.0;
