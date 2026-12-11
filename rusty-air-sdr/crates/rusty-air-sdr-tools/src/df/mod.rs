// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Direction finding with a coherent receiver of several channels (as the
//! KrakenSDR): array shapes, snapshot covariance, bearing estimators
//! (Bartlett, Capon, MUSIC, root-MUSIC, correlative interferometer), element
//! calibration, beamforming, confidence and circular statistics.
//!
//! The algorithms are the textbook ones (Bartlett 1948, Capon 1969, Schmidt
//! 1986 MUSIC, Barabell 1983 root-MUSIC, Shan / Wax / Kailath 1985 spatial
//! smoothing, forward-backward averaging), written from the start.
//! Bearings are degrees clockwise from the north of the array (x = east,
//! y = north, metres).
//!
//! [`position`]: position fixes from bearing lines.

pub mod position;

use num_complex::Complex64 as Cd;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

mod estimate;
mod matrix;

pub use estimate::{
    apply_calibration, apply_calibration_samples, beam_weights, beamform, estimate,
    estimate_calibration, estimate_sources, root_music, simulate,
};
use matrix::inverse;
pub use matrix::{
    ang_diff, circ_mean, circ_resultant, circ_std, covariance, eigh, forward_backward, solve,
    spatial_smooth, steering, wrap180, wrap360,
};

pub const C: f64 = 299_792_458.0;
const D2R: f64 = PI / 180.0;

/// An antenna array.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Array {
    /// Element positions (m): x east, y north.
    pub pos: Vec<[f64; 2]>,
    /// A uniform linear array (root-MUSIC and spatial smoothing need it).
    pub is_ula: bool,
    pub spacing: f64,
}

/// A square complex matrix, row major.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CMat {
    pub n: usize,
    pub a: Vec<Cd>,
}

/// The mean of the last `window` bearings, with weights.
#[derive(Debug, Clone)]
pub struct BearingAverager {
    win: usize,
    b: std::collections::VecDeque<f64>,
    w: std::collections::VecDeque<f64>,
}

// ------------------------------------------------------------------ estimators

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Method {
    Bartlett,
    Capon,
    Music,
    Interferometer,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Options {
    pub method: Method,
    /// MUSIC signal subspace size (0: estimate with MDL).
    pub sources: usize,
    pub forward_backward: bool,
    /// ULA sub-array size for spatial smoothing (0: none).
    pub smoothing: usize,
    pub grid_step_deg: f64,
    /// Diagonal loading for Capon (fraction of the mean eigenvalue).
    pub loading: f64,
    /// Added to each result (north of the array against true north).
    pub compass_offset_deg: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Peak {
    pub bearing_deg: f64,
    pub value: f64,
}

#[derive(Debug, Clone, Default)]
pub struct DfResult {
    pub bearings: Vec<f64>,
    /// Normalised to a maximum of 1.
    pub spectrum: Vec<f64>,
    /// Strongest first, interpolated between grid points.
    pub peaks: Vec<Peak>,
    pub bearing_deg: f64,
    /// Strongest peak against the second (dB, at most 40).
    pub psl_db: f64,
    /// Largest eigenvalue / trace: 1 for one clean source, 1/N for noise.
    pub coherence: f64,
    /// 0..1, from the coherence and the PSL.
    pub confidence: f64,
    pub eigenvalues: Vec<f64>,
    pub sources_used: usize,
}

#[cfg(test)]
mod tests;
