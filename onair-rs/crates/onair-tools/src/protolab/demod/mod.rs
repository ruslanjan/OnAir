// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Protocol Lab: the channeliser, the burst finder, the demodulators, the
//! baud-rate estimate and the bit slicer with a clock that follows the
//! transitions.

use crate::util::{Cf, c64};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

mod baud;
mod bursts;

pub use baud::{estimate_baud, slice_bits};
pub(crate) use bursts::pctf;
pub use bursts::{channelise, demodulate, find_bursts};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Demod {
    #[default]
    Auto,
    Ook,
    Fsk2,
    Fsk4,
    Psk2,
    Psk4,
    Fm,
    Am,
}

/// A sample range `[start, end)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct Burst {
    pub start: usize,
    pub end: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BurstParams {
    /// A pause shorter than this does not split a packet.
    pub min_gap_sec: f64,
    /// Shorter bursts are noise.
    pub min_len_sec: f64,
    /// Between the noise floor (0) and the strong level (1).
    pub threshold: f64,
}

/// A demodulated burst: one channel (two for QPSK).
#[derive(Debug, Clone, Default)]
pub struct Soft {
    pub a: Vec<f32>,
    pub b: Vec<f32>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct BaudEstimate {
    /// 0: not found.
    pub baud: f64,
    /// 0..1: how well the intervals are whole multiples of one symbol.
    pub quality: f64,
    /// A second opinion.
    pub from_autocorr: f64,
    /// Samples of smoothing that gave the cleanest intervals.
    pub smoothing: usize,
}

#[derive(Clone, Copy)]
struct Run {
    level: i32,
    len: f64,
}
