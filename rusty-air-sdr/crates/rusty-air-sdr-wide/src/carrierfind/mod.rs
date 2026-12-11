// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Carrier finder for "decode the whole span". Port of the C++
//! `dsp/carrierfind.cpp` (the `CarrierFinder`; the C++ `Channelizer` is
//! [`crate::channel::ChannelPath`] here).
//!
//! From the power spectrum of the span, the finder finds the carriers that
//! are on a channel raster (12.5 kHz, 25 kHz, 6.25 kHz or any step). It
//! keeps each carrier while it is on the air and for a hold time after it
//! stops. Nothing here knows a protocol.
//!
//! ```text
//! span samples -> windowed FFT, averaged -> power in each raster cell
//! -> noise floor per cell (a low percentile of the cells near it, kept
//!    near the floor of the span, smoothed over time)
//! -> threshold with hysteresis (on above floor + on_db, stays above
//!    floor + off_db; a known channel gets prior_db off)
//! -> not a carrier: the skirt of a strong neighbour, a line (reject_tones)
//! -> one signal on two adjacent cells is one carrier (merge_split)
//! -> tracked carriers: a carrier that drifts into the next cell keeps its
//!    id; a new one must stay above the threshold for debounce_sec
//! -> at most max_carriers (active and strong first)
//! ```
//!
//! Frequencies are in Hz from the centre of the span. The raster is
//! `grid_origin_hz + k * step_hz`.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

mod setup;
mod update;

use setup::{db, lin};

/// Settings of the finder (the C++ `CarrierCfg`).
#[derive(Debug, Clone, PartialEq)]
pub struct CarrierCfg {
    /// Channel raster, Hz.
    pub step_hz: f64,
    /// A channel centre is at `grid_origin_hz + k * step_hz`.
    pub grid_origin_hz: f64,
    /// A cell must be this far above the noise floor to be a carrier.
    pub on_db: f64,
    /// It is quiet only below this (hysteresis).
    pub off_db: f64,
    /// A carrier stays tracked this long after it stops.
    pub hold_sec: f64,
    /// It must stay above the threshold this long before it is reported.
    pub debounce_sec: f64,
    /// And reach this SNR at least once in that time.
    pub min_snr_db: f64,
    /// Most carriers at the same time.
    pub max_carriers: usize,
    /// One spectrum estimate covers this much signal.
    pub avg_sec: f64,
    /// A cell this far below a neighbour is the skirt of the neighbour.
    pub skirt_db: f64,
    /// The outer part of the span (filter roll-off) is not searched.
    pub edge_frac: f64,
    /// The noise floor of a cell comes from this many cells on each side (0: one floor).
    pub local_cells: usize,
    /// Time constant of the noise floor.
    pub floor_sec: f64,
    /// One signal on two adjacent cells is one carrier.
    pub merge_split: bool,
    /// A carrier that moved into the next cell keeps its id.
    pub track_drift: bool,
    /// A line without modulation is not a carrier.
    pub reject_tones: bool,
    /// Known channels, Hz from the span centre.
    pub prior_hz: Vec<f64>,
    /// Their threshold is this much lower.
    pub prior_db: f64,
    /// Search only the known channels.
    pub prior_only: bool,
}

/// One tracked carrier.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Carrier {
    /// Stays the same while it is tracked; never used again.
    pub id: u32,
    /// Centre, Hz from the span centre (the measured centroid).
    pub hz: f64,
    /// The raster cell centre.
    pub cell_hz: f64,
    /// Power in the cell, dB full scale.
    pub level_db: f64,
    /// Above the noise floor in the same width.
    pub snr_db: f64,
    /// Occupied width (bins more than 6 dB above the floor).
    pub width_hz: f64,
    /// Above the threshold now.
    pub active: bool,
    /// On a known channel.
    pub prior: bool,
    /// Seconds since it was first reported.
    pub age_sec: f64,
    /// Seconds since it was last active.
    pub idle_sec: f64,
}

#[derive(Debug, Clone)]
struct Track {
    c: Carrier,
    above_sec: f64,
    peak_snr: f64,
    reported: bool,
}

/// The carrier finder (see the module text).
pub struct CarrierFinder {
    cfg: CarrierCfg,
    rate: f64,
    noise_db: f64,
    nfft: usize,
    fill: usize,
    n_avg: usize,
    avg_target: usize,
    win: Vec<f32>,
    acc: Vec<f64>,
    buf: Vec<Complex32>,
    work: Vec<Complex32>,
    fft: Option<Arc<dyn Fft<f32>>>,
    trk: Vec<Track>,
    cars: Vec<Carrier>,
    removed: Vec<u32>,
    floor_db: Vec<f64>,
    floor_kmin: i64,
    excl: Vec<(f64, f64)>,
    next_id: u32,
    cap: usize,
    keep: u32,
    updates: u64,
    noise_init: bool,
}

#[cfg(test)]
mod tests;
