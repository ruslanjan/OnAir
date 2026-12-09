// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Spots from outside the station: DX cluster and Reverse Beacon Network
//! lines, POTA and SOTA JSON, PSK Reporter XML, the split that a DX station
//! asks for, the mode guess, and the spot book that merges all sources.
//! This module does not touch the network (see [`crate::cluster`] for the
//! telnet client). Port of `core/src/ham/ham_spots.cpp`.

use crate::adif::civil;
use crate::band::band_name_for;

mod book;
mod parse;

pub use book::{hhmm, parse_pota_spots, parse_psk_reporter_xml, parse_sota_spots, parse_split};
pub(crate) use parse::call_like;
use parse::{grid_like, number};
pub use parse::{iso_utc, parse_cluster_line, segment_at, spot_mode_guess};

/// Where a spot came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum SpotSrc {
    Own = 0,
    #[default]
    Cluster = 1,
    Rbn = 2,
    Pota = 3,
    Sota = 4,
    PskReporter = 5,
}

/// One spot.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtSpot {
    pub src: SpotSrc,
    /// The station spotted.
    pub call: String,
    /// Who spotted it.
    pub spotter: String,
    pub freq_hz: f64,
    /// "CW", "FT8", "SSB"... ("" when not known).
    pub mode: String,
    pub comment: String,
    /// Unix seconds.
    pub utc: f64,
    /// dB; -99 when not known.
    pub snr: i32,
    pub wpm: i32,
    /// POTA park / SOTA summit and its name.
    pub reference: String,
    pub ref_name: String,
    pub grid: String,
    pub spotter_grid: String,
}

/// Use of a band-plan segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SegUse {
    Cw,
    Narrow,
    All,
    Beacon,
    Satellite,
    Fm,
}

/// The usual FT8 and FT4 dials (MHz) of each band.
pub const FT_DIALS: &[(&str, f64, f64)] = &[
    ("160m", 1.840, 1.840),
    ("80m", 3.573, 3.575),
    ("60m", 5.357, 0.0),
    ("40m", 7.074, 7.0475),
    ("30m", 10.136, 10.140),
    ("20m", 14.074, 14.080),
    ("17m", 18.100, 18.104),
    ("15m", 21.074, 21.140),
    ("12m", 24.915, 24.919),
    ("10m", 28.074, 28.180),
    ("6m", 50.313, 50.318),
    ("2m", 144.174, 144.170),
];

/// One row of the spot book.
#[derive(Debug, Clone, PartialEq)]
pub struct SpotRow {
    pub s: ExtSpot,
    pub spotters: u32,
}

/// Most rows kept.
pub const MAX_SPOTS: usize = 5000;

/// Every source together, newest first.
#[derive(Debug, Clone)]
pub struct SpotBook {
    pub max_age_sec: f64,
    /// A spot of the same call, band and source within this time replaces the older one.
    pub merge_sec: f64,
    v: Vec<SpotRow>,
}

#[cfg(test)]
mod tests;
