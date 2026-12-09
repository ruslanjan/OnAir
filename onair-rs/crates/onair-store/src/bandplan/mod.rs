// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Band plans: the channel rasters and allocations of a country (TV, FM,
//! DAB, AM, airband, PMR, marine, ham, ISM). Port of
//! core/src/bandplan/bandplan.cpp; the built-in plans are the C++
//! `data/bandplans/builtin.json`, compiled in. Users add their own plans
//! from CSV or JSON files (the C++ formats, docs/band-plans.md). All
//! frequencies are in Hz.

use crate::util::{self, csv_cell};
use serde_json::Value;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

mod json;
mod model;
mod registry;

use json::{header_from_json, num};
pub use json::{parse_csv, parse_json, to_json};
pub use model::validate;
use model::{band_from_json, num_field, str_field, str_list};
pub use registry::{builtin_plans, slug, to_csv};

const TOL_HZ: f64 = 5.0;
const MAX_BANDS: usize = 500;
const MAX_CHANNELS: f64 = 200_000.0;
const MAX_EXPLICIT: usize = 5000;
const MAX_FILE: usize = 4 << 20;

/// The services a band may have.
pub const SERVICES: [&str; 10] = [
    "tv", "fm", "dab", "am", "air", "pmr", "marine", "ham", "ism", "other",
];

#[derive(Debug, Clone, PartialEq, Default)]
pub struct NamedChannel {
    pub label: String,
    pub centre_hz: f64,
}

/// One channel of a band.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Channel {
    /// None: the channel has no number.
    pub number: Option<i32>,
    pub label: String,
    pub centre_hz: f64,
}

/// One band. Channels are a regular raster (`step_hz` > 0), an explicit
/// list, or neither (a plain range: a ham or ISM allocation).
#[derive(Debug, Clone, PartialEq)]
pub struct Band {
    pub name: String,
    pub service: String,
    pub start_hz: f64,
    pub end_hz: f64,
    pub step_hz: f64,
    /// Channel width (0: a point on the raster).
    pub bandwidth_hz: f64,
    /// Number of the first channel; -1: not numbered.
    pub first_channel: i32,
    /// Centre of the first channel; 0: from `start_hz`.
    pub first_centre_hz: f64,
    /// Suggested modes ("DVB-T2", "FM", "Airband" ...).
    pub modes: Vec<String>,
    pub channels: Vec<NamedChannel>,
    pub note: String,
    pub source: String,
}

/// A band plan.
#[derive(Debug, Clone, PartialEq)]
pub struct Plan {
    pub id: String,
    pub name: String,
    pub region: String,
    pub source: String,
    pub note: String,
    /// 1, 2, 3, or 0 when not known.
    pub itu_region: i32,
    /// ISO 3166 codes.
    pub countries: Vec<String>,
    /// False: some numbers or limits are not checked (see the note).
    pub verified: bool,
    pub builtin: bool,
    pub bands: Vec<Band>,
}

// ---------------------------------------------------------------- CSV

struct CsvRow {
    cells: Vec<String>,
    line: usize,
}

type Meta = Vec<(String, String)>;

// ---------------------------------------------------------------- built-in plans

/// The built-in data (the C++ `data/bandplans/builtin.json`).
pub const BUILTIN_TEXT: &str = include_str!("../../data/bandplans.json");

/// The built-in plans plus the user's (one JSON file `<id>.json` per plan
/// in the user folder, written atomically).
#[derive(Debug, Clone)]
pub struct Registry {
    plans: Vec<Plan>,
    dir: Option<PathBuf>,
    /// Files that could not be read.
    pub log: Vec<String>,
}

#[cfg(test)]
mod tests;
