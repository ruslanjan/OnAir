// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The logbook: every QSO with all its ADIF fields, edit and delete with
//! undo, dupe check, search, ADIF import and export, awards (DXCC, WAS,
//! grids, CQ zones), statistics and the worked-before index. Port of
//! `core/src/ham/ham_log.cpp`.

use crate::adif::{self, LogQso, adif_date, mode_class};
use crate::band::{
    band_name_for, band_order, base_call, from_maidenhead, great_circle, grid_valid,
};
use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::path::Path;

mod awards;
mod confirm;
mod logbook;

use awards::matches;
pub use awards::{award_key, award_table, log_stats};
pub use confirm::{MergeResult, QslSource, QslSummary, merge_confirmations, qsl_summary};
#[cfg(test)]
use logbook::tidy;

/// Fills in DXCC, country, continent and zones of a QSO that does not have them.
pub type Enrich = Box<dyn Fn(&mut LogQso) + Send>;

#[derive(Debug, Clone)]
struct Step {
    before: Vec<(usize, LogQso)>,
    after: Vec<(usize, LogQso)>,
    label: String,
}

/// The result of an ADIF import.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImportResult {
    pub added: usize,
    pub dupes: usize,
    pub bad: usize,
}

/// Most undo steps kept.
const MAX_UNDO: usize = 200;

/// The logbook.
#[derive(Default)]
pub struct Logbook {
    q: Vec<LogQso>,
    undo: Vec<Step>,
    redo: Vec<Step>,
    next_id: u64,
    /// Set by the app: the prefix database.
    pub enrich: Option<Enrich>,
}

// ---- awards ----

/// The awards that the logbook tracks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Award {
    Dxcc,
    Was,
    Grid,
    Cqz,
}

/// The 50 US states.
pub const US_STATES: &[&str] = &[
    "AL", "AK", "AZ", "AR", "CA", "CO", "CT", "DE", "FL", "GA", "HI", "ID", "IL", "IN", "IA", "KS",
    "KY", "LA", "ME", "MD", "MA", "MI", "MN", "MS", "MO", "MT", "NE", "NV", "NH", "NJ", "NM", "NY",
    "NC", "ND", "OH", "OK", "OR", "PA", "RI", "SC", "SD", "TN", "TX", "UT", "VT", "VA", "WA", "WV",
    "WI", "WY",
];

/// Worked ('W') or confirmed ('C').
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mark {
    #[default]
    None,
    Worked,
    Confirmed,
}

#[derive(Debug, Clone, Default)]
pub struct AwardRow {
    pub key: String,
    /// The country name for DXCC.
    pub label: String,
    pub any: Mark,
    pub by_band: BTreeMap<String, Mark>,
    /// "CW" / "PHONE" / "DIGI".
    pub by_class: BTreeMap<String, Mark>,
}

#[derive(Debug, Clone, Default)]
pub struct AwardTable {
    pub rows: Vec<AwardRow>,
    /// The bands that occur, in frequency order.
    pub bands: Vec<String>,
    pub worked: usize,
    pub confirmed: usize,
    pub total: usize,
    /// band -> (worked, confirmed).
    pub per_band: BTreeMap<String, (usize, usize)>,
}

// ---- statistics ----

#[derive(Debug, Clone, Default)]
pub struct LogStats {
    pub qsos: usize,
    pub calls: usize,
    pub dxcc: usize,
    pub grids: usize,
    pub confirmed: usize,
    pub per_band: BTreeMap<String, usize>,
    pub per_mode: BTreeMap<String, usize>,
    pub per_cont: BTreeMap<String, usize>,
    /// UTC hour -> QSOs.
    pub per_hour: BTreeMap<u32, usize>,
    pub first_utc: f64,
    pub last_utc: f64,
    /// The longest distance (needs both locators).
    pub best_km: f64,
    pub best_call: String,
    /// QSOs in the hour before the newest one.
    pub qso_per_hour_last: usize,
}

// ---- worked before ----

/// What the decode list shows for a call.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DecodeMarks {
    pub worked_call: bool,
    pub worked_call_band: bool,
    pub new_dxcc: bool,
    pub new_dxcc_band: bool,
    pub new_grid: bool,
    pub new_grid_band: bool,
}

/// The worked-before index.
#[derive(Debug, Clone, Default)]
pub struct WorkedIndex {
    call: HashSet<String>,
    call_band_mode: HashSet<String>,
    dxcc: HashSet<String>,
    dxcc_band: HashSet<String>,
    grid: HashSet<String>,
    grid_band: HashSet<String>,
}

#[cfg(test)]
mod tests;
