// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Memories: the frequencies a user keeps, with the mode and the receiver
//! settings they were stored with. Port of the C++ `MemoryBank`
//! (core/src/channels/memory_bank.cpp, memory_io.cpp); the files are the
//! same, so a C++ `memories.json` or CSV opens here.
//!
//! JSON (`memories.json`, version 1):
//! `{"format":"rusty-air-sdr-memories","version":1,"memories":[{...}]}`. Every field
//! but `freqHz` is optional; unknown fields and entries without a usable
//! frequency are skipped. A file cut short loads as far as it can.
//!
//! CSV: a header row naming the columns ([`CSV_COLUMNS`]), comma or
//! semicolon delimited, RFC 4180 quoting; `options` is `key=value;key=value`
//! with `%3B`, `%3D`, `%25` for those characters. A file without a header is
//! read as `frequency,name` lines.

use crate::util::{self, csv_cell, csv_rows, delim_of};
use serde_json::Value;
use std::collections::BTreeMap;
use std::path::Path;

mod bank;
mod csv;
mod freq;

pub use csv::recall;
use csv::{as_f64, entry_json, nz, opt_enc, salvage_json};
pub(crate) use csv::{col_key, entry_from, from_csv};
use freq::lower;
pub use freq::{freq_mhz_text, has_word, parse_freq};

/// File version written.
pub const FILE_VERSION: u32 = 1;
/// The most memories a bank holds.
pub const MEMORY_CAP: usize = 10_000;

/// One memory.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Memory {
    /// Stable inside one bank; not written to files.
    pub id: u64,
    pub name: String,
    pub freq_hz: u64,
    /// The mode id ("ais", "fm" ...).
    pub mode: String,
    pub sub_id: String,
    /// The C++ mode family number (-1: none); kept for the round trip.
    pub family: i32,
    pub std_mode: i32,
    /// 0: automatic.
    pub sample_rate_hz: f64,
    pub bandwidth_hz: f64,
    pub radio: String,
    pub has_gain: bool,
    pub lna: i32,
    pub vga: i32,
    pub amp: bool,
    pub gain_db: f64,
    /// Mode options as key = value.
    pub options: BTreeMap<String, String>,
    pub group: String,
    /// Words separated by commas.
    pub tags: String,
    pub notes: String,
    /// 0xRRGGBB, 0: none.
    pub colour: u32,
    /// Unix seconds; 0: never.
    pub last_used: i64,
    pub created: i64,
    pub favourite: bool,
    /// Part of the memory scan.
    pub scan: bool,
    pub dwell_sec: f64,
}

/// The order of a view.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MemorySort {
    #[default]
    Manual,
    Name,
    Frequency,
    LastUsed,
    Group,
    Mode,
}

/// A filter of the bank. Empty fields match everything.
#[derive(Debug, Clone, Default)]
pub struct MemoryQuery {
    /// Name, notes, tags, group, mode, or a frequency in MHz ("162.4").
    pub text: String,
    pub lo_hz: u64,
    /// 0: no upper limit.
    pub hi_hz: u64,
    /// One tag (whole word, case-insensitive).
    pub tag: String,
    pub mode: String,
    pub group: String,
    pub favourites_only: bool,
}

/// What [`MemoryBank::add`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MemoryAdd {
    Added,
    Duplicate,
    Full,
}

/// An entry with the same frequency and mode: add anyway, replace its
/// settings, or leave the bank alone.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DupPolicy {
    #[default]
    Keep,
    Update,
    Skip,
}

/// What a load or an import read.
#[derive(Debug, Clone, Default)]
pub struct LoadReport {
    pub loaded: usize,
    pub skipped: usize,
    pub log: Vec<String>,
    /// Set when nothing at all could be read.
    pub error: Option<String>,
}

/// The memories, in the user's order.
#[derive(Debug, Clone)]
pub struct MemoryBank {
    v: Vec<Memory>,
    next_id: u64,
}

/// The RustyAirSDR CSV columns, in order.
pub const CSV_COLUMNS: [&str; 23] = [
    "name",
    "frequency_mhz",
    "mode",
    "sub_id",
    "family",
    "std",
    "sample_rate_hz",
    "bandwidth_hz",
    "radio",
    "lna",
    "vga",
    "amp",
    "gain_db",
    "group",
    "tags",
    "notes",
    "colour",
    "last_used",
    "created",
    "favourite",
    "scan",
    "dwell_s",
    "options",
];

// ------------------------------------------------------------------ recall

/// What a recall changes. The app (or a test) implements it; the order of
/// the calls is the contract: the mode first (the options and gains belong
/// to it), then the options, the gains, the sample rate, and the frequency
/// last.
pub trait MemoryHost {
    /// The mode is in this program.
    fn has_mode(&self, mode: &str) -> bool;
    /// Err: refused, with the reason.
    fn set_mode(&mut self, m: &Memory) -> Result<(), String>;
    fn set_option(&mut self, key: &str, value: &str);
    fn set_gains(&mut self, m: &Memory);
    fn set_sample_rate(&mut self, hz: f64);
    fn set_frequency(&mut self, hz: u64);
}

/// What a recall did.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RecallResult {
    pub ok: bool,
    pub mode_changed: bool,
    pub note: String,
}

#[cfg(test)]
mod tests;
