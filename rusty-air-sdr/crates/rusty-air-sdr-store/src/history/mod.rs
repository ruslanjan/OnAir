// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decode history on disk: one JSON lines file per UTC day
//! (`history/2026-12-09.jsonl`), one decode per line, and an index
//! (`history/index.json`) with the size, the count, the time span and the
//! modes of each day file. A query reads only the day files that can hold a
//! match.
//!
//! Damage: a line that does not parse is skipped and counted (it never stops
//! the reading). A file that ends inside a line (a crash) gets a line break
//! before the next append, so only that one line is lost. An index that does
//! not agree with the files (size, missing files) is made again from the
//! files.
//!
//! This module does the file work only; [`crate::store`] runs it on the store
//! thread.

use crate::util::{self, DAY_MS};
use rusty_air_sdr_core::{Decode, ModeId};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::io::{BufRead, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

mod files;
mod query;

use files::is_zero;
pub use files::day_files;
pub use query::{for_each_match, query};

/// One stored decode (one line of a day file).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Record {
    /// Time of the decode, UTC milliseconds.
    pub t: i64,
    /// Mode id ("ais").
    pub mode: String,
    /// The session the decode belongs to (0: none).
    #[serde(default, skip_serializing_if = "is_zero")]
    pub sess: u64,
    /// Frequency the receiver was tuned to (centre + offset), Hz.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hz: Option<f64>,
    /// The one-line summary.
    pub s: String,
    /// The fields of the decode.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub f: Vec<(String, String)>,
    /// Latitude and longitude in degrees.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pos: Option<(f64, f64)>,
}

/// What the index knows about one day file.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DayInfo {
    pub bytes: u64,
    pub count: u64,
    pub first: i64,
    pub last: i64,
    /// Records per mode.
    pub modes: BTreeMap<String, u64>,
    /// Lines that did not parse.
    #[serde(default)]
    pub damaged: u64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
struct IndexFile {
    version: u32,
    days: BTreeMap<String, DayInfo>,
}

/// A search of the history. Empty fields match everything.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Query {
    /// Words that must all be in the summary, the fields or the mode
    /// (case-insensitive).
    pub text: String,
    /// Mode id, exact.
    pub mode: String,
    /// UTC milliseconds; 0 = open.
    pub since: i64,
    pub until: i64,
    /// Only the decodes of this session (0 = any).
    pub session: u64,
    /// Only decodes with a position.
    pub pos_only: bool,
    /// Most records to return, and how many matches to skip first.
    pub limit: usize,
    pub offset: usize,
    /// Oldest first instead of newest first.
    pub oldest_first: bool,
}

/// The answer to a [`Query`].
#[derive(Debug, Clone, Default)]
pub struct Page {
    pub records: Vec<Record>,
    /// All matches (also those past the limit).
    pub total: usize,
    /// Day files read.
    pub files_read: usize,
    /// Lines that did not parse in the files read.
    pub damaged: u64,
}

/// How long the history is kept.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Retention {
    /// Days to keep (0: no age limit).
    pub max_days: u32,
    /// Size cap of all day files together, bytes (0: no cap). The oldest
    /// days go first; the newest day is always kept.
    pub max_bytes: u64,
}

/// The history folder: day files and the index.
pub struct History {
    dir: PathBuf,
    days: BTreeMap<i64, DayInfo>,
    index_dirty: bool,
}

struct Matcher {
    words: Vec<String>,
    /// Words that can be found in the raw JSON line before it is parsed.
    raw: Vec<Vec<u8>>,
    q: Query,
}

#[cfg(test)]
mod tests;
