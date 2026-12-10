// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Frequency list formats of other programs, the import preview with merge
//! rules, "My lists" (the groups of the bank) and the built-in lists. Port of
//! core/src/channels/memory_formats.cpp.
//!
//! Formats:
//! * OnAir JSON and OnAir CSV ([`crate::memory`]).
//! * SDR++ Frequency Manager JSON:
//!   `{"lists":{name:{"bookmarks":{name:{frequency,bandwidth,mode}}}}}`
//!   (mode 0 NFM, 1 WFM, 2 AM, 3 DSB, 4 USB, 5 CW, 6 LSB, 7 RAW).
//! * SDR# `frequencies.xml`: `<MemoryEntry>` with IsFavourite, Name,
//!   Frequency (Hz), DetectorType, Shift, FilterBandwidth, GroupName, Notes.
//! * A plain frequency CSV: `Group,Name,Frequency (Hz),Mode,Bandwidth (Hz),
//!   Comment` (columns found by name, in any order).
//! * CHIRP CSV (`Location,Name,Frequency,Duplex,Offset,Tone,...`).
//!
//! What a format cannot hold is kept in the memory's options (`duplex`,
//! `offsetHz`, `tone`, `rToneHz`, `cToneHz`, `dtcs`, `tstepKHz`, `demod`,
//! `location`), so a round trip through CHIRP or SDR# keeps a repeater tone.

use crate::memory::{
    DupPolicy, LoadReport, MEMORY_CAP, Memory, MemoryAdd, MemoryBank, MemoryQuery, col_key,
    freq_mhz_text, parse_freq,
};
use crate::util::{csv_cell, csv_rows, delim_of, num_text};
use serde_json::Value;
use std::collections::BTreeMap;

mod formats;
mod import;

pub(crate) use formats::parse_sdrpp;
pub use formats::xml_escape;
use formats::{
    blank, demod_by_key, demod_from_chirp, demod_of, header_map, hz_from_mhz, parse_sdr_csv,
    parse_sharp, set_demod, write_sdr_csv, write_sdrpp, write_sharp,
};
pub use import::{apply_import, detect, parse_list, preview_import, write_list};

/// A list format.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ListFormat {
    #[default]
    Unknown,
    RustyAirSdrJson,
    RustyAirSdrCsv,
    SdrppJson,
    SdrSharpXml,
    SdrCsv,
    ChirpCsv,
}

struct Demod {
    key: &'static str,
    sdrpp: i64,
    sharp: &'static str,
    chirp: &'static str,
}

const DEMODS: [Demod; 9] = [
    Demod {
        key: "nfm",
        sdrpp: 0,
        sharp: "NFM",
        chirp: "NFM",
    },
    Demod {
        key: "wfm",
        sdrpp: 1,
        sharp: "WFM",
        chirp: "WFM",
    },
    Demod {
        key: "am",
        sdrpp: 2,
        sharp: "AM",
        chirp: "AM",
    },
    Demod {
        key: "dsb",
        sdrpp: 3,
        sharp: "DSB",
        chirp: "DSB",
    },
    Demod {
        key: "usb",
        sdrpp: 4,
        sharp: "USB",
        chirp: "USB",
    },
    Demod {
        key: "cw",
        sdrpp: 5,
        sharp: "CW",
        chirp: "CW",
    },
    Demod {
        key: "lsb",
        sdrpp: 6,
        sharp: "LSB",
        chirp: "LSB",
    },
    Demod {
        key: "raw",
        sdrpp: 7,
        sharp: "RAW",
        chirp: "RAW",
    },
    Demod {
        key: "fm",
        sdrpp: 0,
        sharp: "NFM",
        chirp: "FM",
    },
];

// ---------------------------------------------------------------- plain CSV

const SDR_CSV_HEADER: &str = "Group,Name,Frequency (Hz),Mode,Bandwidth (Hz),Comment";

// ---------------------------------------------------------------- CHIRP

const CHIRP_HEADER: &str = "Location,Name,Frequency,Duplex,Offset,Tone,rToneFreq,cToneFreq,DtcsCode,DtcsPolarity,RxDtcsCode,CrossMode,Mode,TStep,Skip,Power,Comment,URCALL,RPT1CALL,RPT2CALL,DVCODE";

// ---------------------------------------------------------------- import preview

/// What to do with a row that the bank has already (same frequency and mode).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MergeRule {
    /// Add every row.
    #[default]
    KeepBoth,
    /// Leave such rows out.
    KeepExisting,
    /// The file's settings replace the bank's (id, order, created and the
    /// favourite flag stay).
    Replace,
    /// The bank keeps what it has; its empty fields come from the file; tags
    /// are joined.
    FillEmpty,
}

#[derive(Debug, Clone)]
pub struct ImportRow {
    pub m: Memory,
    pub duplicate: bool,
    pub existing_id: u64,
    /// The user may untick a row.
    pub take: bool,
}

#[derive(Debug, Clone, Default)]
pub struct ImportPreview {
    pub format: ListFormat,
    pub rows: Vec<ImportRow>,
    pub fresh: usize,
    pub duplicates: usize,
    pub rep: LoadReport,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImportResult {
    pub added: usize,
    pub merged: usize,
    pub left: usize,
}

// ---------------------------------------------------------------- My lists

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ListInfo {
    pub name: String,
    pub enabled: bool,
}

/// The lists (= the groups of the bank): enabled or not, and their order.
#[derive(Debug, Clone, Default)]
pub struct ListSet {
    v: Vec<ListInfo>,
    pub keep_empty: bool,
}

#[cfg(test)]
mod tests;
