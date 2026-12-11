// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Backup and restore of the user's data. Port of core/src/backup/backup.cpp
//! (without the encrypted secrets, see the README).
//!
//! The archive (`.onairbackup`) is an ordinary zip whose entries are stored
//! (not compressed), so any zip tool opens it:
//! * `manifest.txt`: the format, the app version, the items and the files;
//! * `data/<path>`: files from the data folder.
//!
//! The reader refuses compressed or encrypted entries (a zip bomb needs
//! compression), zip64, duplicate or unsafe names, sizes over the limits, a
//! bad CRC, and overlapping or out-of-range offsets. A restore writes only
//! the files of the manifest, only inside the data folder, never code
//! (libraries, scripts, executables, the plugin folders), each file
//! atomically.

use crate::util;
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

mod restore;
mod zip;

pub use restore::{
    auto_backup_due, auto_backup_name, auto_backups_to_delete, check_manifest, check_version,
    compare_versions, create, extract_to, is_auto_backup_name, list_data, open, plan_restore,
};
pub use zip::{
    find_item, item_of_path, parse_manifest, restorable_path, safe_rel_path, write_manifest,
    zip_pack, zip_unpack,
};

pub const FORMAT: i32 = 1;
pub const EXT: &str = ".onairbackup";
pub const MANIFEST: &str = "manifest.txt";

/// One thing the user can tick.
#[derive(Debug, Clone, Copy)]
pub struct ItemDef {
    pub id: &'static str,
    pub label: &'static str,
    /// Paths relative to the data folder: "dir/" is the whole folder,
    /// "*.ext" the files of the data folder itself with that extension.
    pub paths: &'static [&'static str],
}

/// What can be backed up (the files of this crate's data folder).
pub const CATALOG: [ItemDef; 5] = [
    ItemDef {
        id: "memories",
        label: "Memories and frequency lists",
        paths: &["memories.json", "memory-lists.json", "frequencies.json"],
    },
    ItemDef {
        id: "presets",
        label: "Presets",
        paths: &["presets.json", "*.onairpreset", "presets/"],
    },
    ItemDef {
        id: "bandplans",
        label: "Your band plans",
        paths: &["bandplans/"],
    },
    ItemDef {
        id: "history",
        label: "Decode history and sessions",
        paths: &["history/", "sessions.jsonl"],
    },
    ItemDef {
        id: "packs",
        label: "Data pack records (not the pack files)",
        paths: &["packs/"],
    },
];

/// One file of an archive.
#[derive(Debug, Clone, PartialEq)]
pub struct Entry {
    pub name: String,
    pub data: Vec<u8>,
}

/// Limits of the reader.
#[derive(Debug, Clone, Copy)]
pub struct Limits {
    pub max_entries: usize,
    pub max_entry_bytes: u64,
    pub max_total_bytes: u64,
    pub max_name_len: usize,
}

/// What is in a backup.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Manifest {
    pub format: i32,
    pub app: String,
    pub created: String,
    pub secrets: bool,
    /// (id, files, bytes)
    pub items: Vec<(String, u64, u64)>,
    /// (name, bytes, item)
    pub files: Vec<(String, u64, String)>,
}

/// Merge keeps what exists and adds what is missing; Replace writes the
/// archive's copy over it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Merge,
    Replace,
}

/// One step of a restore.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanOp {
    pub name: String,
    pub write: bool,
    pub existed: bool,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ExtractReport {
    pub written: usize,
    pub skipped: usize,
    pub errors: Vec<String>,
}

#[cfg(test)]
mod tests;
