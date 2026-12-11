// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Results store: decode history and sessions on disk, memories and the
//! frequency lists, band plans, presets, exports (CSV, JSON, KML, GPX,
//! GeoJSON), backup and restore, and offline data packs.
//!
//! Owned by the platform package `store` (see `docs/PLATFORM_PLAN.md`).
//! Everything that touches the disk for long runs on the store thread
//! ([`store::HistoryStore`]) or on a thread of the caller; the models are
//! pure and have no clock or files unless a function says so.

pub mod backup;
pub mod bandplan;
pub mod export;
pub mod freqdb;
pub mod freqdb_user;
pub mod gallery;
pub mod history;
pub mod known;
pub mod listfmt;
pub mod memory;
pub mod packs;
pub mod preset;
pub mod session;
pub mod store;
pub mod util;

pub use history::{Page, Query, Record, Retention};
pub use session::Session;
pub use store::{HistoryStore, StoreConfig, StoreFeed, StoreStats};

use std::path::PathBuf;

/// The folder name of RustyAirSDR in the system folders. Not "RustyAirSDR": the
/// C++ OnAir SDR uses that one, and both programs must run side by side.
pub const APP_DIR: &str = "RustyAirSDR";
/// The environment variable that sets the data folder.
pub const DATA_DIR_ENV: &str = "RUSTYAIRSDR_DATA_DIR";

/// The data folder: `RUSTYAIRSDR_DATA_DIR` when set, else the system's data folder
/// for RustyAirSDR (`~/.local/share/rustyairsdr` on Linux), else `./rustyairsdr-data`.
/// It is never the folder of OnAir SDR, so both programs can run side by side.
pub fn default_root() -> PathBuf {
    if let Some(d) = std::env::var_os(DATA_DIR_ENV).filter(|d| !d.is_empty()) {
        return PathBuf::from(d);
    }
    directories::ProjectDirs::from("", "", APP_DIR)
        .map(|p| p.data_dir().to_owned())
        .unwrap_or_else(|| PathBuf::from("rustyairsdr-data"))
}

/// The cache folder (the system may clean it): the system's cache folder for
/// RustyAirSDR, else `<root>/cache`.
pub fn default_cache(root: &std::path::Path) -> PathBuf {
    if std::env::var_os(DATA_DIR_ENV).is_some_and(|d| !d.is_empty()) {
        return root.join("cache");
    }
    directories::ProjectDirs::from("", "", APP_DIR)
        .map(|p| p.cache_dir().to_owned())
        .unwrap_or_else(|| root.join("cache"))
}
