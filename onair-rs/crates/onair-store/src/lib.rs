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

/// The data folder: `ONAIR_DATA_DIR` when set, else the system's data folder
/// for OnAir (`~/.local/share/onair` on Linux), else `./onair-data`.
pub fn default_root() -> PathBuf {
    if let Some(d) = std::env::var_os("ONAIR_DATA_DIR").filter(|d| !d.is_empty()) {
        return PathBuf::from(d);
    }
    directories::ProjectDirs::from("dev", "on-air", "OnAir")
        .map(|p| p.data_dir().to_owned())
        .unwrap_or_else(|| PathBuf::from("onair-data"))
}

/// The cache folder (the system may clean it): the system's cache folder for
/// OnAir, else `<root>/cache`.
pub fn default_cache(root: &std::path::Path) -> PathBuf {
    if std::env::var_os("ONAIR_DATA_DIR").is_some_and(|d| !d.is_empty()) {
        return root.join("cache");
    }
    directories::ProjectDirs::from("dev", "on-air", "OnAir")
        .map(|p| p.cache_dir().to_owned())
        .unwrap_or_else(|| root.join("cache"))
}
