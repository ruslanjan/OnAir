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

/// The folder name of RustyAirSDR in the user's and the system's folders. The
/// C++ OnAir SDR uses "OnAir", so both programs can run side by side.
pub const APP_DIR: &str = "RustyAirSDR";
/// The environment variable that sets the data folder.
pub const DATA_DIR_ENV: &str = "RUSTYAIRSDR_DATA_DIR";

/// The data folder (decode history, sessions, memories, presets...):
/// `RUSTYAIRSDR_DATA_DIR` when set (Android sets it), else `Data` in the
/// user's RustyAirSDR folder (`~/RustyAirSDR/Data`, beside `Recordings`),
/// where the user can find and back up the files.
///
/// Older versions kept it in the system's hidden data folder
/// (`%APPDATA%\RustyAirSDR\data`, `~/.local/share/rustyairsdr`). At the first
/// call that folder is moved to the new place, once. When the move fails
/// (another drive, no rights) or there is no home folder, the old folder
/// stays in use.
pub fn default_root() -> PathBuf {
    if let Some(d) = std::env::var_os(DATA_DIR_ENV).filter(|d| !d.is_empty()) {
        return PathBuf::from(d);
    }
    static ROOT: std::sync::OnceLock<PathBuf> = std::sync::OnceLock::new();
    ROOT.get_or_init(|| {
        let home = std::env::var_os("HOME")
            .or_else(|| std::env::var_os("USERPROFILE"))
            .map(PathBuf::from)
            .filter(|h| h.is_absolute() && h.parent().is_some());
        let old = directories::ProjectDirs::from("", "", APP_DIR).map(|p| p.data_dir().to_owned());
        pick_root(home.as_deref(), old.as_deref())
    })
    .clone()
}

/// The data folder for a home folder and the old system data folder; moves
/// the old folder when the new one does not exist yet.
pub fn pick_root(home: Option<&std::path::Path>, old: Option<&std::path::Path>) -> PathBuf {
    let Some(home) = home else {
        return old.map_or_else(|| PathBuf::from("rustyairsdr-data"), |o| o.to_owned());
    };
    let new = home.join(APP_DIR).join("Data");
    if let Some(old) = old
        && !new.exists()
        && old.is_dir()
    {
        let moved = new.parent().is_some_and(|p| std::fs::create_dir_all(p).is_ok())
            && std::fs::rename(old, &new).is_ok();
        if !moved {
            return old.to_owned();
        }
    }
    new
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

#[cfg(test)]
mod root_tests {
    use super::*;

    #[test]
    fn data_moves_to_the_user_folder_once() {
        let t = util::TempDir::new("root");
        let (home, old) = (t.path().join("home"), t.path().join("appdata/data"));
        std::fs::create_dir_all(old.join("history")).unwrap();
        std::fs::write(old.join("history/2026-12-11.jsonl"), "{}\n").unwrap();
        std::fs::create_dir_all(&home).unwrap();
        let new = pick_root(Some(&home), Some(&old));
        assert_eq!(new, home.join("RustyAirSDR/Data"));
        assert!(new.join("history/2026-12-11.jsonl").is_file());
        assert!(!old.exists());
        // later starts: the new folder, nothing moves
        std::fs::create_dir_all(&old).unwrap();
        assert_eq!(pick_root(Some(&home), Some(&old)), new);
        assert!(old.exists());
        // no old folder (a new install)
        let home2 = t.path().join("home2");
        assert_eq!(pick_root(Some(&home2), Some(&t.path().join("none"))), home2.join("RustyAirSDR/Data"));
        // no home folder: the old place
        assert_eq!(pick_root(None, Some(&old)), old);
    }
}
