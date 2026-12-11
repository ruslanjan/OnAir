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
/// call its files are moved to the new place, once (the saved settings and
/// the workspaces of the app share that folder and stay there). When the
/// move fails (another drive, no rights) or there is no home folder, the old
/// folder stays in use.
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

/// What stays in the old system data folder: the window keeps the saved
/// settings there (`app.ron`, eframe's storage folder is the same folder) and
/// the app its workspaces, and both go on looking for them there.
const STAYS: [&str; 2] = ["app.ron", "workspaces"];

/// The data folder for a home folder and the old system data folder; moves
/// the store's files of the old folder when the new one does not exist yet.
pub fn pick_root(home: Option<&std::path::Path>, old: Option<&std::path::Path>) -> PathBuf {
    let Some(home) = home else {
        return old.map_or_else(|| PathBuf::from("rustyairsdr-data"), |o| o.to_owned());
    };
    let new = home.join(APP_DIR).join("Data");
    if let Some(old) = old
        && !new.exists()
        && old.is_dir()
        && !move_data(old, &new)
    {
        return old.to_owned();
    }
    new
}

/// Move every entry of `old` but [`STAYS`] into `new` (made here). False, with
/// everything back in `old`, when one of them cannot move.
fn move_data(old: &std::path::Path, new: &std::path::Path) -> bool {
    let Ok(entries) = std::fs::read_dir(old) else {
        return false;
    };
    let names: Vec<_> = entries
        .flatten()
        .map(|e| e.file_name())
        .filter(|n| !STAYS.iter().any(|s| n.eq_ignore_ascii_case(s)))
        .collect();
    if std::fs::create_dir_all(new).is_err() {
        return false;
    }
    for (i, n) in names.iter().enumerate() {
        if std::fs::rename(old.join(n), new.join(n)).is_err() {
            for m in &names[..i] {
                let _ = std::fs::rename(new.join(m), old.join(m));
            }
            let _ = std::fs::remove_dir(new);
            return false;
        }
    }
    true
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
        // the saved settings and the workspaces of the app live in the same folder: they stay
        std::fs::write(old.join("app.ron"), "{}").unwrap();
        std::fs::create_dir_all(old.join("workspaces")).unwrap();
        std::fs::create_dir_all(&home).unwrap();
        let new = pick_root(Some(&home), Some(&old));
        assert_eq!(new, home.join("RustyAirSDR/Data"));
        assert!(new.join("history/2026-12-11.jsonl").is_file());
        assert!(!old.join("history").exists());
        assert!(old.join("app.ron").is_file() && old.join("workspaces").is_dir());
        assert!(!new.join("app.ron").exists() && !new.join("workspaces").exists());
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
