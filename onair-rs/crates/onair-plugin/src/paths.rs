// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The folders that are searched for plugins. Each plugin is a folder with
//! a `plugin.toml`. The first folder that has a plugin id is used:
//!
//! 1. the user folder: `RUSTYAIRSDR_DATA_DIR/plugins`, else
//!    `%LOCALAPPDATA%\RustyAirSDR\plugins` (Windows),
//!    `~/Library/Application Support/RustyAirSDR/plugins` (macOS),
//!    `$XDG_DATA_HOME/rustyairsdr/plugins` or `~/.local/share/rustyairsdr/plugins` (Linux);
//! 2. the folder in the environment variable `RUSTYAIRSDR_PLUGIN_DIR`;
//! 3. `plugins` next to the program.
//!
//! On Android the app sets `RUSTYAIRSDR_DATA_DIR` to its files folder. A
//! WebAssembly file is data, so it loads from a folder where Android does
//! not permit native code.

use std::path::{Path, PathBuf};

/// One folder of the search and where it comes from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PluginDir {
    pub path: PathBuf,
    pub source: &'static str,
}

fn env(key: &str) -> Option<PathBuf> {
    std::env::var_os(key)
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

/// The plugins folder of the user on this machine.
pub fn user_plugin_dir() -> Option<PathBuf> {
    if let Some(d) = env("RUSTYAIRSDR_DATA_DIR") {
        return Some(d.join("plugins"));
    }
    if cfg!(windows) {
        return env("LOCALAPPDATA").map(|d| d.join("RustyAirSDR").join("plugins"));
    }
    let home = env("HOME");
    if cfg!(target_os = "macos") {
        return home.map(|h| h.join("Library/Application Support/RustyAirSDR/plugins"));
    }
    if let Some(x) = env("XDG_DATA_HOME") {
        return Some(x.join("rustyairsdr").join("plugins"));
    }
    home.map(|h| h.join(".local/share/rustyairsdr/plugins"))
}

/// The folders of this machine, in the order of the search.
pub fn system_dirs() -> Vec<PluginDir> {
    let exe_dir = std::env::current_exe()
        .ok()
        .and_then(|p| p.parent().map(Path::to_path_buf));
    let mut v: Vec<PluginDir> = Vec::new();
    let mut add = |path: Option<PathBuf>, source: &'static str| {
        if let Some(path) = path
            && !v.iter().any(|d| d.path == path)
        {
            v.push(PluginDir { path, source });
        }
    };
    add(user_plugin_dir(), "user folder");
    add(env("RUSTYAIRSDR_PLUGIN_DIR"), "RUSTYAIRSDR_PLUGIN_DIR");
    add(exe_dir.map(|d| d.join("plugins")), "next to the program");
    v
}
