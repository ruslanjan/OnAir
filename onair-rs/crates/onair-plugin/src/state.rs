// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The plugin state that the user sets: safe mode (no plugin is loaded) and
//! the plugins that are disabled. It is the file `state.toml` in the user
//! plugin folder:
//!
//! ```toml
//! safe_mode = false
//! disabled = ["example_tone"]
//! ```
//!
//! The program reads it one time at the start, so a change has an effect
//! at the next start. Port of the safe mode and the enable / disable state
//! of the plugin manager of the C++ program (`core/src/plugin`).

use crate::manifest::is_id;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// The name of the state file in the user plugin folder.
pub const STATE_FILE: &str = "state.toml";
/// The largest state file that is read.
const MAX_STATE: u64 = 64 << 10;
/// The most plugin ids in the list.
const MAX_DISABLED: usize = 1024;

/// What the user set.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct State {
    /// No plugin is loaded.
    pub safe_mode: bool,
    /// The ids of the plugins that are not loaded.
    pub disabled: Vec<String>,
}

impl State {
    /// The state file of a plugin folder.
    pub fn path(dir: &Path) -> PathBuf {
        dir.join(STATE_FILE)
    }

    /// Reads the state of a plugin folder. A file that is not there gives
    /// the default state. A file that cannot be read gives safe mode,
    /// because the list of disabled plugins is then not known.
    pub fn load(dir: &Path) -> State {
        let path = State::path(dir);
        let Ok(meta) = std::fs::metadata(&path) else {
            return State::default();
        };
        let text = if meta.len() <= MAX_STATE { std::fs::read_to_string(&path).ok() } else { None };
        match text.and_then(|t| toml::from_str::<State>(&t).ok()) {
            Some(mut s) => {
                s.disabled.retain(|id| is_id(id, 64));
                s.disabled.truncate(MAX_DISABLED);
                s
            }
            None => {
                log::warn!("{} cannot be read: no plugin is loaded", path.display());
                State { safe_mode: true, disabled: Vec::new() }
            }
        }
    }

    /// Writes the state into a plugin folder (the folder is made).
    pub fn save(&self, dir: &Path) -> Result<(), String> {
        let text = toml::to_string(self).map_err(|e| e.to_string())?;
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let path = State::path(dir);
        let part = dir.join(format!("{STATE_FILE}.part"));
        std::fs::write(&part, text).and_then(|()| std::fs::rename(&part, &path)).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn is_disabled(&self, id: &str) -> bool {
        self.disabled.iter().any(|d| d == id)
    }

    /// Puts a plugin id into the disabled list, or removes it.
    pub fn set_enabled(&mut self, id: &str, on: bool) {
        self.disabled.retain(|d| d != id);
        if !on && is_id(id, 64) {
            self.disabled.push(id.to_string());
            self.disabled.sort();
        }
    }
}
