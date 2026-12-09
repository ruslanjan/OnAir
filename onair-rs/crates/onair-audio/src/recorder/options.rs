// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl AudioRecOptions {
    /// "Record the cleaned sound": takes the clean-up settings that apply
    /// to the mode now, and uses them when `rec_cleaned` is on.
    pub fn with_cleanup(mut self, s: &CleanupSettings) -> Self {
        self.cleanup = (s.master && s.rec_cleaned).then(|| s.clone());
        self
    }
}

impl Default for AudioRecOptions {
    fn default() -> Self {
        AudioRecOptions {
            gated: false,
            split: false,
            gate_db: -55.0,
            hang_sec: 1.5,
            pre_roll_sec: 0.3,
            split_after_sec: 3.0,
            cleanup: None,
        }
    }
}
