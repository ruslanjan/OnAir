// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::timefmt::{Utc, safe_id};

/// "rusty_air_sdr_audio_fm_93.900MHz_20261017-101500.wav" (UTC time).
pub fn audio_file_name(mode: &str, freq_hz: f64, when: Utc) -> String {
    let id = safe_id(mode, "audio");
    if freq_hz > 0.0 && freq_hz.is_finite() {
        format!(
            "rusty_air_sdr_audio_{id}_{:.3}MHz_{}.wav",
            freq_hz / 1e6,
            when.stamp()
        )
    } else {
        format!("rusty_air_sdr_audio_{id}_{}.wav", when.stamp())
    }
}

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
            format: AudioFormat::Wav,
        }
    }
}
