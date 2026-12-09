// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The kind of sound of each mode ("Settings for: Automatic") and the
//! settings kept per kind (port of `autoProfile` and the per-profile store
//! of the C++ `audio_cleanup_ui.cpp`).

use super::{AudioProfile, CleanupSettings};
use std::collections::BTreeMap;

impl AudioProfile {
    /// The kind of sound that a mode makes (a mode id of the registry).
    /// Data modes, TV and analysers get `Off` (no clean-up).
    ///
    /// The C++ rules: FM broadcast, HD Radio, DAB -> WFM; airband -> AM;
    /// CW -> CW; the General receiver -> Generic; DMR, M17, D-STAR, NXDN,
    /// dPMR, TETRA, P25, Iridium -> digital voice. The Rust port has one
    /// mode for each analog demodulator, so these get their own kind too.
    pub fn auto_for(mode: &str) -> AudioProfile {
        match mode {
            "fm" | "hd_radio" | "dab" | "cdr" | "stl" => AudioProfile::Wfm,
            "airband" | "am" | "cquam" | "shortwave" => AudioProfile::Am,
            "nfm"
            | "nfm_dev"
            | "simplex_fm"
            | "ham_fm_repeaters"
            | "marine_vhf"
            | "frs_gmrs"
            | "pmr446_analog"
            | "cb_radio"
            | "atis_inland_waterways" => AudioProfile::Nfm,
            "usb" | "lsb" | "hfgcs_hf_voice" => AudioProfile::Ssb,
            "cw" | "cw_keying" => AudioProfile::Cw,
            "general" => AudioProfile::Generic,
            "dmr" | "m17" | "d_star" | "nxdn" | "dpmr_pmr446" | "tetra" | "tetra_dmo" | "p25"
            | "p25_phase_2" | "iridium" | "yaesu_fusion" | "digital_voice_auto" | "freedv" => {
                AudioProfile::DigitalVoice
            }
            _ => AudioProfile::Off,
        }
    }

    /// Position in [`AudioProfile::ALL`].
    pub fn index(self) -> usize {
        AudioProfile::ALL
            .iter()
            .position(|p| *p == self)
            .unwrap_or(0)
    }
}

/// "Settings for": automatic (from the mode) or one kind chosen by the user.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum CleanupChoice {
    #[default]
    Automatic,
    Profile(AudioProfile),
}

/// The settings of each kind of sound, and the user's choice per mode.
/// Serialisable: the UI keeps it in its preferences.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct CleanupBank {
    /// One entry per [`AudioProfile::ALL`], started from the presets.
    pub profiles: Vec<CleanupSettings>,
    /// Mode id -> the kind chosen for it (absent: automatic).
    pub overrides: BTreeMap<String, AudioProfile>,
}

impl Default for CleanupBank {
    fn default() -> Self {
        CleanupBank {
            profiles: AudioProfile::ALL.iter().map(|p| p.preset()).collect(),
            overrides: BTreeMap::new(),
        }
    }
}

impl CleanupBank {
    /// The kind in use for `mode`, and true when it is the automatic one.
    pub fn profile_for(&self, mode: &str) -> (AudioProfile, bool) {
        match self.overrides.get(mode) {
            Some(p) => (*p, false),
            None => (AudioProfile::auto_for(mode), true),
        }
    }

    /// The settings of a kind (the preset when the bank has none).
    pub fn get(&self, p: AudioProfile) -> CleanupSettings {
        self.profiles
            .get(p.index())
            .cloned()
            .unwrap_or_else(|| p.preset())
    }

    /// Change the settings of a kind.
    pub fn set(&mut self, p: AudioProfile, s: CleanupSettings) {
        while self.profiles.len() < AudioProfile::ALL.len() {
            let next = AudioProfile::ALL[self.profiles.len()];
            self.profiles.push(next.preset());
        }
        self.profiles[p.index()] = s.clamped();
    }

    /// The settings that apply to `mode` now.
    pub fn settings_for(&self, mode: &str) -> CleanupSettings {
        self.get(self.profile_for(mode).0)
    }

    /// Set "Settings for" of a mode.
    pub fn choose(&mut self, mode: &str, c: CleanupChoice) {
        match c {
            CleanupChoice::Automatic => {
                self.overrides.remove(mode);
            }
            CleanupChoice::Profile(p) => {
                self.overrides.insert(mode.to_owned(), p);
            }
        }
    }

    /// "Reset to the preset": the preset of the kind, the On switch kept.
    pub fn reset(&mut self, p: AudioProfile) {
        let master = self.get(p).master;
        self.set(p, p.preset().with_master(master));
    }
}
