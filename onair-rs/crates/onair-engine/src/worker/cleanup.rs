// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Audio clean-up of the sound played (port of the C++ `AudioOut` chain):
//! one chain at the device rate, after the audio resampler and before the
//! device. The decoders and the taps get the raw sound.

use super::*;

impl Worker {
    /// A new chain for the device rate, with the settings of the mode.
    pub(super) fn make_cleanup(&mut self, rate: u32) {
        let mut c = CleanupChain::new(rate);
        c.set(self.cleanup_bank.settings_for(self.mode.0));
        self.cleanup = Some(c);
    }

    /// The settings of the mode to the chain (after a mode or settings change).
    pub(super) fn sync_cleanup(&mut self) {
        let s = self.cleanup_bank.settings_for(self.mode.0);
        if let Some(c) = self.cleanup.as_mut()
            && *c.settings() != s.clone().clamped()
        {
            c.set(s);
        }
        self.dirty = true;
    }

    pub(super) fn cleanup_state(&self) -> CleanupState {
        let (profile, automatic) = self.cleanup_bank.profile_for(self.mode.0);
        let (stats, latency_ms) = match self.cleanup.as_ref() {
            Some(c) => (
                c.stats(),
                c.latency() as f32 * 1000.0 / c.rate().max(1) as f32,
            ),
            None => (Default::default(), 0.0),
        };
        CleanupState {
            profile: Some(profile),
            automatic,
            settings: self.cleanup_bank.get(profile),
            bank: self.cleanup_bank.clone(),
            stats,
            latency_ms,
        }
    }
}
