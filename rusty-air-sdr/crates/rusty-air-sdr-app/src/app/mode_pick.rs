// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The user picked a mode (mode tree, Mode menu, command palette): the radio
//! goes to the usual frequency of the mode, unless the user turned that off
//! ("Tune to the mode's frequency" over the mode tree) or held Shift.

use super::RustyAirSdrApp;
use crate::settings::default_frequency;

/// Does this pick tune? The setting, and Shift does the opposite.
pub(super) fn pick_tunes(setting: bool, shift: bool) -> bool {
    setting != shift
}

impl RustyAirSdrApp {
    /// The user picked `self.s.mode`. `shift`: Shift was held.
    pub(super) fn mode_picked(&mut self, shift: bool) {
        self.mode_changed();
        // a file and the test signal have their own frequency
        // (`mode_changed` moved the test signal that follows the mode)
        if !pick_tunes(self.s.mode_tunes, shift) || !self.can_retune() {
            return;
        }
        let f = default_frequency(self.s.mode);
        if f.is_finite() && f > 0.0 {
            (self.s.center, self.s.offset) = (f, 0.0);
        }
    }

    /// As [`Self::mode_picked`], with Shift read from the keyboard.
    pub(super) fn mode_picked_now(&mut self, ctx: &egui::Context) {
        self.mode_picked(ctx.input(|i| i.modifiers.shift));
    }
}
