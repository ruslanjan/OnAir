// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TX presets (the presets of `tx_params.cpp`): a name for the mode, the message, the target, the frequency and
//! the level. A preset never holds the safety settings, and using one never ticks the radio output.

use super::*;
use state::Preset;

/// The most presets.
const MAX_PRESETS: usize = 100;

impl TxPanel {
    /// Keep the settings now as a preset (the same name replaces it). False when the name is empty or the
    /// list is full.
    pub(super) fn save_preset(&mut self, name: &str) -> bool {
        let name = name.trim();
        if name.is_empty() {
            return false;
        }
        let body = Box::new(self.s.preset_body());
        if let Some(p) = self.s.presets.iter_mut().find(|p| p.name == name) {
            p.body = body;
            return true;
        }
        if self.s.presets.len() >= MAX_PRESETS {
            return false;
        }
        self.s.presets.push(Preset {
            name: name.to_owned(),
            body,
        });
        true
    }

    /// Use the preset at `i`.
    pub(super) fn use_preset(&mut self, i: usize) {
        if let Some(p) = self.s.presets.get(i).cloned() {
            self.s.apply(&p.body);
            self.message = format!("preset \"{}\"", p.name);
        }
    }

    pub(super) fn presets_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.preset_name)
                    .hint_text("preset name")
                    .desired_width(140.0),
            );
            if ui
                .add_enabled(
                    !self.preset_name.trim().is_empty(),
                    egui::Button::new("Save"),
                )
                .clicked()
            {
                let n = self.preset_name.clone();
                if self.save_preset(&n) {
                    self.message = format!("preset \"{}\" saved", n.trim());
                }
            }
        });
        if self.s.presets.is_empty() {
            ui.small("No presets. A preset keeps what to send, where, the frequency and the level; never the safety settings.");
        }
        let mut action = None;
        for (i, p) in self.s.presets.iter().enumerate() {
            ui.horizontal(|ui| {
                if ui
                    .button(&p.name)
                    .on_hover_text("Use this preset")
                    .clicked()
                {
                    action = Some((i, false));
                }
                ui.small(format!(
                    "{} {:.4} MHz, {}",
                    p.body.mode.as_deref().unwrap_or("the receiver's mode"),
                    p.body.center_mhz + p.body.offset_khz / 1e3,
                    state::target_name(p.body.target)
                ));
                if ui.small_button("x").on_hover_text("Delete").clicked() {
                    action = Some((i, true));
                }
            });
        }
        match action {
            Some((i, true)) => {
                self.s.presets.remove(i);
            }
            Some((i, false)) if !self.sending() => self.use_preset(i),
            _ => {}
        }
    }
}
