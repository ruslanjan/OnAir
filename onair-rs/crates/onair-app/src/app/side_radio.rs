// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Radio settings and the Tuner section of the left panel. The
//! controls are in `widgets::radio_settings` and `widgets::tuner`.

use super::OnAirApp;
use crate::format::parse_freq_mhz;
use crate::panels::Slot;
use crate::widgets::radio_settings::radio_section;
use crate::widgets::tuner::{rate_row, second_mode};
use egui::Ui;

impl OnAirApp {
    pub(super) fn radio_part(&mut self, ui: &mut Ui) {
        let listen = self.band().center + self.s.offset;
        let snap = std::sync::Arc::clone(&self.snap);
        let out = radio_section(ui, &mut self.s.radio, &mut self.s.ppm, &snap, listen);
        if out.calibrate {
            self.open_calibrate();
        }
        ui.horizontal(|ui| {
            ui.weak("FFT size");
            egui::ComboBox::from_id_salt("side-fft").selected_text(self.s.fft_size.to_string()).show_ui(ui, |ui| {
                for n in crate::settings::FFT_SIZES {
                    ui.selectable_value(&mut self.s.fft_size, n, n.to_string());
                }
            });
        });
        if ui.button("Rig control…").on_hover_text("A CAT radio next to the receiver").clicked() {
            self.open_panel("sdr_rig");
        }
    }

    pub(super) fn tuner_part(&mut self, ui: &mut Ui) {
        let listen = self.band().center + self.s.offset;
        let snap = std::sync::Arc::clone(&self.snap);
        rate_row(ui, &mut self.s.radio, &mut self.tuner_text, self.s.mode, &snap, self.s.source.kind);
        second_mode(ui, &mut self.s.radio, &mut self.tuner_text, self.s.mode, &snap, listen);
        ui.horizontal(|ui| {
            let name = ui.weak("Centre").id;
            let buf = self.center_text.get_or_insert_with(|| format!("{:.6}", self.s.center / 1e6));
            let resp = ui.add(egui::TextEdit::singleline(buf).id_salt("center-mhz").desired_width(110.0)).labelled_by(name);
            if resp.lost_focus() {
                if let Some(f) = parse_freq_mhz(buf) {
                    self.s.center = f;
                }
                self.center_text = None;
            } else if !resp.has_focus() {
                self.center_text = Some(format!("{:.6}", self.s.center / 1e6));
            }
            ui.label("MHz");
        });
        self.panel_slot(ui, Slot::KnownFrequencies);
    }
}
