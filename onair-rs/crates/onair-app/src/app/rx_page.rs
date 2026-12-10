// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The page of the RX tab.

use super::OnAirApp;
use crate::tour::{self, Anchor};
use crate::widgets::toolbar::{ToolbarState, toolbar};
use egui::{Panel, Ui};

impl OnAirApp {
    /// The RX tab: the top bar, the left panel, the mode's right panel, the
    /// spectrum and the waterfall.
    pub(super) fn rx_page(&mut self, ui: &mut Ui) {
        let st = ToolbarState {
            running: self.snap.running,
            engine_ok: self.engine.is_ok(),
            status: &self.snap.status,
            recording: self.recording(),
            adc_peak_db: self.snap.adc_peak_db,
            listen: self.band().center + self.s.offset,
            cleanup: &self.snap.cleanup.stats,
            starred: self.starred,
        };
        let s = &mut self.s;
        let text = &mut self.toolbar_text;
        let tb = Panel::top("toolbar")
            .show(ui, |ui| toolbar(ui, s, &st, text))
            .inner;
        if tb.mode_changed {
            self.mode_changed();
        }
        if tb.star {
            self.toggle_star();
        }
        if tb.open_memories {
            self.open_panel("store_memories");
        }
        if tb.open_settings {
            self.settings_window.open = true;
        }
        if let Some(f) = tb.tune {
            self.tune_to(f, false);
        }
        if tb.start {
            self.start();
        }
        if tb.stop {
            self.stop();
        }

        Panel::bottom("status-bar").show(ui, |ui| self.status_bar(ui));
        if self.s.dock.on {
            // View > Docking: the body is a dock space (`docking`)
            let frame = egui::Frame::central_panel(ui.style()).inner_margin(0.0);
            egui::CentralPanel::default()
                .frame(frame)
                .show(ui, |ui| self.dock_space(ui));
            return;
        }
        if self.s.show_left {
            Panel::left("left-panel")
                .resizable(true)
                .default_size(330.0)
                .min_size(240.0)
                .show(ui, |ui| self.left_panel(ui));
        }
        if self.s.show_decodes {
            let r = Panel::right("decode-panel")
                .resizable(true)
                .default_size(400.0)
                .min_size(260.0)
                .show(ui, |ui| self.right_panel(ui));
            tour::mark(ui.ctx(), Anchor::Panel, r.response.rect);
        }
        egui::CentralPanel::default().show(ui, |ui| {
            tour::mark(ui.ctx(), Anchor::Spectrum, ui.max_rect());
            if !self.s.show_left
                && ui
                    .small_button(">>")
                    .on_hover_text("Show the left panel")
                    .clicked()
            {
                self.s.show_left = true;
            }
            self.central(ui)
        });
    }
}
