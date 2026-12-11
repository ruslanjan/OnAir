// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The right panel of the mode, as in the C++ app: the state line with
//! Start, "Reset this mode", the mode's settings as widgets (with the Simple /
//! Advanced view when the mode has more settings than Simple shows), its
//! outputs (decodes, text, images, tables) and "Save results".

use super::{RustyAirSdrApp, Tab};
use crate::widgets::outputs::tables_csv;
use crate::widgets::receiver::{self, ReceiverCtx};
use rusty_air_sdr_core::TableOut;
use rusty_air_sdr_core::quality::QUALITY_KEY;
use egui::{Color32, RichText, Ui};
use rusty_air_sdr_modes::registry;
use std::sync::Arc;

/// Settings shown in the Simple view.
pub const SIMPLE_PARAMS: usize = 6;

impl RustyAirSdrApp {
    /// Forget the settings the user changed for the mode and build its
    /// receiver again.
    pub(super) fn reset_mode(&mut self) {
        self.s.params.remove(self.s.mode.0);
        self.sent.mode = None; // sync sends SetMode again: a new receiver
        self.params = Default::default();
        self.text.clear();
    }

    /// `--show settings:<mode>`, `calls:<mode>` or `receiver:<mode>` (for
    /// screenshots): open that tab of the right panel in that mode.
    pub(super) fn show_tab(&mut self, show: Option<&str>) {
        let Some((tab, mode)) = show.and_then(|s| s.split_once(':')) else {
            return;
        };
        self.tab = match tab {
            "settings" => Tab::Params,
            "calls" => Tab::Calls,
            "receiver" => Tab::Receiver,
            _ => return,
        };
        if let Some(def) = registry::lookup(mode) {
            self.s.mode = def.info.id;
            self.s.center = def.info.default_frequency;
            self.s.simple = false;
        }
    }

    /// Save the decodes (JSON lines) or the tables (CSV) to a file.
    fn save_tables(&mut self) {
        let tables: Vec<Arc<TableOut>> = self.snap.tables.iter().filter(|t| t.key != QUALITY_KEY).cloned().collect();
        if tables.is_empty() {
            self.save_message = Some(("No tables to save".to_owned(), true));
            return;
        }
        let Some(path) = crate::filedlg::FileDialog::new()
            .set_title("Save the tables")
            .set_file_name(format!("rusty-air-sdr-{}-tables.csv", self.s.mode))
            .add_filter("CSV", &["csv"])
            .save_file()
        else {
            return;
        };
        self.save_message = Some(match std::fs::write(&path, tables_csv(&tables)) {
            Ok(()) => (format!("Saved {} tables to {}", tables.len(), path.display()), false),
            Err(e) => (format!("Save failed: {e}"), true),
        });
    }

    pub(super) fn right_panel(&mut self, ui: &mut Ui) {
        let snap = Arc::clone(&self.snap);
        // the state line and Start
        ui.horizontal(|ui| {
            let ok = Color32::from_rgb(110, 200, 120);
            if snap.running {
                ui.colored_label(ok, "ON");
                // `status` has the lock of the whole-span bank too: say whose lock it is
                ui.label(match (snap.receiver_status.locked, snap.status.locked) {
                    (true, _) => "Receiving. Locked.",
                    (false, true) => "Receiving. Locked on another channel of the whole span.",
                    (false, false) => "Receiving. Looking for a signal.",
                });
                if ui.button("Stop").clicked() {
                    self.stop();
                }
            } else {
                ui.weak("OFF");
                ui.label("Stopped. Press Start to listen.");
                if ui.button("Start").clicked() {
                    self.start();
                }
            }
        });
        ui.horizontal(|ui| {
            if ui
                .button("Reset this mode")
                .on_hover_text("Put the settings of this mode back to their defaults and start its receiver again")
                .clicked()
            {
                self.reset_mode();
            }
        });
        let mode = snap.mode.unwrap_or(self.s.mode);
        if let Some(info) = registry::info(mode) {
            ui.label(RichText::new(info.name).strong()).on_hover_text(format!("id: {}", info.id));
            ui.add(egui::Label::new(RichText::new(info.blurb).weak().small()).wrap());
        }
        // the quality table belongs to the Receiver tab, not to the tables
        let quality = if snap.mode == Some(mode) { receiver::quality_of(&snap.tables) } else { None };
        let tables: Vec<Arc<TableOut>> = snap.tables.iter().filter(|t| t.key != QUALITY_KEY).cloned().collect();
        let voice = receiver::voice_codec(mode).is_some() || quality.is_some();
        if voice {
            self.calls.tick(std::time::SystemTime::now());
            let enc = self.calls.active_encrypted().map(|c| c.name());
            receiver::badges(ui, mode, snap.running, &snap.status, enc.as_deref());
        }
        ui.separator();

        let count = |n: usize| if n > 0 { format!(" ({n})") } else { String::new() };
        ui.horizontal_wrapped(|ui| {
            let tabs = [
                (Tab::Params, format!("Settings{}", count(snap.params.len()))),
                (Tab::Calls, format!("Calls{}", count(self.calls.len()))),
                (Tab::Receiver, "Receiver".to_owned()),
                (Tab::Decodes, format!("Decodes{}", count(self.decodes.log.len()))),
                (Tab::Text, format!("Text{}", if self.text.is_empty() { "" } else { " *" })),
                (Tab::Images, format!("Images{}", count(snap.images.len()))),
                (Tab::Tables, format!("Tables{}", count(tables.len()))),
            ];
            for (t, label) in tabs {
                ui.selectable_value(&mut self.tab, t, label);
            }
        });
        ui.horizontal(|ui| {
            ui.menu_button("Save results…", |ui| {
                if ui.button("Decodes (JSON lines)…").clicked() {
                    ui.close();
                    self.decodes.export();
                    self.save_message = self.decodes.message.clone();
                }
                if ui.button("Tables (CSV)…").clicked() {
                    ui.close();
                    self.save_tables();
                }
            });
            if let Some((m, err)) = &self.save_message {
                if *err {
                    ui.colored_label(ui.visuals().error_fg_color, m);
                } else {
                    ui.weak(m);
                }
            }
        });
        ui.separator();
        match self.tab {
            Tab::Decodes => {
                self.decodes.ui(ui);
                if std::mem::take(&mut self.decodes.open_history) {
                    self.s.open_panels.insert("store_history".to_owned());
                }
            }
            Tab::Params => {
                // Simple / Advanced: only where the choice changes what is shown
                if snap.params.len() > SIMPLE_PARAMS {
                    ui.horizontal(|ui| {
                        if ui.selectable_label(self.s.simple, "Simple").on_hover_text("Show only the main settings").clicked() {
                            self.s.simple = true;
                        }
                        if ui.selectable_label(!self.s.simple, "Advanced").on_hover_text("Show all the settings of the mode").clicked() {
                            self.s.simple = false;
                        }
                    });
                }
                let limit = self.s.simple.then_some(SIMPLE_PARAMS);
                for (k, v) in self.params.ui(ui, mode, &snap.params, limit) {
                    self.set_param(k, v);
                }
            }
            Tab::Text => self.text.ui(ui),
            Tab::Images => self.images.ui(ui, &snap.images),
            Tab::Tables => self.tables.ui(ui, &tables),
            Tab::Calls => self.calls.ui(ui),
            Tab::Receiver => {
                if snap.running {
                    crate::widgets::margin::section(ui, snap.margin.as_ref(), mode);
                }
                let band = self.band();
                let (lo, hi) = self.channel_band();
                let cx = ReceiverCtx {
                    spectrum: &snap.spectrum,
                    seq: snap.spectrum_seq,
                    center: band.center,
                    rate: band.rate,
                    channel: band.center + self.s.offset + 0.5 * (lo + hi),
                    channel_width: hi - lo,
                    running: snap.running,
                    status: &snap.status,
                    quality,
                };
                if let Some(f) = self.receiver.ui(ui, &cx) {
                    self.set_offset(f - band.center);
                }
            }
        }
    }
}
