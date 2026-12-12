// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The menu bar, the file dialog, the theme and the Station window.

use crate::tour;
use super::RustyAirSdrApp;
use crate::panels::PanelGroup;
use crate::settings::{SourceType, Theme};
use egui::{RichText, Ui, ViewportCommand};
use rusty_air_sdr_core::Station;

impl RustyAirSdrApp {
    pub(super) fn open_file(&mut self) {
        // Android has no file dialog for a native app: the app lists the files folder
        if let Some(dir) = crate::filedlg::files_dir() {
            self.open_file_list(dir);
            return;
        }
        let picked = crate::filedlg::FileDialog::new()
            .set_title("Open IQ file")
            .add_filter("IQ recordings", &["cu8", "cs8", "cs16", "ci16", "cf32", "iq", "raw", "bin", "wav", "sigmf-meta", "sigmf-data"])
            .add_filter("All files", &["*"])
            .pick_file();
        if let Some(p) = picked {
            self.use_file(&p);
        }
    }

    /// Makes the recording `p` the source.
    pub(super) fn use_file(&mut self, p: &std::path::Path) {
        self.s.source.kind = SourceType::File;
        self.s.source.file_path = p.display().to_string();
        self.apply_source();
    }

    pub(super) fn apply_theme(&mut self, ctx: &egui::Context) {
        let look = (self.s.theme, self.s.prefs.high_contrast, self.s.prefs.accent);
        if self.theme_applied != Some(look) {
            crate::prefs::apply_look(ctx, self.s.theme == Theme::Dark, &self.s.prefs);
            self.theme_applied = Some(look);
        }
    }

    pub(super) fn menu(&mut self, ui: &mut Ui) {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("File", |ui| {
                self.file_start_item(ui);
                if ui.button("Open IQ file…").clicked() {
                    ui.close();
                    self.open_file();
                }
                if ui.button("Station…").clicked() {
                    ui.close();
                    self.station_open = true;
                }
                if ui.button("Settings…").clicked() {
                    ui.close();
                    self.settings_window.open = true;
                }
                ui.separator();
                if ui.button("Quit").clicked() {
                    ui.close();
                    ui.ctx().send_viewport_cmd(ViewportCommand::Close);
                }
            });
            ui.menu_button("Mode", |ui| {
                // every group with its count, and its modes (TETRA is under Two-way Radio)
                let mut picked = None;
                for (group, defs) in crate::widgets::mode_picker::matching("", false) {
                    ui.menu_button(format!("{group}  ({})", defs.len()), |ui| {
                        // a list longer than the menu: the scroll bar is always there, as the cue
                        ui.spacing_mut().scroll = egui::style::ScrollStyle::solid();
                        let bar = egui::scroll_area::ScrollBarVisibility::AlwaysVisible;
                        egui::ScrollArea::vertical().max_height(500.0).scroll_bar_visibility(bar).show(ui, |ui| {
                            for d in defs {
                                if ui.selectable_label(self.s.mode == d.info.id, d.info.name).on_hover_text(d.info.blurb).clicked() {
                                    picked = Some(d.info.id);
                                    ui.close();
                                }
                            }
                        });
                    });
                }
                if let Some(m) = picked
                    && m != self.s.mode
                {
                    self.s.mode = m;
                    self.mode_picked_now(ui.ctx());
                }
            });
            let view = ui.menu_button("View", |ui| {
                ui.checkbox(&mut self.s.show_left, "Left panel");
                ui.checkbox(&mut self.s.show_decodes, "Right panel (mode)");
                self.docking_menu(ui);
                ui.separator();
                ui.label(RichText::new("Theme").weak());
                ui.radio_value(&mut self.s.theme, Theme::Dark, "Dark");
                ui.radio_value(&mut self.s.theme, Theme::Light, "Light");
                ui.checkbox(&mut self.s.prefs.high_contrast, "High contrast");
                ui.menu_button("Accent colour", |ui| {
                    for a in crate::prefs::Accent::ALL {
                        ui.radio_value(&mut self.s.prefs.accent, a, a.name());
                    }
                });
                ui.separator();
                self.view_items(ui);
                self.display_items(ui);
            });
            tour::mark(ui.ctx(), tour::Anchor::View, view.response.rect);
            for g in PanelGroup::ALL {
                if !self.panels.iter().any(|p| p.group() == g) {
                    continue;
                }
                ui.menu_button(g.name(), |ui| {
                    for p in self.panels.iter().filter(|p| p.group() == g) {
                        let id = p.id().to_owned();
                        let mut open = self.s.open_panels.contains(&id);
                        if ui.checkbox(&mut open, p.title()).changed() {
                            if open {
                                self.s.open_panels.insert(id);
                            } else {
                                self.s.open_panels.remove(&id);
                            }
                        }
                    }
                });
            }
            ui.menu_button("Settings", |ui| {
                if ui.button("All settings…").clicked() {
                    ui.close();
                    self.settings_window.open = true;
                }
                if ui.button("Station…").clicked() {
                    ui.close();
                    self.station_open = true;
                }
            });
            let help = ui.menu_button("Help", |ui| {
                self.tour_items(ui);
                self.help_items(ui);
                if ui.button("Voice codecs…").clicked() {
                    ui.close();
                    self.codecs_window.open = true;
                }
                if ui.button("About RustyAirSDR").clicked() {
                    ui.close();
                    self.about_open = true;
                }
            });
            tour::mark(ui.ctx(), tour::Anchor::Help, help.response.rect);
            // the attribution line is in About (and on the phone's More page)
            if self.mobile.on {
                self.update_check.button(ui);
            } else {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| self.update_check.button(ui));
            }
        });
    }
}

/// The user's station: call sign, position, height. The engine gives it to
/// the receivers; the platform panels read it.
pub(super) fn station_window(ctx: &egui::Context, open: &mut bool, st: &mut Station, streamer: bool) {
    let window = egui::Window::new("Station").id(egui::Id::unique("station-window")).open(open).resizable(false);
    crate::widgets::sheet::sheet(ctx, window).show(ctx, |ui| {
        if streamer {
            ui.weak("Streamer mode hides the call sign and the position.\nTurn it off in File > Streamer mode to see and change them.");
            return;
        }
        egui::Grid::new("station-grid").num_columns(2).show(ui, |ui| {
            ui.label("Call sign");
            let mut call = st.callsign.clone();
            if ui.add(egui::TextEdit::singleline(&mut call).desired_width(120.0)).changed() {
                st.callsign = call.trim().to_uppercase();
            }
            ui.end_row();
            let mut known = st.position.is_some();
            ui.label("Position");
            ui.checkbox(&mut known, "known");
            ui.end_row();
            let (mut lat, mut lon) = st.position.unwrap_or((0.0, 0.0));
            ui.label("Latitude");
            ui.add_enabled(known, egui::DragValue::new(&mut lat).range(-90.0..=90.0).speed(0.001).max_decimals(5).suffix("°"));
            ui.end_row();
            ui.label("Longitude");
            ui.add_enabled(known, egui::DragValue::new(&mut lon).range(-180.0..=180.0).speed(0.001).max_decimals(5).suffix("°"));
            ui.end_row();
            *st = if known { st.clone().at(lat, lon) } else { Station { position: None, ..st.clone() } };
            let name_lbl = ui.label("Height");
            ui.add(egui::DragValue::new(&mut st.altitude_m).range(-500.0..=10_000.0).suffix(" m")).labelled_by(name_lbl.id);
            ui.end_row();
            ui.label("Locator");
            ui.monospace(st.locator().unwrap_or_else(|| "--".to_owned()));
            ui.end_row();
        });
    });
}
