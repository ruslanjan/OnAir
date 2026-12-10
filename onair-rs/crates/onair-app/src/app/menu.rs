// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The menu bar, the file dialog, the theme and the Station window.

use super::OnAirApp;
use crate::colormap::ColorMap;
use crate::panels::PanelGroup;
use crate::settings::{FFT_SIZES, SourceType, Theme};
use crate::tour;
use egui::{RichText, Ui, ViewportCommand};
use onair_core::Station;

impl OnAirApp {
    pub(super) fn open_file(&mut self) {
        let picked = rfd::FileDialog::new()
            .set_title("Open IQ file")
            .add_filter("IQ recordings", &["cu8", "cs8", "cs16", "ci16", "cf32", "iq", "raw", "bin", "wav", "sigmf-meta", "sigmf-data"])
            .add_filter("All files", &["*"])
            .pick_file();
        if let Some(p) = picked {
            self.s.source.kind = SourceType::File;
            self.s.source.file_path = p.display().to_string();
            self.apply_source();
        }
    }

    pub(super) fn apply_theme(&mut self, ctx: &egui::Context) {
        if self.theme_applied != Some(self.s.theme) {
            ctx.set_theme(match self.s.theme {
                Theme::Dark => egui::ThemePreference::Dark,
                Theme::Light => egui::ThemePreference::Light,
            });
            self.theme_applied = Some(self.s.theme);
        }
    }

    pub(super) fn menu(&mut self, ui: &mut Ui) {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("File", |ui| {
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
                        egui::ScrollArea::vertical().max_height(500.0).show(ui, |ui| {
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
                    self.mode_changed();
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
                ui.separator();
                ui.checkbox(&mut self.s.peak_hold, "Peak hold");
                if ui.button("Reset peak hold").clicked() {
                    self.spectrum.reset_peak();
                }
                ui.separator();
                ui.menu_button("FFT size", |ui| {
                    for n in FFT_SIZES {
                        ui.radio_value(&mut self.s.fft_size, n, n.to_string());
                    }
                });
                ui.menu_button("Waterfall colours", |ui| {
                    for m in ColorMap::ALL {
                        ui.radio_value(&mut self.s.colormap, m, m.name());
                    }
                });
                ui.checkbox(&mut self.s.auto_range, "Automatic levels");
                ui.add_enabled_ui(!self.s.auto_range, |ui| {
                    egui::Grid::new("level-grid").num_columns(3).show(ui, |ui| {
                        ui.label("Spectrum");
                        ui.add(egui::DragValue::new(&mut self.s.spec_min_db).range(-200.0..=0.0).suffix(" dB"));
                        ui.add(egui::DragValue::new(&mut self.s.spec_max_db).range(-200.0..=20.0).suffix(" dB"));
                        ui.end_row();
                        ui.label("Waterfall");
                        ui.add(egui::DragValue::new(&mut self.s.wf_min_db).range(-200.0..=0.0).suffix(" dB"));
                        ui.add(egui::DragValue::new(&mut self.s.wf_max_db).range(-200.0..=20.0).suffix(" dB"));
                        ui.end_row();
                    });
                });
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
                ui.menu_button("Guided tours", |ui| {
                    let mut pick = None;
                    if ui.button("The whole window").on_hover_text("The tour of the first start").clicked() {
                        pick = Some(None);
                    }
                    ui.separator();
                    for (i, t) in tour::TOURS.iter().enumerate() {
                        if ui.button(t.title).clicked() {
                            pick = Some(Some(i));
                        }
                    }
                    if let Some(which) = pick {
                        ui.close();
                        self.tour_start(which);
                    }
                });
                if ui.button("Voice codecs…").clicked() {
                    ui.close();
                    self.codecs_window.open = true;
                }
                if ui.button("About OnAir").clicked() {
                    ui.close();
                    self.about_open = true;
                }
            });
            tour::mark(ui.ctx(), tour::Anchor::Help, help.response.rect);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.weak(onair_core::ATTRIBUTION);
            });
        });
    }
}

/// The user's station: call sign, position, height. The engine gives it to
/// the receivers; the platform panels read it.
pub(super) fn station_window(ctx: &egui::Context, open: &mut bool, st: &mut Station) {
    egui::Window::new("Station").id(egui::Id::unique("station-window")).open(open).resizable(false).show(ctx, |ui| {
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
            ui.label("Height");
            ui.add(egui::DragValue::new(&mut st.altitude_m).range(-500.0..=10_000.0).suffix(" m"));
            ui.end_row();
            ui.label("Locator");
            ui.monospace(st.locator().unwrap_or_else(|| "--".to_owned()));
            ui.end_row();
        });
    });
}
