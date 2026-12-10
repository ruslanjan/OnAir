// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Settings window, as in the C++ app: a search box over all settings,
//! the categories on the left (with the count of settings that differ from
//! their defaults), and the rows of the category on the right. Each row
//! edits the app settings, which are saved with the app.

use super::OnAirApp;
use crate::settings::Settings;
use egui::{RichText, Ui};

mod rows;
mod rows_decoding;
mod rows_more;

/// Every row of the window.
pub fn rows() -> Vec<Row> {
    let mut v = rows::rows();
    v.extend(rows_more::rows());
    v.extend(rows_decoding::rows());
    v
}

#[cfg(test)]
mod tests;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Category {
    #[default]
    General,
    Appearance,
    Spectrum,
    Radio,
    Audio,
    Recording,
    Decoding,
    Location,
    Units,
    Keyboard,
    Privacy,
    Performance,
    Profiles,
    Advanced,
}

impl Category {
    pub const ALL: [Category; 14] = [
        Category::General,
        Category::Appearance,
        Category::Spectrum,
        Category::Radio,
        Category::Audio,
        Category::Recording,
        Category::Decoding,
        Category::Location,
        Category::Units,
        Category::Keyboard,
        Category::Privacy,
        Category::Performance,
        Category::Profiles,
        Category::Advanced,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Category::General => "General",
            Category::Appearance => "Appearance",
            Category::Spectrum => "Spectrum and waterfall",
            Category::Radio => "Radio",
            Category::Audio => "Audio",
            Category::Recording => "Recording and files",
            Category::Decoding => "Decoding",
            Category::Location => "Location",
            Category::Units => "Units",
            Category::Keyboard => "Keyboard and mouse",
            Category::Privacy => "Privacy and streamer",
            Category::Performance => "Performance",
            Category::Profiles => "Profiles",
            Category::Advanced => "Advanced",
        }
    }
}

/// One row: its category, label, search words, a test for "differs from the
/// default", and its widget.
pub struct Row {
    pub cat: Category,
    pub label: &'static str,
    pub keys: &'static str,
    pub differs: fn(&Settings, &Settings) -> bool,
    pub ui: fn(&mut Ui, &mut Settings),
}

/// The rows that match the search words (label, keys, category).
pub fn search<'a>(rows: &'a [Row], query: &str) -> Vec<&'a Row> {
    let words: Vec<String> = query
        .to_lowercase()
        .split_whitespace()
        .map(str::to_owned)
        .collect();
    rows.iter()
        .filter(|r| {
            let hay = format!("{} {} {}", r.label, r.keys, r.cat.name()).to_lowercase();
            words.iter().all(|w| hay.contains(w.as_str()))
        })
        .collect()
}

/// The state of the window.
#[derive(Default)]
pub struct SettingsWindow {
    pub open: bool,
    pub search: String,
    pub cat: Category,
}

impl OnAirApp {
    pub(super) fn settings_ui(&mut self, ctx: &egui::Context) {
        if !self.settings_window.open {
            return;
        }
        let mut open = true;
        let rows = rows();
        let defaults = Settings::default();
        let w = &mut self.settings_window;
        let s = &mut self.s;
        egui::Window::new("Settings")
            .id(egui::Id::unique("settings-window"))
            .open(&mut open)
            .default_size([900.0, 560.0])
            .resizable(true)
            .show(ctx, |ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut w.search)
                        .id_salt("settings-search")
                        .hint_text("Search all settings")
                        .desired_width(f32::INFINITY),
                );
                ui.separator();
                let searching = !w.search.trim().is_empty();
                ui.horizontal_top(|ui| {
                    ui.vertical(|ui| {
                        ui.set_width(200.0);
                        for c in Category::ALL {
                            let changed = rows.iter().filter(|r| r.cat == c && (r.differs)(s, &defaults)).count();
                            let label = if changed > 0 { format!("{}  ({changed})", c.name()) } else { c.name().to_owned() };
                            if ui.selectable_label(!searching && w.cat == c, label).clicked() {
                                w.cat = c;
                                w.search.clear();
                            }
                        }
                    });
                    ui.separator();
                    ui.vertical(|ui| {
                        let shown: Vec<&Row> =
                            if searching { search(&rows, &w.search) } else { rows.iter().filter(|r| r.cat == w.cat).collect() };
                        if !searching && ui.button("Reset this page").clicked() {
                            reset_page(s, w.cat);
                        }
                        egui::ScrollArea::vertical().id_salt("settings-rows").show(ui, |ui| {
                            egui::Grid::new("settings-grid").num_columns(2).striped(true).spacing([24.0, 6.0]).show(ui, |ui| {
                                if shown.is_empty() {
                                    ui.weak("No setting matches");
                                    ui.end_row();
                                }
                                for r in shown {
                                    let mark = if (r.differs)(s, &defaults) { " *" } else { "" };
                                    let label = if searching {
                                        format!("{}: {}{mark}", r.cat.name(), r.label)
                                    } else {
                                        format!("{}{mark}", r.label)
                                    };
                                    ui.label(label);
                                    ui.push_id(r.label, |ui| (r.ui)(ui, s));
                                    ui.end_row();
                                }
                            });
                        });
                    });
                });
                ui.separator();
                ui.label(
                    RichText::new("* marks a setting that differs from its default. Changes apply at once and are saved.").weak().small(),
                );
            });
        if !open {
            self.settings_window.open = false;
        }
    }
}

/// Put the settings of a category back to their defaults.
pub fn reset_page(s: &mut Settings, cat: Category) {
    let d = Settings::default();
    match cat {
        Category::General => {
            s.start_on_launch = d.start_on_launch;
            s.tune_step = d.tune_step;
            s.prefs.confirm_quit = d.prefs.confirm_quit;
            s.prefs.startup_fixed = false;
        }
        Category::Appearance => {
            s.theme = d.theme;
            s.ui_scale = d.ui_scale;
            s.show_left = d.show_left;
            s.show_decodes = d.show_decodes;
            (s.prefs.touch, s.prefs.high_contrast, s.prefs.accent, s.prefs.phone) = (d.prefs.touch, d.prefs.high_contrast, d.prefs.accent, d.prefs.phone);
            s.prefs.reduce_motion = false;
        }
        Category::Spectrum => {
            (s.fft_size, s.prefs.fft_auto) = (d.fft_size, false);
            s.colormap = d.colormap;
            s.auto_range = d.auto_range;
            s.spec_min_db = d.spec_min_db;
            s.spec_max_db = d.spec_max_db;
            s.wf_min_db = d.wf_min_db;
            s.wf_max_db = d.wf_max_db;
            s.peak_hold = d.peak_hold;
            s.show_labels = d.show_labels;
            s.prefs.wheel_zooms = d.prefs.wheel_zooms;
            (s.prefs.hide_grid, s.prefs.floor_line) = (false, false);
        }
        Category::Radio => {
            s.gain_auto = d.gain_auto;
            s.gain_db = d.gain_db;
            (s.dc_removal, s.prefs.dc_remove_only) = (d.dc_removal, false);
            s.iq_correction = d.iq_correction;
            s.ppm = d.ppm;
            s.bias_tee = d.bias_tee;
            (s.prefs.double_click_tunes, s.prefs.no_station_search) = (false, false);
        }
        Category::Audio => {
            s.volume = d.volume;
            s.muted = d.muted;
        }
        Category::Recording => {}
        Category::Decoding => rows_decoding::reset(s),
        Category::Location => s.station = d.station,
        Category::Units => (s.prefs.local_time, s.prefs.utc_offset_min) = (false, 0),
        Category::Privacy => s.prefs.streamer = false,
        Category::Performance => (s.prefs.low_power, s.prefs.save_power_hidden, s.fft_size) = (false, false, d.fft_size),
        Category::Keyboard | Category::Profiles => {}
        Category::Advanced => s.params.clear(),
    }
}
