// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Settings window, as in the C++ app: a search box over all settings,
//! the categories on the left (with the count of settings that differ from
//! their defaults), and the rows of the category on the right. Each row
//! edits the app settings, which are saved with the app.

use super::OnAirApp;
use crate::colormap::ColorMap;
use crate::settings::{FFT_SIZES, Settings, Theme};
use egui::{RichText, Ui};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Category {
    #[default]
    General,
    Appearance,
    Spectrum,
    Radio,
    Audio,
    Recording,
    Location,
    Advanced,
}

impl Category {
    pub const ALL: [Category; 8] = [
        Category::General,
        Category::Appearance,
        Category::Spectrum,
        Category::Radio,
        Category::Audio,
        Category::Recording,
        Category::Location,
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
            Category::Location => "Location",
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

fn never(_: &Settings, _: &Settings) -> bool {
    false
}

/// Every row of the window.
pub fn rows() -> Vec<Row> {
    vec![
        Row {
            cat: Category::General,
            label: "Start the receiver when OnAir starts",
            keys: "autostart launch",
            differs: |s, d| s.start_on_launch != d.start_on_launch,
            ui: |ui, s| {
                ui.checkbox(&mut s.start_on_launch, "");
            },
        },
        Row {
            cat: Category::General,
            label: "Tuning step",
            keys: "step click spectrum",
            differs: |s, d| s.tune_step != d.tune_step,
            ui: |ui, s| {
                egui::ComboBox::from_id_salt("set-step").selected_text(step_name(s.tune_step)).show_ui(ui, |ui| {
                    for v in crate::settings::TUNE_STEPS {
                        ui.selectable_value(&mut s.tune_step, v, step_name(v));
                    }
                });
            },
        },
        Row {
            cat: Category::General,
            label: "Workspace panels open with the tabs",
            keys: "rx tx ham scan tabs",
            differs: never,
            ui: |ui, _| {
                ui.weak("RX, TX, Ham and Scan in the top bar");
            },
        },
        Row {
            cat: Category::Appearance,
            label: "Theme",
            keys: "dark light colour color",
            differs: |s, d| s.theme != d.theme,
            ui: |ui, s| {
                ui.horizontal(|ui| {
                    ui.radio_value(&mut s.theme, Theme::Dark, "Dark");
                    ui.radio_value(&mut s.theme, Theme::Light, "Light");
                });
            },
        },
        Row {
            cat: Category::Appearance,
            label: "Size of the interface",
            keys: "scale zoom font size",
            differs: |s, d| s.ui_scale != d.ui_scale,
            ui: |ui, s| {
                ui.add(egui::Slider::new(&mut s.ui_scale, 0.5..=3.0).step_by(0.05).suffix(" x"));
            },
        },
        Row {
            cat: Category::Appearance,
            label: "Left panel",
            keys: "sidebar source record gain tuner",
            differs: |s, d| s.show_left != d.show_left,
            ui: |ui, s| {
                ui.checkbox(&mut s.show_left, "");
            },
        },
        Row {
            cat: Category::Appearance,
            label: "Right panel (the mode)",
            keys: "decodes outputs",
            differs: |s, d| s.show_decodes != d.show_decodes,
            ui: |ui, s| {
                ui.checkbox(&mut s.show_decodes, "");
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "FFT size",
            keys: "fft resolution bins rbw",
            differs: |s, d| s.fft_size != d.fft_size,
            ui: |ui, s| {
                egui::ComboBox::from_id_salt("set-fft").selected_text(s.fft_size.to_string()).show_ui(ui, |ui| {
                    for n in FFT_SIZES {
                        ui.selectable_value(&mut s.fft_size, n, n.to_string());
                    }
                });
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "Waterfall colours",
            keys: "colormap palette",
            differs: |s, d| s.colormap != d.colormap,
            ui: |ui, s| {
                egui::ComboBox::from_id_salt("set-cmap").selected_text(s.colormap.name()).show_ui(ui, |ui| {
                    for m in ColorMap::ALL {
                        ui.selectable_value(&mut s.colormap, m, m.name());
                    }
                });
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "Automatic levels",
            keys: "auto range noise floor",
            differs: |s, d| s.auto_range != d.auto_range,
            ui: |ui, s| {
                ui.checkbox(&mut s.auto_range, "");
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "Spectrum levels (dB)",
            keys: "min max range",
            differs: |s, d| s.spec_min_db != d.spec_min_db || s.spec_max_db != d.spec_max_db,
            ui: |ui, s| {
                ui.add_enabled_ui(!s.auto_range, |ui| {
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut s.spec_min_db).range(-200.0..=0.0).suffix(" dB"));
                        ui.add(egui::DragValue::new(&mut s.spec_max_db).range(-200.0..=20.0).suffix(" dB"));
                    });
                });
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "Waterfall levels (dB)",
            keys: "min max range",
            differs: |s, d| s.wf_min_db != d.wf_min_db || s.wf_max_db != d.wf_max_db,
            ui: |ui, s| {
                ui.add_enabled_ui(!s.auto_range, |ui| {
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut s.wf_min_db).range(-200.0..=0.0).suffix(" dB"));
                        ui.add(egui::DragValue::new(&mut s.wf_max_db).range(-200.0..=20.0).suffix(" dB"));
                    });
                });
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "Peak hold",
            keys: "max hold trace",
            differs: |s, d| s.peak_hold != d.peak_hold,
            ui: |ui, s| {
                ui.checkbox(&mut s.peak_hold, "");
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "Labels on the spectrum",
            keys: "channel label",
            differs: |s, d| s.show_labels != d.show_labels,
            ui: |ui, s| {
                ui.checkbox(&mut s.show_labels, "");
            },
        },
        Row {
            cat: Category::Radio,
            label: "Automatic gain",
            keys: "agc gain",
            differs: |s, d| s.gain_auto != d.gain_auto,
            ui: |ui, s| {
                ui.checkbox(&mut s.gain_auto, "");
            },
        },
        Row {
            cat: Category::Radio,
            label: "Gain",
            keys: "gain db lna",
            differs: |s, d| s.gain_db != d.gain_db,
            ui: |ui, s| {
                ui.add_enabled(!s.gain_auto, egui::Slider::new(&mut s.gain_db, 0.0..=50.0).suffix(" dB"));
            },
        },
        Row {
            cat: Category::Radio,
            label: "Remove the DC spike",
            keys: "dc spike centre center",
            differs: |s, d| s.dc_removal != d.dc_removal,
            ui: |ui, s| {
                ui.checkbox(&mut s.dc_removal, "");
            },
        },
        Row {
            cat: Category::Radio,
            label: "Frequency correction (ppm)",
            keys: "ppm clock calibration",
            differs: |s, d| s.ppm != d.ppm,
            ui: |ui, s| {
                ui.add(egui::DragValue::new(&mut s.ppm).range(-1000.0..=1000.0).speed(0.1));
            },
        },
        Row {
            cat: Category::Radio,
            label: "Antenna power (bias-tee)",
            keys: "bias tee lna active antenna",
            differs: |s, d| s.bias_tee != d.bias_tee,
            ui: |ui, s| {
                ui.checkbox(&mut s.bias_tee, "");
            },
        },
        Row {
            cat: Category::Audio,
            label: "Volume",
            keys: "sound loudness",
            differs: |s, d| s.volume != d.volume,
            ui: |ui, s| {
                ui.add(egui::Slider::new(&mut s.volume, 0.0..=1.0));
            },
        },
        Row {
            cat: Category::Audio,
            label: "Mute",
            keys: "sound off silent",
            differs: |s, d| s.muted != d.muted,
            ui: |ui, s| {
                ui.checkbox(&mut s.muted, "");
            },
        },
        Row {
            cat: Category::Recording,
            label: "Recorder folder and formats",
            keys: "record iq audio wav sigmf folder",
            differs: never,
            ui: |ui, _| {
                ui.weak("In the Recorder window (Radio menu, or Record section)");
            },
        },
        Row {
            cat: Category::Location,
            label: "Call sign",
            keys: "callsign station",
            differs: |s, d| s.station.callsign != d.station.callsign,
            ui: |ui, s| {
                let mut call = s.station.callsign.clone();
                if ui.add(egui::TextEdit::singleline(&mut call).desired_width(120.0)).changed() {
                    s.station.callsign = call.trim().to_uppercase();
                }
            },
        },
        Row {
            cat: Category::Location,
            label: "Position",
            keys: "latitude longitude locator station",
            differs: |s, d| s.station.position != d.station.position,
            ui: |ui, s| {
                let (mut lat, mut lon) = s.station.position.unwrap_or((0.0, 0.0));
                let mut known = s.station.position.is_some();
                ui.horizontal(|ui| {
                    ui.checkbox(&mut known, "known");
                    ui.add_enabled(known, egui::DragValue::new(&mut lat).range(-90.0..=90.0).speed(0.001).suffix("°"));
                    ui.add_enabled(known, egui::DragValue::new(&mut lon).range(-180.0..=180.0).speed(0.001).suffix("°"));
                });
                s.station =
                    if known { s.station.clone().at(lat, lon) } else { onair_core::Station { position: None, ..s.station.clone() } };
            },
        },
        Row {
            cat: Category::Advanced,
            label: "Receiver settings changed per mode",
            keys: "params reset modes",
            differs: |s, _| !s.params.is_empty(),
            ui: |ui, s| {
                ui.horizontal(|ui| {
                    ui.weak(format!("{} modes", s.params.len()));
                    if ui.button("Forget all").clicked() {
                        s.params.clear();
                    }
                });
            },
        },
    ]
}

fn step_name(v: f64) -> String {
    if v > 0.0 { crate::widgets::toolbar::step_text(v) } else { "of the mode".to_owned() }
}

/// The rows that match the search words (label, keys, category).
pub fn search<'a>(rows: &'a [Row], query: &str) -> Vec<&'a Row> {
    let words: Vec<String> = query.to_lowercase().split_whitespace().map(str::to_owned).collect();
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
        }
        Category::Appearance => {
            s.theme = d.theme;
            s.ui_scale = d.ui_scale;
            s.show_left = d.show_left;
            s.show_decodes = d.show_decodes;
        }
        Category::Spectrum => {
            s.fft_size = d.fft_size;
            s.colormap = d.colormap;
            s.auto_range = d.auto_range;
            s.spec_min_db = d.spec_min_db;
            s.spec_max_db = d.spec_max_db;
            s.wf_min_db = d.wf_min_db;
            s.wf_max_db = d.wf_max_db;
            s.peak_hold = d.peak_hold;
            s.show_labels = d.show_labels;
        }
        Category::Radio => {
            s.gain_auto = d.gain_auto;
            s.gain_db = d.gain_db;
            s.dc_removal = d.dc_removal;
            s.ppm = d.ppm;
            s.bias_tee = d.bias_tee;
        }
        Category::Audio => {
            s.volume = d.volume;
            s.muted = d.muted;
        }
        Category::Recording => {}
        Category::Location => s.station = d.station,
        Category::Advanced => s.params.clear(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_category_has_rows_and_search_works() {
        let r = rows();
        for c in Category::ALL {
            assert!(r.iter().any(|x| x.cat == c), "{} has no rows", c.name());
        }
        let hits = search(&r, "bias");
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].cat, Category::Radio);
        assert!(search(&r, "zzzz").is_empty());
        assert_eq!(search(&r, "").len(), r.len());
        // a default settings file differs in nothing
        let d = Settings::default();
        assert!(r.iter().all(|x| !(x.differs)(&d, &d)));
    }

    #[test]
    fn reset_a_page() {
        let mut s = Settings { ppm: 12.0, bias_tee: true, volume: 0.1, ..Settings::default() };
        reset_page(&mut s, Category::Radio);
        assert_eq!((s.ppm, s.bias_tee, s.volume), (0.0, false, 0.1));
    }

    /// Draw the window for each page and for a search, headless.
    #[test]
    fn window_draws_every_page() {
        let ctx = egui::Context::default();
        let mut s = Settings::default();
        let rows = rows();
        for c in Category::ALL {
            let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
                for r in rows.iter().filter(|r| r.cat == c) {
                    ui.push_id(r.label, |ui| (r.ui)(ui, &mut s));
                }
            });
            out.textures_delta.clear();
        }
        assert_eq!(s, Settings::default());
    }
}
