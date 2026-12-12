// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The rows of the Settings window: one row for each setting.

use super::{Category, Row};
use crate::colormap::ColorMap;
use crate::settings::{Settings, Theme};

fn never(_: &Settings, _: &Settings) -> bool {
    false
}

/// The rows of the first sections (`rows_more` has the others).
pub fn rows() -> Vec<Row> {
    vec![
        Row {
            cat: Category::General,
            label: "Start the receiver when RustyAirSDR starts",
            keys: "autostart launch",
            differs: |s, d| s.start_on_launch != d.start_on_launch,
            ui: |ui, s| {
                crate::widgets::named_checkbox(ui, &mut s.start_on_launch, "Start the receiver when RustyAirSDR starts");
            },
        },
        Row {
            cat: Category::General,
            label: "Tuning step",
            keys: "step click spectrum",
            differs: |s, d| s.tune_step != d.tune_step,
            ui: |ui, s| {
                egui::ComboBox::from_id_salt("set-step")
                    .selected_text(step_name(s.tune_step))
                    .show_ui(ui, |ui| {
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
                ui.add(
                    egui::Slider::new(&mut s.ui_scale, 0.5..=3.0)
                        .step_by(0.05)
                        .suffix(" x"),
                );
            },
        },
        Row {
            cat: Category::Appearance,
            label: "Left panel",
            keys: "sidebar source record gain tuner",
            differs: |s, d| s.show_left != d.show_left,
            ui: |ui, s| {
                crate::widgets::named_checkbox(ui, &mut s.show_left, "Left panel");
            },
        },
        Row {
            cat: Category::Appearance,
            label: "Right panel (the mode)",
            keys: "decodes outputs",
            differs: |s, d| s.show_decodes != d.show_decodes,
            ui: |ui, s| {
                crate::widgets::named_checkbox(ui, &mut s.show_decodes, "Right panel (the mode)");
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "FFT size",
            keys: "fft resolution bins rbw",
            differs: |s, d| s.fft_size != d.fft_size || s.prefs.fft_auto != d.prefs.fft_auto,
            ui: |ui, s| {
                crate::prefs::fft_choice(ui, "set-fft", &mut s.fft_size, &mut s.prefs);
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "Waterfall colours",
            keys: "colormap palette",
            differs: |s, d| s.colormap != d.colormap,
            ui: |ui, s| {
                egui::ComboBox::from_id_salt("set-cmap")
                    .selected_text(s.colormap.name())
                    .show_ui(ui, |ui| {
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
                crate::widgets::named_checkbox(ui, &mut s.auto_range, "Automatic levels");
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
                        ui.add(
                            egui::DragValue::new(&mut s.spec_min_db)
                                .range(-200.0..=0.0)
                                .suffix(" dB"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut s.spec_max_db)
                                .range(-200.0..=20.0)
                                .suffix(" dB"),
                        );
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
                        ui.add(
                            egui::DragValue::new(&mut s.wf_min_db)
                                .range(-200.0..=0.0)
                                .suffix(" dB"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut s.wf_max_db)
                                .range(-200.0..=20.0)
                                .suffix(" dB"),
                        );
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
                crate::widgets::named_checkbox(ui, &mut s.peak_hold, "Peak hold");
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "Labels on the spectrum",
            keys: "channel label",
            differs: |s, d| s.show_labels != d.show_labels,
            ui: |ui, s| {
                crate::widgets::named_checkbox(ui, &mut s.show_labels, "Labels on the spectrum");
            },
        },
        Row {
            cat: Category::Radio,
            label: "Automatic gain",
            keys: "agc gain",
            differs: |s, d| s.gain_auto != d.gain_auto,
            ui: |ui, s| {
                crate::widgets::named_checkbox(ui, &mut s.gain_auto, "Automatic gain");
            },
        },
        Row {
            cat: Category::Radio,
            label: "Gain",
            keys: "gain db lna",
            differs: |s, d| s.gain_db != d.gain_db,
            ui: |ui, s| {
                ui.add_enabled(
                    !s.gain_auto,
                    egui::Slider::new(&mut s.gain_db, 0.0..=50.0).suffix(" dB"),
                );
            },
        },
        Row {
            cat: Category::Radio,
            label: "DC spike",
            keys: "dc spike centre center tune beside remove",
            differs: |s, d| s.dc_removal != d.dc_removal || s.prefs.dc_remove_only != d.prefs.dc_remove_only,
            ui: |ui, s| {
                crate::prefs::dc_choice(ui, "set-dc", &mut s.dc_removal, &mut s.prefs);
            },
        },
        Row {
            cat: Category::Radio,
            label: "Correct IQ imbalance",
            keys: "iq imbalance image mirror",
            differs: |s, d| s.iq_correction != d.iq_correction,
            ui: |ui, s| {
                crate::widgets::named_checkbox(ui, &mut s.iq_correction, "Correct IQ imbalance");
            },
        },
        Row {
            cat: Category::Radio,
            label: "Frequency correction (ppm)",
            keys: "ppm clock calibration",
            differs: |s, d| s.ppm != d.ppm,
            ui: |ui, s| {
                ui.add(
                    egui::DragValue::new(&mut s.ppm)
                        .range(-1000.0..=1000.0)
                        .speed(0.1),
                );
            },
        },
        Row {
            cat: Category::Radio,
            label: "Antenna power (bias-tee)",
            keys: "bias tee lna active antenna",
            differs: |s, d| s.bias_tee != d.bias_tee,
            ui: |ui, s| {
                crate::widgets::named_checkbox(ui, &mut s.bias_tee, "Antenna power (bias-tee)");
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
                crate::widgets::named_checkbox(ui, &mut s.muted, "Mute");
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
                if s.prefs.streamer {
                    ui.weak("hidden (streamer mode)");
                    return;
                }
                let mut call = s.station.callsign.clone();
                if ui
                    .add(egui::TextEdit::singleline(&mut call).desired_width(120.0))
                    .changed()
                {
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
                if s.prefs.streamer {
                    ui.weak("hidden (streamer mode)");
                    return;
                }
                let (mut lat, mut lon) = s.station.position.unwrap_or((0.0, 0.0));
                let mut known = s.station.position.is_some();
                ui.horizontal(|ui| {
                    ui.checkbox(&mut known, "known");
                    ui.add_enabled(
                        known,
                        egui::DragValue::new(&mut lat)
                            .range(-90.0..=90.0)
                            .speed(0.001)
                            .suffix("°"),
                    );
                    ui.add_enabled(
                        known,
                        egui::DragValue::new(&mut lon)
                            .range(-180.0..=180.0)
                            .speed(0.001)
                            .suffix("°"),
                    );
                });
                s.station = if known {
                    s.station.clone().at(lat, lon)
                } else {
                    rusty_air_sdr_core::Station {
                        position: None,
                        ..s.station.clone()
                    }
                };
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
                    if ui.add_enabled(!s.params.is_empty(), egui::Button::new("Forget all")).on_disabled_hover_text("No mode has saved settings").clicked() {
                        s.params.clear();
                    }
                });
            },
        },
    ]
}

fn step_name(v: f64) -> String {
    if v > 0.0 {
        crate::widgets::toolbar::step_text(v)
    } else {
        "of the mode".to_owned()
    }
}
