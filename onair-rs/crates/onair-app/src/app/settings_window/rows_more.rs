// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! More rows of the Settings window: Units, Performance, Privacy,
//! Keyboard and mouse, Profiles, and the height and locator of Location.

use super::{Category, Row};
use crate::settings::Settings;

/// The keys and mouse actions of the app (Settings > Keyboard and mouse).
pub const CONTROLS: &[(&str, &str)] = &[
    (
        "Ctrl+K",
        "Command palette: type a command, a window or a mode",
    ),
    ("F11", "Full screen"),
    ("Click on the spectrum", "Tune to the frequency"),
    (
        "Wheel on the spectrum",
        "Tune by one step (or zoom, see Spectrum and waterfall)",
    ),
    ("Ctrl + wheel on the spectrum", "Zoom at the pointer"),
    ("Shift + wheel on the spectrum", "Move the view"),
    ("Right or middle drag on the spectrum", "Move the view"),
    (
        "Right click on the spectrum",
        "Menu: identify the signal, tune, keep",
    ),
    (
        "Wheel or click on a digit of the frequency",
        "Step that digit",
    ),
    ("Up / Down on a digit of the frequency", "Step that digit"),
    (
        "Double click or a digit key on the frequency",
        "Type the frequency in MHz, then Enter",
    ),
    (
        "Escape",
        "Close the typed entry, the palette or the Identify tool",
    ),
];

fn never(_: &Settings, _: &Settings) -> bool {
    false
}

pub fn rows() -> Vec<Row> {
    vec![
        Row {
            cat: Category::Units,
            label: "Clock and time stamps",
            keys: "utc local time zone",
            differs: |s, d| s.prefs.local_time != d.prefs.local_time,
            ui: |ui, s| {
                ui.horizontal(|ui| {
                    ui.radio_value(&mut s.prefs.local_time, false, "UTC");
                    ui.radio_value(&mut s.prefs.local_time, true, "Local time");
                });
            },
        },
        Row {
            cat: Category::Units,
            label: "Local time minus UTC",
            keys: "time zone offset hours",
            differs: |s, d| s.prefs.utc_offset_min != d.prefs.utc_offset_min,
            ui: |ui, s| {
                let mut hours = s.prefs.utc_offset_min as f32 / 60.0;
                if ui
                    .add(
                        egui::DragValue::new(&mut hours)
                            .range(-14.0..=14.0)
                            .speed(0.25)
                            .fixed_decimals(2)
                            .suffix(" h"),
                    )
                    .changed()
                {
                    s.prefs.utc_offset_min = (hours * 4.0).round() as i32 * 15;
                }
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "The mouse wheel on the spectrum",
            keys: "wheel scroll zoom tune",
            differs: |s, d| s.prefs.wheel_zooms != d.prefs.wheel_zooms,
            ui: |ui, s| {
                ui.horizontal(|ui| {
                    ui.radio_value(&mut s.prefs.wheel_zooms, false, "tunes");
                    ui.radio_value(&mut s.prefs.wheel_zooms, true, "zooms");
                });
            },
        },
        Row {
            cat: Category::General,
            label: "Ask before OnAir closes",
            keys: "confirm quit exit close",
            differs: |s, d| s.prefs.confirm_quit != d.prefs.confirm_quit,
            ui: |ui, s| {
                ui.checkbox(&mut s.prefs.confirm_quit, "");
            },
        },
        Row {
            cat: Category::General,
            label: "Frequency at the start",
            keys: "start startup frequency last fixed launch",
            differs: |s, d| s.prefs.startup_fixed != d.prefs.startup_fixed,
            ui: |ui, s| {
                ui.radio_value(&mut s.prefs.startup_fixed, false, "the last frequency");
                ui.radio_value(&mut s.prefs.startup_fixed, true, "this frequency:");
                let mut mhz = s.prefs.startup_hz / 1e6;
                if ui
                    .add_enabled(
                        s.prefs.startup_fixed,
                        egui::DragValue::new(&mut mhz)
                            .range(0.0..=6000.0)
                            .speed(0.01)
                            .fixed_decimals(4)
                            .suffix(" MHz"),
                    )
                    .changed()
                {
                    s.prefs.startup_hz = mhz * 1e6;
                }
                if ui.button("Use the current").clicked() {
                    (s.prefs.startup_fixed, s.prefs.startup_hz) = (true, s.center + s.offset);
                }
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "Grid",
            keys: "grid lines spectrum",
            differs: |s, d| s.prefs.hide_grid != d.prefs.hide_grid,
            ui: |ui, s| {
                let mut on = !s.prefs.hide_grid;
                ui.checkbox(&mut on, "show the grid lines");
                s.prefs.hide_grid = !on;
            },
        },
        Row {
            cat: Category::Spectrum,
            label: "Noise floor line",
            keys: "noise floor line level spectrum",
            differs: |s, d| s.prefs.floor_line != d.prefs.floor_line,
            ui: |ui, s| {
                ui.checkbox(&mut s.prefs.floor_line, "show a line at the noise floor");
            },
        },
        Row {
            cat: Category::Radio,
            label: "Station search",
            keys: "station search fm broadcast recording file find strongest",
            differs: |s, d| s.prefs.no_station_search != d.prefs.no_station_search,
            ui: |ui, s| {
                let mut on = !s.prefs.no_station_search;
                ui.checkbox(&mut on, "find a station in a recording of the FM broadcast band").on_hover_text("When the channel of a recording holds no station, the channel moves to the strongest station. Not for a live radio.");
                s.prefs.no_station_search = !on;
            },
        },
        Row {
            cat: Category::Radio,
            label: "Click on the spectrum",
            keys: "click double tune mouse action drag",
            differs: |s, d| s.prefs.double_click_tunes != d.prefs.double_click_tunes,
            ui: |ui, s| {
                ui.radio_value(&mut s.prefs.double_click_tunes, false, "a click tunes");
                ui.radio_value(
                    &mut s.prefs.double_click_tunes,
                    true,
                    "a double click tunes",
                )
                .on_hover_text("A drag tunes in the two cases");
            },
        },
        Row {
            cat: Category::Appearance,
            label: "Reduce motion",
            keys: "motion animation reduce still accessibility",
            differs: |s, d| s.prefs.reduce_motion != d.prefs.reduce_motion,
            ui: |ui, s| {
                ui.checkbox(&mut s.prefs.reduce_motion, "no animations");
            },
        },
        Row {
            cat: Category::Appearance,
            label: "High contrast",
            keys: "contrast black white text visible accessibility",
            differs: |s, d| s.prefs.high_contrast != d.prefs.high_contrast,
            ui: |ui, s| {
                ui.checkbox(
                    &mut s.prefs.high_contrast,
                    "more contrast between the text and the background",
                );
            },
        },
        Row {
            cat: Category::Appearance,
            label: "Accent colour",
            keys: "accent colour color selection highlight",
            differs: |s, d| s.prefs.accent != d.prefs.accent,
            ui: |ui, s| {
                egui::ComboBox::from_id_salt("accent")
                    .selected_text(s.prefs.accent.name())
                    .show_ui(ui, |ui| {
                        for a in crate::prefs::Accent::ALL {
                            ui.selectable_value(&mut s.prefs.accent, a, a.name());
                        }
                    });
            },
        },
        Row {
            cat: Category::Appearance,
            label: "Touch interface",
            keys: "touch finger large controls small screen mobile tablet",
            differs: |s, d| s.prefs.touch != d.prefs.touch,
            ui: |ui, s| {
                ui.checkbox(
                    &mut s.prefs.touch,
                    "larger buttons, sliders and scroll bars",
                );
            },
        },
        Row {
            cat: Category::Performance,
            label: "Low power",
            keys: "cpu battery frames single board computer raspberry",
            differs: |s, d| s.prefs.low_power != d.prefs.low_power,
            ui: |ui, s| {
                ui.checkbox(
                    &mut s.prefs.low_power,
                    "draw the screen 10 times per second",
                );
            },
        },
        Row {
            cat: Category::Performance,
            label: "Reduce CPU when hidden",
            keys: "cpu minimized background power",
            differs: |s, d| s.prefs.save_power_hidden != d.prefs.save_power_hidden,
            ui: |ui, s| {
                ui.checkbox(
                    &mut s.prefs.save_power_hidden,
                    "draw 2 times per second when the window is not in front",
                );
            },
        },
        Row {
            cat: Category::Performance,
            label: "FFT size of the spectrum",
            keys: "cpu fft bins",
            differs: |s, d| s.fft_size != d.fft_size,
            ui: |ui, s| {
                egui::ComboBox::from_id_salt("perf-fft")
                    .selected_text(s.fft_size.to_string())
                    .show_ui(ui, |ui| {
                        for n in crate::settings::FFT_SIZES {
                            ui.selectable_value(&mut s.fft_size, n, n.to_string());
                        }
                    });
            },
        },
        Row {
            cat: Category::Privacy,
            label: "Streamer mode",
            keys: "hide location call sign position paths stream screen share",
            differs: |s, d| s.prefs.streamer != d.prefs.streamer,
            ui: |ui, s| {
                ui.checkbox(
                    &mut s.prefs.streamer,
                    "hide the call sign, the position and file paths on the screen",
                );
            },
        },
        Row {
            cat: Category::Location,
            label: "Height",
            keys: "altitude antenna metres",
            differs: |s, d| s.station.altitude_m != d.station.altitude_m,
            ui: |ui, s| {
                ui.add(
                    egui::DragValue::new(&mut s.station.altitude_m)
                        .range(-500.0..=10_000.0)
                        .suffix(" m"),
                );
            },
        },
        Row {
            cat: Category::Location,
            label: "Locator",
            keys: "maidenhead grid square",
            differs: never,
            ui: |ui, s| {
                if s.prefs.streamer {
                    ui.weak("hidden (streamer mode)");
                    return;
                }
                let id = egui::Id::unique("settings-locator");
                let mut text = ui
                    .data(|d| d.get_temp::<String>(id))
                    .unwrap_or_else(|| s.station.locator().unwrap_or_default());
                let r = ui.add(
                    egui::TextEdit::singleline(&mut text)
                        .desired_width(90.0)
                        .hint_text("LO71ab"),
                );
                r.widget_info(|| egui::WidgetInfo::labeled(egui::Role::TextInput, true, "Locator"));
                if r.lost_focus() {
                    // the centre of the square becomes the position
                    if let Some(sq) = onair_geo::locator::from_locator(&text) {
                        s.station = s.station.clone().at(sq.lat, sq.lon);
                    }
                    ui.data_mut(|d| d.remove::<String>(id));
                } else if r.has_focus() {
                    ui.data_mut(|d| d.insert_temp(id, text));
                }
            },
        },
        Row {
            cat: Category::Keyboard,
            label: "Keys and mouse",
            keys: "shortcut controls wheel click hotkey",
            differs: never,
            ui: |ui, _| {
                egui::Grid::new("controls-grid")
                    .num_columns(2)
                    .spacing([16.0, 3.0])
                    .show(ui, |ui| {
                        for (key, what) in CONTROLS {
                            ui.monospace(*key);
                            ui.label(*what);
                            ui.end_row();
                        }
                    });
            },
        },
        Row {
            cat: Category::Profiles,
            label: "Profiles (workspaces)",
            keys: "save load switch import export workspace",
            differs: never,
            ui: |ui, s| crate::workspaces::ui(ui, s),
        },
    ]
}
