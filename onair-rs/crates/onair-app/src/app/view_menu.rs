// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Menu items of the C++ app that are not about the spectrum: File > Start
//! receiver, View > Text, Time, Power, Reset view and Full screen, the
//! Help links, "Clear all", and the keys of these commands.

use super::OnAirApp;
use super::palette::PaletteUi;
use crate::colormap::ColorMap;
use crate::settings::FFT_SIZES;
use egui::{Key, KeyboardShortcut, Modifiers, RichText, Ui, ViewportCommand};

/// The sizes of View > Text.
pub(super) const TEXT_SIZES: &[(&str, f32)] = &[
    ("Small", 0.85),
    ("Normal", 1.0),
    ("Large", 1.2),
    ("Larger", 1.4),
    ("Largest", 1.7),
];

const KEY_FULL_SCREEN: KeyboardShortcut = KeyboardShortcut::new(Modifiers::NONE, Key::F11);
const KEY_PALETTE: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::K);

/// State of these commands that is not saved.
#[derive(Default)]
pub(super) struct Extras {
    pub palette: PaletteUi,
    pub full_screen: bool,
    /// The top of the area where the panel windows can be (below the tabs).
    pub panel_top: f32,
    /// "Ask before OnAir closes": the question is open / the answer was yes.
    pub ask_quit: bool,
    pub quit_ok: bool,
    pub lessons: super::lessons::LessonsUi,
    pub touch_applied: Option<(bool, bool)>,
}

/// A command that a menu, a key or the command palette can run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Cmd {
    StartStop,
    OpenFile,
    Settings,
    Station,
    FullScreen,
    ResetView,
    ClearAll,
    LeftPanel,
    RightPanel,
    Mute,
    About,
    Quit,
}

impl Cmd {
    pub const ALL: [Cmd; 12] = [
        Cmd::StartStop,
        Cmd::OpenFile,
        Cmd::Settings,
        Cmd::Station,
        Cmd::FullScreen,
        Cmd::ResetView,
        Cmd::ClearAll,
        Cmd::LeftPanel,
        Cmd::RightPanel,
        Cmd::Mute,
        Cmd::About,
        Cmd::Quit,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Cmd::StartStop => "Start or stop the receiver",
            Cmd::OpenFile => "Open IQ file",
            Cmd::Settings => "Settings",
            Cmd::Station => "Station",
            Cmd::FullScreen => "Full screen",
            Cmd::ResetView => "Reset view",
            Cmd::ClearAll => "Clear all",
            Cmd::LeftPanel => "Show or hide the left panel",
            Cmd::RightPanel => "Show or hide the right panel",
            Cmd::Mute => "Mute or unmute",
            Cmd::About => "About OnAir",
            Cmd::Quit => "Quit",
        }
    }
}

impl OnAirApp {
    pub(super) fn run_cmd(&mut self, ctx: &egui::Context, cmd: Cmd) {
        match cmd {
            Cmd::StartStop if self.snap.running => self.stop(),
            Cmd::StartStop => self.start(),
            Cmd::OpenFile => self.open_file(),
            Cmd::Settings => self.settings_window.open = true,
            Cmd::Station => self.station_open = true,
            Cmd::FullScreen => {
                self.extras.full_screen = !self.extras.full_screen;
                ctx.send_viewport_cmd(ViewportCommand::Fullscreen(self.extras.full_screen));
            }
            Cmd::ResetView => self.reset_view(),
            Cmd::ClearAll => self.clear_all(),
            Cmd::LeftPanel => self.s.show_left = !self.s.show_left,
            Cmd::RightPanel => self.s.show_decodes = !self.s.show_decodes,
            Cmd::Mute => self.s.muted = !self.s.muted,
            Cmd::About => self.about_open = true,
            Cmd::Quit => ctx.send_viewport_cmd(ViewportCommand::Close),
        }
    }

    /// The default view: the two panels, the whole band, automatic levels.
    /// The radio, the mode and the frequency do not change.
    pub(super) fn reset_view(&mut self) {
        let d = crate::settings::Settings::default();
        let s = &mut self.s;
        (s.show_left, s.show_decodes, s.zoom, s.spec_frac) =
            (d.show_left, d.show_decodes, d.zoom, d.spec_frac);
        (
            s.auto_range,
            s.spec_min_db,
            s.spec_max_db,
            s.wf_min_db,
            s.wf_max_db,
        ) = (
            d.auto_range,
            d.spec_min_db,
            d.spec_max_db,
            d.wf_min_db,
            d.wf_max_db,
        );
        (s.show_labels, s.ui_scale) = (d.show_labels, d.ui_scale);
        self.view_pan = 0.0;
        self.spectrum.reset_peak();
    }

    /// "Clear all" of the C++ top bar: the decodes, the text, the peak hold
    /// and the waterfall. Files and memories are not touched.
    pub(super) fn clear_all(&mut self) {
        self.decodes.log.clear();
        self.text.clear();
        self.decode_count = 0;
        self.spectrum.reset_peak();
        self.waterfall.clear();
    }

    /// The keys of the commands (not while a text box has the keyboard for
    /// the plain keys).
    pub(super) fn shortcuts(&mut self, ctx: &egui::Context) {
        if ctx.input_mut(|i| i.consume_shortcut(&KEY_PALETTE)) {
            self.extras.palette.toggle();
        }
        if ctx.input_mut(|i| i.consume_shortcut(&KEY_FULL_SCREEN)) {
            self.run_cmd(ctx, Cmd::FullScreen);
        }
        self.confirm_quit(ctx);
    }

    /// Settings > General > "Ask before OnAir closes".
    fn confirm_quit(&mut self, ctx: &egui::Context) {
        let e = &mut self.extras;
        if self.s.prefs.confirm_quit && !e.quit_ok && ctx.input(|i| i.viewport().close_requested())
        {
            ctx.send_viewport_cmd(ViewportCommand::CancelClose);
            e.ask_quit = true;
        }
        if !e.ask_quit {
            return;
        }
        egui::Window::new("Close OnAir?")
            .id(egui::Id::unique("confirm-quit"))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ctx, |ui| {
                ui.label(if self.snap.running {
                    "The receiver is running. Recordings stop when OnAir closes."
                } else {
                    "Close the program?"
                });
                ui.horizontal(|ui| {
                    if ui.button("Close OnAir").clicked() {
                        (e.quit_ok, e.ask_quit) = (true, false);
                        ctx.send_viewport_cmd(ViewportCommand::Close);
                    }
                    if ui.button("Cancel").clicked() {
                        e.ask_quit = false;
                    }
                });
            });
    }

    /// File > Start receiver / Stop receiver.
    pub(super) fn file_start_item(&mut self, ui: &mut Ui) {
        let label = if self.snap.running {
            "Stop receiver"
        } else {
            "Start receiver"
        };
        if ui.button(label).clicked() {
            ui.close();
            self.run_cmd(ui.ctx(), Cmd::StartStop);
        }
        ui.separator();
        ui.menu_button("Workspaces", |ui| {
            ui.label(
                RichText::new("All the settings under a name: save, load, delete")
                    .weak()
                    .small(),
            );
            crate::workspaces::ui(ui, &mut self.s);
        });
        ui.checkbox(&mut self.s.prefs.streamer, "Streamer mode")
            .on_hover_text("Hide the call sign, the position and file paths on the screen");
        ui.separator();
    }

    /// The items of the View menu after the theme.
    pub(super) fn view_items(&mut self, ui: &mut Ui) {
        ui.checkbox(&mut self.s.prefs.touch, "Touch interface")
            .on_hover_text(
                "Larger buttons, sliders and scroll bars, for a touch screen or a small screen",
            );
        ui.menu_button("Text", |ui| {
            for (name, scale) in TEXT_SIZES {
                ui.radio_value(&mut self.s.ui_scale, *scale, *name);
            }
        });
        ui.menu_button("Time", |ui| {
            let p = &mut self.s.prefs;
            ui.radio_value(&mut p.local_time, false, "UTC");
            ui.radio_value(&mut p.local_time, true, "Local time");
            ui.add_enabled_ui(p.local_time, |ui| {
                ui.horizontal(|ui| {
                    ui.label("UTC");
                    let mut hours = p.utc_offset_min as f32 / 60.0;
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
                        p.utc_offset_min = (hours * 4.0).round() as i32 * 15;
                    }
                });
            });
        });
        ui.menu_button("Power and system", |ui| {
            let p = &mut self.s.prefs;
            ui.checkbox(&mut p.low_power, "Low power").on_hover_text("The screen is drawn 10 times per second. The receiver does not change.");
            ui.checkbox(&mut p.save_power_hidden, "Reduce CPU when hidden").on_hover_text("The screen is drawn 2 times per second while the window is minimized or not in front.");
        });
        if ui
            .button("Reset view")
            .on_hover_text("The two panels, the whole band and automatic levels")
            .clicked()
        {
            ui.close();
            self.reset_view();
        }
        if ui
            .button("Clear all")
            .on_hover_text("Clear the decodes, the text, the peak hold and the waterfall")
            .clicked()
        {
            ui.close();
            self.clear_all();
        }
        if ui.button("Controls (keys and mouse)…").clicked() {
            ui.close();
            self.settings_window.open = true;
            self.settings_window.search.clear();
            self.settings_window.cat = super::settings_window::Category::Keyboard;
        }
        let mut full = self.extras.full_screen;
        if ui
            .add(
                egui::Button::selectable(full, "Full screen")
                    .shortcut_text(ui.ctx().format_shortcut(&KEY_FULL_SCREEN)),
            )
            .clicked()
        {
            ui.close();
            full = !full;
            self.run_cmd(ui.ctx(), Cmd::FullScreen);
        }
        let _ = full;
        ui.separator();
    }

    /// The items of the Help menu before About.
    pub(super) fn help_items(&mut self, ui: &mut Ui) {
        self.lessons_items(ui);
        if ui
            .add(
                egui::Button::new("Command palette…")
                    .shortcut_text(ui.ctx().format_shortcut(&KEY_PALETTE)),
            )
            .clicked()
        {
            ui.close();
            self.extras.palette.toggle();
        }
        if ui.button("Voice monitor…").clicked() {
            ui.close();
            self.open_panel("audio_voice");
        }
        ui.separator();
        ui.label(RichText::new(onair_core::FORK_NAME).weak());
        ui.hyperlink_to("Documentation", format!("{}#readme", onair_core::FORK_URL));
        ui.hyperlink_to(
            "Troubleshooting",
            format!(
                "{}/blob/main/onair-rs/docs/TROUBLESHOOTING.md",
                onair_core::FORK_URL
            ),
        );
        ui.hyperlink_to("Report a problem", onair_core::ISSUES_URL);
        ui.hyperlink_to("Releases", onair_core::RELEASES_URL);
        ui.separator();
    }
}

impl OnAirApp {
    /// The spectrum and waterfall options: View menu and the left "Display" section.
    pub(super) fn display_items(&mut self, ui: &mut Ui) {
        ui.checkbox(&mut self.s.peak_hold, "Peak hold");
        if ui.button("Reset peak hold").clicked() {
            self.spectrum.reset_peak();
        }
        ui.separator();
        ui.menu_button("FFT size", |ui| {
            let p = &mut self.s.prefs;
            if ui.radio(p.fft_auto, "Automatic").clicked() {
                p.fft_auto = true;
            }
            for n in FFT_SIZES {
                if ui
                    .radio(!p.fft_auto && self.s.fft_size == n, n.to_string())
                    .clicked()
                {
                    (self.s.fft_size, p.fft_auto) = (n, false);
                }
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
                ui.add(
                    egui::DragValue::new(&mut self.s.spec_min_db)
                        .range(-200.0..=0.0)
                        .suffix(" dB"),
                );
                ui.add(
                    egui::DragValue::new(&mut self.s.spec_max_db)
                        .range(-200.0..=20.0)
                        .suffix(" dB"),
                );
                ui.end_row();
                ui.label("Waterfall");
                ui.add(
                    egui::DragValue::new(&mut self.s.wf_min_db)
                        .range(-200.0..=0.0)
                        .suffix(" dB"),
                );
                ui.add(
                    egui::DragValue::new(&mut self.s.wf_max_db)
                        .range(-200.0..=20.0)
                        .suffix(" dB"),
                );
                ui.end_row();
            });
        });
    }
}
