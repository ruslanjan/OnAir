// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Help > Setup and lessons: "Get me listening" (one press from a new
//! installation to sound), the short lessons, and the touch interface
//! (larger controls for a finger and for small screens).

use super::OnAirApp;
use crate::settings::{SourceType, Workspace};
use egui::RichText;

/// One lesson: its name and its steps (what to do, in order).
pub(super) struct Lesson {
    pub name: &'static str,
    pub steps: &'static [&'static str],
}

pub(super) const LESSONS: &[Lesson] = &[
    Lesson {
        name: "1. The first signal",
        steps: &[
            "Connect the radio and its antenna. Without a radio, OnAir has a test signal for each mode.",
            "In the left panel, Source > Radio, select the radio. \"Refresh\" looks for radios again.",
            "Push the green Start button at the top left. The spectrum (the line) and the waterfall (the colours) start to move.",
            "FM broadcast is the mode at the first start. Type a station frequency: double-click the large frequency, type the MHz (for example 101.5) and push Enter.",
            "Tick \"Hear this channel\" in Listen and set the volume at the top right. \"Get me listening\" in the Help menu does these steps for you.",
        ],
    },
    Lesson {
        name: "2. Tune",
        steps: &[
            "A click on the spectrum or the waterfall tunes to that frequency. The red line is the tuned frequency; the blue band is the channel.",
            "The mouse wheel on the spectrum tunes by one step. \"step\" below the frequency sets the size of the step.",
            "Put the pointer on a digit of the large frequency and turn the wheel: only that digit changes.",
            "Ctrl + wheel zooms. Shift + wheel, or a drag with the right button, moves the view. View > Reset view shows the whole band again.",
            "The star beside the frequency keeps the frequency and the mode in the Memory window. Push it again to remove them.",
        ],
    },
    Lesson {
        name: "3. Modes and unknown signals",
        steps: &[
            "A mode is a decoder for one kind of signal. \"Modes\" in the top bar, the Mode menu and the Mode section of the left panel list them all. Type in the search box to find one.",
            "A change of the mode does not change the frequency.",
            "For a signal that you do not know: push \"Identify\" above the spectrum, then click the signal. OnAir measures it and proposes modes.",
            "The right panel shows what the mode decodes: Decodes (one line for each message), Text, Images and Tables.",
            "\"Digital voice (auto)\" finds which digital voice system is on the air (DMR, P25, NXDN, D-STAR and others).",
        ],
    },
    Lesson {
        name: "4. Record",
        steps: &[
            "\"Record audio\" in the left panel saves the sound of the channel (WAV or MP3). \"Skip silence\" saves only while there is sound.",
            "\"Record IQ\" saves the raw samples of the radio. You can decode such a file again later, in any mode.",
            "\"Library\" lists the recordings. \"Open\" makes an IQ recording the source: push Start to play it.",
            "\"Rewind\" keeps the last seconds of the radio in memory, so you can save a signal after it ended.",
        ],
    },
    Lesson {
        name: "5. Scan",
        steps: &[
            "The Scan tab looks for signals in a frequency range. In Sweep, type the ranges in MHz (for example 430-440) and push \"Start fast scan\".",
            "Each signal that it finds gets a row. \"Tune\" stops the scan and tunes the receiver to the row, in a mode that fits.",
            "\"Save\" puts a row in the memories. \"Lock\" tells the scan to ignore a frequency.",
            "Hunt stops on each active frequency of a list, so that you hear it.",
        ],
    },
    Lesson {
        name: "6. More receivers and slow computers",
        steps: &[
            "The row at the bottom shows the receivers. \"+\" adds a receiver with its own radio and mode. The speaker selects the receiver that you hear.",
            "On a slow computer: View > Power and system > Low power, a lower sample rate (Tuner > RATE) and a smaller FFT size.",
            "File > Workspaces saves all the settings under a name, for example one workspace for each antenna or task.",
            "Ctrl+K opens the command palette: type some letters of a command, a window or a mode.",
        ],
    },
];

/// The Lessons window.
#[derive(Default)]
pub(super) struct LessonsUi {
    pub open: bool,
    /// What "Get me listening" did, shown in the window.
    pub note: String,
}

impl OnAirApp {
    /// Help > Get me listening: a source, FM broadcast, sound on, Start.
    pub(super) fn get_me_listening(&mut self) {
        let radios = if self.shot.is_some() || cfg!(test) {
            0
        } else {
            onair_source::list_rtl_devices().len()
        };
        let s = &mut self.s;
        let source = if radios > 0 {
            s.source.kind = SourceType::RtlUsb;
            if !(87.5e6..=108e6).contains(&(s.center + s.offset)) {
                (s.center, s.offset) = (98e6, 0.0);
            }
            "the RTL-SDR on USB"
        } else {
            s.source.kind = SourceType::TestSignal;
            s.source.test_follows_mode = true;
            "the test signal (no RTL-SDR was found)"
        };
        (
            s.workspace,
            s.muted,
            s.gain_auto,
            s.show_left,
            s.show_decodes,
        ) = (Workspace::Rx, false, true, true, true);
        s.volume = s.volume.max(0.3);
        s.mode = crate::settings::DEFAULT_MODE;
        self.mode_changed();
        self.start();
        self.extras.lessons.note = format!(
            "OnAir uses {source}, the mode FM broadcast, automatic gain and the sound on. Type the frequency of a station: double-click the large frequency, type the MHz, push Enter."
        );
        self.extras.lessons.open = true;
    }

    pub(super) fn lessons_ui(&mut self, ctx: &egui::Context) {
        if !self.extras.lessons.open {
            return;
        }
        let mut open = true;
        let mut listen = false;
        let p = &mut self.s.prefs;
        let note = &self.extras.lessons.note;
        egui::Window::new("Setup and lessons")
            .id(egui::Id::unique("lessons-window"))
            .open(&mut open)
            .default_size([520.0, 360.0])
            .default_pos([420.0, 170.0])
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui
                        .button("Get me listening")
                        .on_hover_text(
                            "Select a source, FM broadcast and the sound, then start the receiver",
                        )
                        .clicked()
                    {
                        listen = true;
                    }
                    ui.weak("One press from a new installation to sound.");
                });
                if !note.is_empty() {
                    ui.label(RichText::new(note).color(ui.visuals().warn_fg_color));
                }
                ui.separator();
                let lesson = p.lesson.min(LESSONS.len() - 1);
                ui.horizontal_wrapped(|ui| {
                    for (n, l) in LESSONS.iter().enumerate() {
                        if ui.selectable_label(n == lesson, l.name).clicked() {
                            (p.lesson, p.lesson_step) = (n, 0);
                        }
                    }
                });
                ui.separator();
                let l = &LESSONS[p.lesson.min(LESSONS.len() - 1)];
                let step = p.lesson_step.min(l.steps.len() - 1);
                ui.label(RichText::new(format!("Step {} of {}", step + 1, l.steps.len())).weak());
                ui.label(RichText::new(l.steps[step]).size(15.0));
                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(step > 0, egui::Button::new("Back"))
                        .clicked()
                    {
                        p.lesson_step = step - 1;
                    }
                    if step + 1 < l.steps.len() {
                        if ui.button("Next").clicked() {
                            p.lesson_step = step + 1;
                        }
                    } else if p.lesson + 1 < LESSONS.len() {
                        if ui.button("Next lesson").clicked() {
                            (p.lesson, p.lesson_step) = (p.lesson + 1, 0);
                        }
                    } else {
                        ui.weak("This is the last step.");
                    }
                });
            });
        self.s.prefs.first_run_done = true;
        if listen {
            self.get_me_listening();
        }
        if !open {
            self.extras.lessons.open = false;
        }
    }

    /// The items of Help > Setup and lessons.
    pub(super) fn lessons_items(&mut self, ui: &mut egui::Ui) {
        if ui.button("Get me listening").clicked() {
            ui.close();
            self.get_me_listening();
        }
        let label = if self.s.prefs.lesson > 0 || self.s.prefs.lesson_step > 0 {
            "Continue the lessons…"
        } else {
            "Setup and lessons…"
        };
        if ui.button(label).clicked() {
            ui.close();
            self.extras.lessons.open = true;
        }
        ui.separator();
    }

    /// View > Touch interface: larger controls. Applied when it changes.
    pub(super) fn apply_touch(&mut self, ctx: &egui::Context) {
        let touch = self.s.prefs.touch;
        let still = self.s.prefs.reduce_motion;
        if self.extras.touch_applied == Some((touch, still)) {
            return;
        }
        self.extras.touch_applied = Some((touch, still));
        let d = egui::style::Spacing::default();
        ctx.all_styles_mut(|st| {
            st.animation_time = if still {
                0.0
            } else {
                egui::Style::default().animation_time
            };
            let sp = &mut st.spacing;
            if touch {
                sp.interact_size = egui::vec2(48.0, 32.0);
                sp.button_padding = egui::vec2(10.0, 7.0);
                sp.item_spacing = egui::vec2(10.0, 7.0);
                sp.icon_width = 22.0;
                sp.slider_rail_height = 12.0;
                sp.scroll.bar_width = 16.0;
                sp.scroll.floating = false;
            } else {
                (sp.interact_size, sp.button_padding, sp.item_spacing) =
                    (d.interact_size, d.button_padding, d.item_spacing);
                (sp.icon_width, sp.slider_rail_height, sp.scroll) =
                    (d.icon_width, d.slider_rail_height, d.scroll);
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn get_me_listening_starts_fm_with_sound() {
        let ctx = egui::Context::default();
        let mut app = OnAirApp::with_id(&ctx, None, Default::default(), 0);
        app.s.muted = true;
        app.s.volume = 0.0;
        app.get_me_listening();
        assert_eq!(app.s.mode, crate::settings::DEFAULT_MODE);
        assert_eq!(app.s.source.kind, SourceType::TestSignal);
        assert!(!app.s.muted && app.s.volume >= 0.3);
        assert!(app.source_error.is_none() && app.extras.lessons.open);
        // each lesson has steps, and the window draws at each step
        for (n, l) in LESSONS.iter().enumerate() {
            assert!(!l.steps.is_empty());
            (app.s.prefs.lesson, app.s.prefs.lesson_step) = (n, l.steps.len() - 1);
            let mut out = ctx.run_ui(Default::default(), |ui| app.lessons_ui(ui.ctx()));
            out.textures_delta.clear();
        }
        assert!(app.s.prefs.first_run_done);
        app.s.prefs.touch = true;
        app.apply_touch(&ctx);
        assert_eq!(
            ctx.style_of(egui::Theme::Dark).spacing.interact_size.y,
            32.0
        );
    }
}
