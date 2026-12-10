// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The window of TX studio.

use super::*;
use crate::panels::tx::msgform::form_ui;
use egui::Color32;
use onair_tx::studio::TestKind;

impl StudioPanel {
    fn test_ui(&mut self, ui: &mut Ui) {
        let t = &mut self.s.test;
        ui.horizontal_wrapped(|ui| {
            for k in TestKind::ALL {
                ui.radio_value(&mut t.kind, k, k.name());
            }
        });
        egui::Grid::new("studio_test")
            .num_columns(2)
            .show(ui, |ui| {
                let hz = |ui: &mut Ui, label: &str, v: &mut f64| {
                    ui.label(label);
                    ui.add(
                        egui::DragValue::new(v)
                            .range(-10e6..=10e6)
                            .speed(10.0)
                            .suffix(" Hz"),
                    );
                    ui.end_row();
                };
                match t.kind {
                    TestKind::Tone => hz(ui, "Frequency", &mut t.tone_hz),
                    TestKind::TwoTone => {
                        hz(ui, "First tone", &mut t.tone_hz);
                        hz(ui, "Second tone", &mut t.tone2_hz);
                    }
                    TestKind::MultiTone => {
                        ui.label("Tones");
                        ui.add(egui::DragValue::new(&mut t.tones).range(1..=256));
                        ui.end_row();
                        hz(ui, "Spacing", &mut t.spacing_hz);
                    }
                    TestKind::Sweep => {
                        hz(ui, "From", &mut t.sweep_from_hz);
                        hz(ui, "To", &mut t.sweep_to_hz);
                        ui.label("Sweep time");
                        ui.add(
                            egui::DragValue::new(&mut t.sweep_s)
                                .range(0.001..=60.0)
                                .speed(0.01)
                                .suffix(" s"),
                        );
                        ui.end_row();
                    }
                    TestKind::Noise => hz(ui, "Bandwidth (0: all)", &mut t.noise_bw_hz),
                    TestKind::Pulses => {
                        ui.label("Pulse");
                        ui.add(
                            egui::DragValue::new(&mut t.pulse_ms)
                                .range(0.01..=10_000.0)
                                .suffix(" ms"),
                        );
                        ui.end_row();
                        ui.label("Period");
                        ui.add(
                            egui::DragValue::new(&mut t.period_ms)
                                .range(0.02..=60_000.0)
                                .suffix(" ms"),
                        );
                        ui.end_row();
                    }
                    TestKind::Carrier => {}
                }
                ui.label("Level");
                ui.add(egui::Slider::new(&mut t.level, 0.0..=1.0));
                ui.end_row();
                ui.label("Sample rate");
                ui.add(
                    egui::DragValue::new(&mut self.s.rate)
                        .range(1000.0..=20e6)
                        .speed(1000.0)
                        .suffix(" Hz"),
                );
                ui.end_row();
            });
    }

    fn mode_ui(&mut self, ui: &mut Ui) {
        let cur = onair_modes::registry::lookup(&self.s.mode).map_or("?", |d| d.info.name);
        egui::ComboBox::from_id_salt("studio_mode")
            .selected_text(cur)
            .height(400.0)
            .show_ui(ui, |ui| {
                for d in onair_modes::registry::all() {
                    let id = d.info.id.0;
                    let form = msg::form(id).is_some();
                    if d.generator.is_none() && !form {
                        continue;
                    }
                    let text = if form {
                        format!("{}  (message)", d.info.name)
                    } else {
                        d.info.name.to_owned()
                    };
                    if ui.selectable_label(self.s.mode == id, text).clicked() {
                        self.s.mode = id.to_owned();
                    }
                }
            });
        let Some(form) =
            onair_modes::registry::lookup(&self.s.mode).and_then(|d| msg::form(d.info.id.0))
        else {
            ui.small("The mode's test signal, with its parameters as the receiver's built-in test signal.");
            return;
        };
        ui.horizontal(|ui| {
            ui.radio_value(&mut self.s.message, true, "Message");
            ui.radio_value(&mut self.s.message, false, "Test signal");
        });
        if self.s.message {
            let v = self
                .s
                .msg
                .entry(form.mode.to_owned())
                .or_insert_with(|| form.defaults());
            form_ui(ui, form, v, "studio_form");
        }
    }

    fn output_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.s.snr_on, "Noise, SNR");
            ui.add_enabled(
                self.s.snr_on,
                egui::DragValue::new(&mut self.s.snr_db)
                    .range(-30.0..=80.0)
                    .suffix(" dB"),
            );
            ui.checkbox(&mut self.s.cfo_on, "Frequency offset");
            ui.add_enabled(
                self.s.cfo_on,
                egui::DragValue::new(&mut self.s.cfo_hz)
                    .range(-1e6..=1e6)
                    .suffix(" Hz"),
            );
        });
        ui.horizontal(|ui| {
            let busy = self.check.is_some();
            let can = self.s.source == Source::Mode && self.signal.is_some();
            if ui.add_enabled(can && !busy, egui::Button::new("Run the decoder check")).clicked() {
                self.run_check();
            }
            if busy {
                ui.weak("working...");
            }
            ui.small("The mode's own receiver on the signal above. Slotted modes (FT8, WSPR, ...) follow the UTC clock: check those in the receiver.");
        });
        if let Some(l) = &self.check_lines {
            if l.is_empty() {
                ui.colored_label(Color32::YELLOW, "No decode.");
            } else {
                ui.label(format!("{} decodes:", l.len()));
                egui::ScrollArea::vertical()
                    .id_salt("studio_check")
                    .max_height(100.0)
                    .show(ui, |ui| {
                        for s in l {
                            ui.small(s);
                        }
                    });
            }
        }
        ui.separator();
        ui.horizontal(|ui| {
            let f = self
                .s
                .folder
                .as_ref()
                .map_or("(the current folder)".into(), |p| p.display().to_string());
            ui.label(f);
            if ui.button("Folder...").clicked()
                && let Some(p) = rfd::FileDialog::new().pick_folder()
            {
                self.s.folder = Some(p);
            }
            ui.add(egui::TextEdit::singleline(&mut self.s.base).desired_width(120.0));
            egui::ComboBox::from_id_salt("studio_fmt")
                .selected_text(self.s.format.name())
                .show_ui(ui, |ui| {
                    for f in FileFormat::ALL {
                        ui.selectable_value(&mut self.s.format, f, f.name());
                    }
                });
        });
        ui.horizontal(|ui| {
            ui.label("Centre (metadata)");
            ui.add(
                egui::DragValue::new(&mut self.s.center_mhz)
                    .range(0.0..=10_000.0)
                    .speed(0.001)
                    .suffix(" MHz"),
            );
            let has = self.signal.is_some();
            if ui
                .add_enabled(has, egui::Button::new("Save to IQ file"))
                .clicked()
            {
                self.save_iq();
            }
            let playing = self.play.as_ref().is_some_and(|p| p.running());
            if playing {
                if ui.button("Stop").clicked()
                    && let Some(p) = &mut self.play
                {
                    p.stop();
                }
                ui.label("playing to the dummy load");
            } else if ui
                .add_enabled(has, egui::Button::new("Play to the dummy load"))
                .on_hover_text("Through the output stage of a transmission; no RF")
                .clicked()
            {
                self.play_dummy();
            }
        });
        if let Some(p) = self.play.as_ref().filter(|p| !p.running()) {
            let st = p.stats();
            ui.small(format!(
                "Played {:.1} s, peak {:.2}, limited {:.2} %",
                st.seconds, st.peak, st.limited_pct
            ));
        }
        if !self.file_msg.is_empty() {
            ui.small(&self.file_msg);
        }
    }

    pub(super) fn studio_ui(&mut self, ui: &mut Ui) {
        ui.small("A bench for signals: nothing here is transmitted and no radio is used. To send on air, use the Transmit page.");
        ui.horizontal(|ui| {
            ui.radio_value(&mut self.s.source, Source::Test, "Test signal");
            ui.radio_value(&mut self.s.source, Source::Mode, "Mode");
            ui.label("Length");
            ui.add(
                egui::DragValue::new(&mut self.s.seconds)
                    .range(0.01..=600.0)
                    .speed(0.1)
                    .suffix(" s"),
            );
            if ui.button("Generate").clicked() {
                self.generate();
            }
            if self.busy() {
                ui.weak("working...");
            }
        });
        match self.s.source {
            Source::Test => self.test_ui(ui),
            Source::Mode => self.mode_ui(ui),
        }
        if !self.error.is_empty() {
            ui.colored_label(Color32::YELLOW, &self.error);
        }
        ui.separator();
        let center = self.s.center_mhz * 1e6;
        match &self.shown {
            Some(p) => {
                if let Some(sig) = &self.signal {
                    ui.small(format!(
                        "{}: {:.3} s at {}",
                        sig.label,
                        sig.iq.len() as f64 / sig.rate,
                        crate::format::format_rate(sig.rate)
                    ));
                }
                self.plots.show(ui, p, center, "studio")
            }
            None => {
                ui.small("No signal yet.");
            }
        }
        ui.separator();
        self.output_ui(ui);
    }
}
