// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Send to" (`destinationPanel` of `tx_ui.cpp` and the radio row of `tx_step_settings.cpp`): a radio that
//! can transmit, the dummy load, an IQ file, the network, a sound card; the frequency, the time and the output
//! level.

use super::*;
use state::target_name;

impl TxPanel {
    /// Look for radios on a worker thread.
    fn refresh_radios(&mut self) {
        if self.radios_loading.is_some() {
            return;
        }
        let (tx, rx) = channel();
        self.radios_loading = Some(rx);
        let started = crate::panels::spawn_job(move || {
            let _ = tx.send(onair_tx::radio::find_radios());
        });
        if !started {
            self.radios_loading = None;
        }
    }

    fn radio_ui(&mut self, ui: &mut Ui) {
        if let Some(rx) = &self.radios_loading
            && let Ok(l) = rx.try_recv()
        {
            self.radios_loading = None;
            self.radios = Some(l);
        }
        if self.radios.is_none() {
            self.refresh_radios();
        }
        ui.horizontal(|ui| {
            let shown = if self.s.radio_name.is_empty() {
                "Choose a radio to transmit with".to_owned()
            } else {
                self.s.radio_name.clone()
            };
            egui::ComboBox::from_id_salt("tx_radio")
                .selected_text(shown)
                .width(260.0)
                .show_ui(ui, |ui| {
                    for d in self.radios.iter().flat_map(|l| l.tx.iter()) {
                        let on = self.s.radio_driver == d.driver && self.s.radio_args == d.args;
                        if ui.selectable_label(on, &d.name).clicked() {
                            self.s.radio_driver = d.driver.clone();
                            self.s.radio_args = d.args.clone();
                            self.s.radio_name = d.name.clone();
                        }
                    }
                });
            ui.label("Transmit radio");
            if ui
                .add_enabled(self.radios_loading.is_none(), egui::Button::new("Refresh"))
                .clicked()
            {
                self.radios = None;
                self.refresh_radios();
            }
        });
        match &self.radios {
            None => {
                ui.small("Looking for radios...");
            }
            Some(l) => {
                if l.tx.is_empty() {
                    ui.small(
                        "No radio that can transmit was found. Plug one in (a HackRF) and press Refresh. The dummy load, \
                         an IQ file or the network need no radio.",
                    );
                }
                if !l.receive_only.is_empty() {
                    ui.small(format!(
                        "{} receive-only radios hidden",
                        l.receive_only.len()
                    ))
                    .on_hover_text(l.receive_only.join("\n"));
                }
            }
        }
        egui::CollapsingHeader::new("Driver and arguments")
            .id_salt("tx_radio_manual")
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Driver");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.s.radio_driver).desired_width(80.0),
                    );
                    ui.label("Arguments");
                    ui.add(egui::TextEdit::singleline(&mut self.s.radio_args).desired_width(160.0));
                });
                if !self.s.radio_driver.is_empty()
                    && !onair_tx::radio::can_transmit(&self.s.radio_driver)
                {
                    ui.colored_label(
                        Color32::YELLOW,
                        format!("\"{}\" cannot transmit", self.s.radio_driver),
                    );
                }
            });
        ui.horizontal(|ui| {
            ui.label("Power");
            ui.add(
                egui::DragValue::new(&mut self.s.power_w)
                    .range(0.0..=2000.0)
                    .suffix(" W"),
            )
            .on_hover_text("For the safety check of the licence class");
        });
        if !self.s.safety.radio_output {
            ui.colored_label(Color32::YELLOW, "Radio output is off: tick \"Enable radio output\" in Safety, or the start is refused.");
        }
    }

    fn sound_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            let shown = if self.s.sound_device.is_empty() {
                "the default".to_owned()
            } else {
                self.s.sound_device.clone()
            };
            ui.label("Output");
            egui::ComboBox::from_id_salt("tx_sound")
                .selected_text(shown)
                .show_ui(ui, |ui| {
                    if ui
                        .selectable_label(self.s.sound_device.is_empty(), "the default")
                        .clicked()
                    {
                        self.s.sound_device.clear();
                    }
                    for d in onair_audio::output_devices() {
                        if ui
                            .selectable_label(self.s.sound_device == d.name, &d.name)
                            .clicked()
                        {
                            self.s.sound_device = d.name;
                        }
                    }
                });
            egui::ComboBox::from_id_salt("tx_sound_mode")
                .selected_text(self.s.sound_mode.name())
                .show_ui(ui, |ui| {
                    for m in SoundMode::ALL {
                        ui.selectable_value(&mut self.s.sound_mode, m, m.name());
                    }
                });
            ui.label("Level");
            ui.add(egui::Slider::new(&mut self.s.sound_level, 0.0..=1.0));
        });
        ui.small("Audio: the upper sideband of the signal (FT8, PSK, RTTY into the data input of a transceiver). No RF from this program.");
    }

    pub(super) fn target_ui(&mut self, ui: &mut Ui) {
        ui.strong("Send to");
        ui.horizontal(|ui| {
            for t in [
                Target::Radio,
                Target::DummyLoad,
                Target::IqFile,
                Target::Network,
                Target::SoundCard,
            ] {
                let text = match t {
                    Target::DummyLoad => "Dummy load (test, no RF)",
                    Target::Network => "Network (to RX)",
                    _ => target_name(t),
                };
                ui.radio_value(&mut self.s.target, t, text);
            }
        });
        match self.s.target {
            Target::DummyLoad => {
                ui.small("Nothing leaves the computer.");
            }
            Target::IqFile => {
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
                    egui::ComboBox::from_id_salt("tx_fmt")
                        .selected_text(self.s.format.name())
                        .show_ui(ui, |ui| {
                            for f in FileFormat::ALL {
                                ui.selectable_value(&mut self.s.format, f, f.name());
                            }
                        });
                });
            }
            Target::Network => {
                ui.horizontal(|ui| {
                    ui.radio_value(&mut self.s.net_tcp, false, "UDP to");
                    ui.radio_value(&mut self.s.net_tcp, true, "TCP, serve on");
                    ui.add(egui::TextEdit::singleline(&mut self.s.net_addr).desired_width(150.0));
                });
            }
            Target::SoundCard => self.sound_ui(ui),
            Target::Radio => self.radio_ui(ui),
        }
        ui.horizontal(|ui| {
            if !matches!(self.s.target, Target::Radio | Target::SoundCard) {
                ui.label("Sample rate");
                ui.add(
                    egui::DragValue::new(&mut self.s.rate)
                        .range(8_000.0..=20e6)
                        .speed(1000.0)
                        .suffix(" Hz"),
                );
            }
            ui.label("Output level");
            ui.add(
                egui::DragValue::new(&mut self.s.level_db)
                    .range(-60.0..=0.0)
                    .speed(0.5)
                    .suffix(" dB"),
            )
            .on_hover_text("The level of the signal under full scale (0 dB = full scale)");
        });
        ui.horizontal(|ui| {
            ui.label("Frequency");
            ui.add(
                egui::DragValue::new(&mut self.s.center_mhz)
                    .range(0.0..=10_000.0)
                    .speed(0.001)
                    .suffix(" MHz"),
            );
            ui.label("Offset");
            ui.add(
                egui::DragValue::new(&mut self.s.offset_khz)
                    .range(-10_000.0..=10_000.0)
                    .suffix(" kHz"),
            );
            ui.checkbox(&mut self.s.endless, "until stopped");
            if !self.s.endless {
                ui.add(
                    egui::DragValue::new(&mut self.s.seconds)
                        .range(0.1..=3600.0)
                        .suffix(" s"),
                );
            }
        });
    }
}
