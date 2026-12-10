// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "What to send": the mode list (`tx_step_signal.cpp`), the message or test signal of the mode, voice from
//! the microphone, a WAV file or a tone, DTMF keys, a carrier.

use super::*;

impl TxPanel {
    pub(super) fn what_ui(&mut self, ui: &mut Ui, cx: &PanelCtx<'_>) {
        ui.strong("What to send");
        ui.horizontal(|ui| {
            ui.radio_value(&mut self.s.what, What::Mode, "Mode");
            ui.radio_value(&mut self.s.what, What::Voice, "Voice");
            ui.radio_value(&mut self.s.what, What::Dtmf, "DTMF");
            ui.radio_value(&mut self.s.what, What::Carrier, "Carrier");
        });
        match self.s.what {
            What::Mode => {
                self.mode_list(ui, cx);
                let id = self.mode_id(cx);
                self.mode_form_ui(ui, id);
            }
            What::Voice => self.voice_ui(ui),
            What::Dtmf => {
                self.modulation_ui(ui);
                self.keys_ui(ui);
            }
            What::Carrier => {
                ui.small("An unmodulated carrier, for drive and SWR into a dummy load.");
            }
        }
    }

    /// The modes that can send, with a search box. A mode with a message form is marked.
    fn mode_list(&mut self, ui: &mut Ui, cx: &PanelCtx<'_>) {
        let cur = self.mode_id(cx);
        ui.horizontal(|ui| {
            ui.label("Mode");
            ui.add(
                egui::TextEdit::singleline(&mut self.search)
                    .hint_text("search")
                    .desired_width(140.0),
            );
            if ui
                .selectable_label(self.s.mode.is_none(), "Follow the receiver")
                .on_hover_text("The mode selected for receiving")
                .clicked()
            {
                self.s.mode = None;
            }
        });
        let q = self.search.to_lowercase();
        egui::ScrollArea::vertical()
            .id_salt("tx_mode_list")
            .max_height(150.0)
            .show(ui, |ui| {
                for (id, name, form) in modes_with_generator() {
                    if !q.is_empty() && !name.to_lowercase().contains(&q) && !id.contains(&q) {
                        continue;
                    }
                    let text = if form {
                        format!("{name}  (message)")
                    } else {
                        name.to_owned()
                    };
                    if ui.selectable_label(cur.0 == id, text).clicked() {
                        self.s.mode = Some(id.to_owned());
                    }
                }
            });
        let name = onair_modes::registry::name(cur);
        let def = onair_modes::registry::get(cur);
        if def.is_some_and(|d| d.generator.is_none() && onair_tx::msg::form(d.info.id.0).is_none())
        {
            ui.colored_label(
                Color32::YELLOW,
                format!("{name} cannot send: it has no transmit generator"),
            );
        }
    }

    fn modulation_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.label("Modulation");
            egui::ComboBox::from_id_salt("tx_mod")
                .selected_text(self.s.modulation.name())
                .show_ui(ui, |ui| {
                    for m in Modulation::ALL {
                        ui.selectable_value(&mut self.s.modulation, m, m.name());
                    }
                });
        });
    }

    fn voice_ui(&mut self, ui: &mut Ui) {
        self.modulation_ui(ui);
        ui.horizontal(|ui| {
            ui.label("Audio from");
            for a in AudioIn::ALL {
                ui.radio_value(&mut self.s.audio, a, a.name());
            }
        });
        match self.s.audio {
            AudioIn::Microphone => self.mic_ui(ui),
            AudioIn::Wav => {
                ui.horizontal(|ui| {
                    if ui.button("WAV file...").clicked()
                        && let Some(p) = rfd::FileDialog::new()
                            .add_filter("WAV", &["wav"])
                            .pick_file()
                    {
                        self.s.wav = Some(p);
                        self.wav_audio = None;
                    }
                    ui.checkbox(&mut self.s.looped, "loop");
                });
                self.wav_status(ui);
            }
            AudioIn::Tone => {
                ui.horizontal(|ui| {
                    ui.label("Tone");
                    ui.add(
                        egui::DragValue::new(&mut self.s.tone_hz)
                            .range(100.0..=3000.0)
                            .suffix(" Hz"),
                    );
                });
            }
            AudioIn::Silence => {
                ui.small("A carrier with no audio; the DTMF keys below sound in it.");
            }
        }
        self.keys_ui(ui);
    }

    fn keys_ui(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.label("DTMF keys");
            ui.add(egui::TextEdit::singleline(&mut self.s.keys).desired_width(120.0));
            for k in [
                "1", "2", "3", "A", "4", "5", "6", "B", "7", "8", "9", "C", "*", "0", "#", "D",
            ] {
                if ui.small_button(k).clicked() {
                    if self.sending() {
                        self.dtmf.push(k);
                    } else {
                        self.s.keys.push_str(k);
                    }
                }
            }
        });
        if self.sending() && ui.button("Send the keys now").clicked() {
            self.dtmf.set_timing(DtmfTiming::default());
            self.dtmf.push(&self.s.keys);
        }
        let sent = self.dtmf.sent();
        if !sent.is_empty() {
            ui.small(format!("Keys sent: {sent}"));
        }
    }

    pub(super) fn wav_status(&mut self, ui: &mut Ui) {
        if let Some(rx) = &self.wav_loading
            && let Ok(r) = rx.try_recv()
        {
            self.wav_loading = None;
            match r {
                Ok((p, a)) => self.wav_audio = Some((p, Arc::new(a))),
                Err(e) => self.message = e,
            }
        }
        let Some(p) = self.s.wav.clone() else {
            ui.small("No WAV file.");
            return;
        };
        match &self.wav_audio {
            Some((lp, a)) if *lp == p => {
                ui.small(format!(
                    "{}: {:.1} s",
                    p.display(),
                    a.len() as f64 / onair_tx::voice::VOICE_RATE
                ));
            }
            _ if self.wav_loading.is_some() => {
                ui.small("Reading the WAV file...");
            }
            _ => {
                let (tx, rx) = channel();
                self.wav_loading = Some(rx);
                let started = crate::panels::spawn_job(move || {
                    let r = std::fs::read(&p)
                        .map_err(|e| format!("{}: {e}", p.display()))
                        .and_then(|b| {
                            onair_tx::voice::wav_to_voice_rate(&b).map_err(|e| e.to_string())
                        })
                        .map(|a| (p, a));
                    let _ = tx.send(r);
                });
                if !started {
                    self.wav_loading = None;
                }
            }
        }
    }
}
