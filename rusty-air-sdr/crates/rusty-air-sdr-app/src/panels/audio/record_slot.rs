// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Record section of the left panel, with the rows of the C++ app:
//! Record IQ with its format and SigMF; Record audio with its format; Skip
//! silence, Split and Keep recording; Library.

use super::*;

const TIP_FORMAT: &str = "WAV: 16-bit, large. MP3: small (needs the LAME library, libmp3lame: see Troubleshooting). FM stereo stays stereo.";
const TIP_CALLS: &str = "Digital voice modes (DMR, P25, NXDN, dPMR, TETRA ...): each call that is played is saved as its own WAV file with a JSON file of its details, in the folder Calls/<date> of the recordings folder. The file name has the time (UTC), the mode, the frequency, the talkgroup and the source. Encrypted calls are not decoded, so not recorded.";
const TIP_KEEP: &str = "Audio recording continues when you change the mode or the frequency, or stop the receiver. Off: it stops by itself then. The Stop button always works.";

impl RecorderPanel {
    /// Without "Keep recording", the audio recording ends when the mode or
    /// the frequency changes or the receiver stops (as in the C++ app).
    pub(super) fn keep_or_stop(&mut self, cx: &PanelCtx<'_>) {
        self.take_record_iq(cx);
        if let Ok(mut d) = self.dir_out.lock()
            && *d != self.s.dir
        {
            d.clone_from(&self.s.dir);
        }
        if !self.audio.active() || self.s.keep {
            return;
        }
        let freq = cx.center + cx.offset;
        if !cx.snapshot.running || cx.mode.0 != self.started.0 || (freq - self.started.1).abs() > 1.0 {
            self.stop_audio();
        }
    }

    pub(super) fn record_slot(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let red = egui::Color32::from_rgb(220, 60, 50);
        ui.horizontal(|ui| {
            let on = self.iq.active();
            let label = if on { egui::RichText::new("Stop IQ").color(red) } else { egui::RichText::new("Record IQ") };
            if ui.add(egui::Button::new(label).selected(on)).on_hover_text("Record the radio's IQ samples to a file").clicked() {
                if on {
                    self.iq.stop();
                } else {
                    self.start_iq(cx);
                }
            }
            ui.add_enabled_ui(!on, |ui| {
                egui::ComboBox::from_id_salt("side-iq-fmt").selected_text(self.s.iq_format.clone()).width(64.0).show_ui(ui, |ui| {
                    for (n, _) in IQ_FORMATS {
                        ui.selectable_value(&mut self.s.iq_format, (*n).to_owned(), *n);
                    }
                });
            });
            ui.checkbox(&mut self.s.sigmf, "SigMF").on_hover_text("Write a SigMF metadata file beside the IQ file");
        });
        ui.horizontal(|ui| {
            let on = self.audio.active();
            let label = if on { egui::RichText::new("Stop audio").color(red) } else { egui::RichText::new("Record audio") };
            if ui.add(egui::Button::new(label).selected(on)).on_hover_text("Record the sound of the channel").clicked() {
                if on {
                    self.stop_audio();
                } else {
                    self.start_audio(cx.mode.0, cx.center + cx.offset, &cx.snapshot.cleanup.settings);
                }
            }
            let mp3 = mp3_available();
            if !mp3 {
                self.s.format = AudioFormat::Wav;
            }
            ui.add_enabled_ui(!on, |ui| {
                egui::ComboBox::from_id_salt("side-audio-fmt")
                    .selected_text(self.s.format.name())
                    .width(64.0)
                    .show_ui(ui, |ui| {
                        for f in AudioFormat::ALL {
                            let off = f == AudioFormat::Mp3 && !mp3;
                            let r = ui.add_enabled(!off, egui::Button::selectable(self.s.format == f, f.name()));
                            if r.clicked() {
                                self.s.format = f;
                            }
                            r.on_disabled_hover_text("MP3 needs the LAME library (libmp3lame), which is not installed");
                        }
                    })
                    .response
                    .on_hover_text(TIP_FORMAT);
            });
        });
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.s.gated, "Skip silence").on_hover_text("Save only while there is signal");
            ui.add_enabled(self.s.gated, egui::Checkbox::new(&mut self.s.split, "Split")).on_hover_text("One file for each transmission");
            ui.checkbox(&mut self.s.keep, "Keep recording").on_hover_text(TIP_KEEP);
        });
        ui.checkbox(&mut self.s.calls, "Record each call").on_hover_text(TIP_CALLS);
        if self.s.calls {
            let (files, now, last, err) = self.calls.status();
            let mut t = format!("calls: {files} saved");
            if let Some(n) = now {
                t += &format!(", recording {n}");
            } else if !last.is_empty() {
                t += &format!(", last {last}");
            }
            ui.weak(t);
            if !err.is_empty() {
                ui.colored_label(egui::Color32::LIGHT_RED, err);
            }
        }
        let (q, a) = (self.iq.stats(), self.audio.stats());
        if q.active {
            ui.weak(format!("IQ {:.1} s, {}", q.seconds, mb(q.bytes)));
        }
        if a.active {
            ui.weak(format!("audio {:.1} s, {} files", a.seconds, a.files));
        }
        for e in [&q.error, &a.error, &self.error] {
            if !e.is_empty() {
                ui.colored_label(egui::Color32::LIGHT_RED, e);
            }
        }
        ui.horizontal(|ui| {
            if ui.small_button("Library").on_hover_text("The recordings in the recordings folder: open one as the source").clicked() {
                cx.open_panel(LIBRARY_PANEL);
            }
            if ui.small_button("Recorder…").on_hover_text("Folder, names and the other recorder settings").clicked() {
                cx.open_panel("audio_recorder");
            }
        });
    }
}
