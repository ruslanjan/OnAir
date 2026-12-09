// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The audio output and the recorder.

use super::*;

#[derive(Serialize, Deserialize, Default)]
#[serde(default)]
pub(super) struct OutputSaved {
    device: String,
    on: bool,
    volume: f32,
    cleanup: CleanupSettings,
}

#[derive(Default)]
pub(super) struct OutputPanel {
    listen: Listener,
    devices: Vec<OutputDevice>,
    saved: OutputSaved,
    want_on: bool,
    error: String,
}

impl Panel for OutputPanel {
    fn id(&self) -> &'static str {
        "audio_output"
    }
    fn title(&self) -> &str {
        "Audio output and clean-up"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        engine.add_tap(self.listen.tap());
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        // the device opens on the first frame after load, not in load
        if self.want_on && !self.listen.running() {
            self.want_on = false;
            if let Err(e) = self.listen.start(&self.saved.device) {
                self.error = e;
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.label("A second audio output: the receiver audio through the clean-up, on the device you select.");
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt("audio_out_dev")
                .selected_text(if self.saved.device.is_empty() {
                    "Default device"
                } else {
                    &self.saved.device
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.saved.device, String::new(), "Default device");
                    for d in &self.devices {
                        let t = format!("{} ({} Hz, {} ch)", d.name, d.rate, d.channels);
                        ui.selectable_value(&mut self.saved.device, d.name.clone(), t);
                    }
                });
            if ui.button("Find devices").clicked() {
                self.devices = output_devices();
            }
        });
        ui.horizontal(|ui| {
            if self.listen.running() {
                if ui.button("Stop").clicked() {
                    self.listen.stop();
                    self.saved.on = false;
                }
            } else if ui.button("Start").clicked() {
                self.error.clear();
                match self.listen.start(&self.saved.device) {
                    Ok(()) => self.saved.on = true,
                    Err(e) => self.error = e,
                }
            }
            if self.saved.volume <= 0.0 {
                self.saved.volume = 1.0;
            }
            if ui
                .add(egui::Slider::new(&mut self.saved.volume, 0.0..=2.0).text("volume"))
                .changed()
            {
                self.listen.ctl().set_volume(self.saved.volume);
            }
            if ui.button("Mute the main audio").clicked() {
                cx.send(Command::SetMute(true));
            }
            if ui.button("Unmute the main audio").clicked() {
                cx.send(Command::SetMute(false));
            }
        });
        let st = self.listen.stats();
        if st.running {
            ui.label(format!(
                "{}: {} Hz in, {} Hz out; lost blocks {}, ring full {}; noise reduction {:.1} dB",
                st.device,
                st.input_rate,
                st.device_rate,
                st.dropped,
                st.overflow,
                st.cleanup.nr_gain_db
            ));
        }
        if !self.error.is_empty() {
            ui.colored_label(egui::Color32::LIGHT_RED, &self.error);
        }
        ui.separator();
        if cleanup_ui(ui, &mut self.saved.cleanup) {
            self.listen.set_cleanup(self.saved.cleanup.clone());
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<OutputSaved>(saved) {
            self.saved = s;
            self.saved.cleanup = self.saved.cleanup.clone().clamped();
            self.listen.set_cleanup(self.saved.cleanup.clone());
            if self.saved.volume > 0.0 {
                self.listen.ctl().set_volume(self.saved.volume);
            }
            self.want_on = self.saved.on;
        }
    }
}

// ---------------------------------------------------------------- recorder

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub(super) struct RecSaved {
    dir: String,
    gated: bool,
    split: bool,
    gate_db: f64,
    hang_sec: f64,
    clean: bool,
    iq_format: String,
    iq_channel: bool,
    sigmf: bool,
    pattern: String,
}

impl Default for RecSaved {
    fn default() -> Self {
        let a = AudioRecOptions::default();
        RecSaved {
            dir: default_dir("Recordings"),
            gated: a.gated,
            split: a.split,
            gate_db: a.gate_db,
            hang_sec: a.hang_sec,
            clean: false,
            iq_format: "cs8".into(),
            iq_channel: false,
            sigmf: true,
            pattern: String::new(),
        }
    }
}

pub(super) const IQ_FORMATS: &[(&str, IqFormat)] = &[
    ("cu8", IqFormat::Cu8),
    ("cs8", IqFormat::Cs8),
    ("cs16", IqFormat::CI16),
    ("cf32", IqFormat::CF32),
];

pub(super) fn iq_format(s: &str) -> IqFormat {
    IQ_FORMATS
        .iter()
        .find(|f| f.0 == s)
        .map_or(IqFormat::Cs8, |f| f.1)
}

#[derive(Default)]
pub(super) struct RecorderPanel {
    audio: AudioRecorder,
    iq: IqRecorder,
    s: RecSaved,
    cleanup: CleanupSettings,
    error: String,
}

impl RecorderPanel {
    /// `live`: the Audio cleanup settings of the mode ("Record the cleaned
    /// sound" of the pop-up); the recorder's own clean-up goes first.
    pub(super) fn start_audio(&mut self, mode: &str, freq: f64, live: &CleanupSettings) {
        let p = Path::new(&self.s.dir).join(audio_file_name(mode, freq, Utc::now()));
        let mut o = AudioRecOptions {
            gated: self.s.gated,
            split: self.s.split,
            gate_db: self.s.gate_db,
            hang_sec: self.s.hang_sec,
            cleanup: self.s.clean.then(|| self.cleanup.clone()),
            ..Default::default()
        };
        if o.cleanup.is_none() {
            o = o.with_cleanup(live);
        }
        self.error = self.audio.start(&p, o).err().unwrap_or_default();
    }

    pub(super) fn start_iq(&mut self, cx: &PanelCtx<'_>) {
        let f = iq_format(&self.s.iq_format);
        let rate = cx.snapshot.sample_rate;
        let st = cx.station;
        let p = Path::new(&self.s.dir).join(iq_file_name(
            cx.mode.0,
            cx.center,
            rate,
            f,
            &self.s.pattern,
            Utc::now(),
        ));
        let o = IqRecOptions {
            format: f,
            point: if self.s.iq_channel {
                IqTapPoint::Channel
            } else {
                IqTapPoint::Radio
            },
            sigmf: self.s.sigmf,
            hw: cx.snapshot.source.clone(),
            position: st.position,
            ..Default::default()
        };
        self.error = self.iq.start(&p, o).err().unwrap_or_default();
    }

    /// The Record section of the left panel: the C++ app's two rows
    /// (Record IQ + format, SigMF; Record audio + format; Skip silence, Split).
    pub(super) fn record_slot(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let red = egui::Color32::from_rgb(220, 60, 50);
        ui.horizontal(|ui| {
            let on = self.iq.active();
            let label = if on {
                egui::RichText::new("Stop IQ").color(red)
            } else {
                egui::RichText::new("Record IQ")
            };
            if ui
                .add(egui::Button::new(label).selected(on))
                .on_hover_text("Record the radio's IQ samples to a file")
                .clicked()
            {
                if on {
                    self.iq.stop();
                } else {
                    self.start_iq(cx);
                }
            }
            ui.add_enabled_ui(!on, |ui| {
                egui::ComboBox::from_id_salt("side-iq-fmt")
                    .selected_text(self.s.iq_format.clone())
                    .width(64.0)
                    .show_ui(ui, |ui| {
                        for (n, _) in IQ_FORMATS {
                            ui.selectable_value(&mut self.s.iq_format, (*n).to_owned(), *n);
                        }
                    });
            });
            ui.checkbox(&mut self.s.sigmf, "SigMF")
                .on_hover_text("Write a SigMF metadata file beside the IQ file");
        });
        ui.horizontal(|ui| {
            let on = self.audio.active();
            let label = if on {
                egui::RichText::new("Stop audio").color(red)
            } else {
                egui::RichText::new("Record audio")
            };
            if ui
                .add(egui::Button::new(label).selected(on))
                .on_hover_text("Record the sound of the channel")
                .clicked()
            {
                if on {
                    self.audio.stop();
                } else {
                    self.start_audio(cx.mode.0, cx.center + cx.offset, &cx.snapshot.cleanup.settings);
                }
            }
            ui.add_enabled_ui(false, |ui| {
                egui::ComboBox::from_id_salt("side-audio-fmt")
                    .selected_text("WAV")
                    .width(64.0)
                    .show_ui(ui, |_| {});
            })
            .response
            .on_disabled_hover_text(
                "Audio is saved as WAV. Other formats (MP3) are not available yet.",
            );
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.s.gated, "Skip silence")
                .on_hover_text("Save only while there is signal");
            ui.add_enabled(
                self.s.gated,
                egui::Checkbox::new(&mut self.s.split, "Split"),
            )
            .on_hover_text("One file for each transmission");
        });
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
        if ui
            .small_button("Recorder…")
            .on_hover_text("Folder, names and the other recorder settings")
            .clicked()
        {
            cx.open_panel("audio_recorder");
        }
    }
}

impl Panel for RecorderPanel {
    fn id(&self) -> &'static str {
        "audio_recorder"
    }
    fn title(&self) -> &str {
        "Recorder (audio and IQ)"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        // a new engine: the old taps are gone, so the recordings end
        self.audio.stop();
        self.iq.stop();
        engine.add_tap(self.audio.tap());
        engine.add_tap(self.iq.tap());
    }
    fn slot_ui(&mut self, slot: Slot, ui: &mut Ui, cx: &mut PanelCtx<'_>) -> bool {
        if slot != Slot::Record {
            return false;
        }
        self.record_slot(ui, cx);
        true
    }
    fn recording(&self) -> bool {
        self.audio.active() || self.iq.active()
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        folder_row(ui, "Folder:", &mut self.s.dir);
        let freq = cx.center + cx.offset;
        let mode = cx.mode.0;
        ui.heading("Audio");
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.s.gated, "Only when there is signal");
            ui.checkbox(&mut self.s.split, "One file per transmission");
            ui.checkbox(
                &mut self.s.clean,
                "Clean-up (settings of the output panel profile)",
            );
        });
        ui.horizontal(|ui| {
            ui.add(
                egui::DragValue::new(&mut self.s.gate_db)
                    .range(-90.0..=0.0)
                    .suffix(" dB gate"),
            );
            ui.add(
                egui::DragValue::new(&mut self.s.hang_sec)
                    .range(0.0..=30.0)
                    .speed(0.1)
                    .suffix(" s hang"),
            );
        });
        if self.s.clean {
            egui::CollapsingHeader::new("Recorder clean-up").show(ui, |ui| {
                cleanup_ui(ui, &mut self.cleanup);
            });
        }
        ui.horizontal(|ui| {
            if self.audio.active() {
                if ui.button("Stop audio").clicked() {
                    self.audio.stop();
                }
            } else if ui.button("Record audio").clicked() {
                self.start_audio(mode, freq, &cx.snapshot.cleanup.settings);
            }
            let a = self.audio.stats();
            if a.active || a.files > 0 {
                ui.label(format!(
                    "{} files, {:.1} s, {}, {} Hz {} ch{}{}",
                    a.files,
                    a.seconds,
                    mb(a.bytes),
                    a.rate,
                    a.channels,
                    if a.gate_open { ", open" } else { "" },
                    if a.dropped > 0 {
                        format!(", lost {}", a.dropped)
                    } else {
                        String::new()
                    }
                ));
            }
        });
        let a = self.audio.stats();
        if !a.error.is_empty() {
            ui.colored_label(egui::Color32::LIGHT_RED, a.error);
        }
        ui.separator();
        ui.heading("IQ");
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt("audio_iq_fmt")
                .selected_text(self.s.iq_format.clone())
                .show_ui(ui, |ui| {
                    for (n, _) in IQ_FORMATS {
                        ui.selectable_value(&mut self.s.iq_format, (*n).to_owned(), *n);
                    }
                });
            ui.checkbox(&mut self.s.iq_channel, "Channel only (small files)");
            ui.checkbox(&mut self.s.sigmf, "SigMF metadata");
        });
        ui.horizontal(|ui| {
            ui.label("Name pattern:");
            ui.text_edit_singleline(&mut self.s.pattern).on_hover_text(
                "Empty: the default name. Tokens: {mode} {freq} {khz} {rate} {date} {time}",
            );
        });
        ui.horizontal(|ui| {
            if self.iq.active() {
                if ui.button("Stop IQ").clicked() {
                    self.iq.stop();
                }
            } else if ui.button("Record IQ").clicked() {
                self.start_iq(cx);
            }
            let q = self.iq.stats();
            if q.active || q.bytes > 0 {
                ui.label(format!(
                    "{:.1} s, {}{}{}",
                    q.seconds,
                    mb(q.bytes),
                    if q.dropped > 0 {
                        format!(", lost {}", q.dropped)
                    } else {
                        String::new()
                    },
                    if q.cap_reached { ", size limit" } else { "" }
                ));
            }
        });
        let q = self.iq.stats();
        if !q.error.is_empty() {
            ui.colored_label(egui::Color32::LIGHT_RED, q.error);
        }
        if !self.error.is_empty() {
            ui.colored_label(egui::Color32::LIGHT_RED, &self.error);
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&(&self.s, &self.cleanup)).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok((s, c)) = serde_json::from_str::<(RecSaved, CleanupSettings)>(saved) {
            self.s = s;
            self.cleanup = c.clamped();
        }
    }
}
