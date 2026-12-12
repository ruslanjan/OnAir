// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The audio output and the recorder.

use super::*;

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub(super) struct OutputSaved {
    device: String,
    on: bool,
    volume: f32,
    /// False in an old file, where a volume of 0 was "not set".
    #[serde(default)]
    volume_set: bool,
    cleanup: CleanupSettings,
}

impl Default for OutputSaved {
    fn default() -> Self {
        // full volume: 0 was "not set", and the window changed it when it opened
        OutputSaved { device: String::new(), on: false, volume: 1.0, volume_set: true, cleanup: CleanupSettings::default() }
    }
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
                crate::notice::show(ui.ctx(), format!("{} sound outputs found", self.devices.len()));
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
            if !self.saved.volume_set && self.saved.volume <= 0.0 {
                self.saved.volume = 1.0; // an old file: 0 was "not set"
            }
            self.saved.volume_set = true;
            self.saved.cleanup = self.saved.cleanup.clone().clamped();
            self.listen.set_cleanup(self.saved.cleanup.clone());
            self.listen.ctl().set_volume(self.saved.volume);
            self.want_on = self.saved.on;
        }
    }
}

// ---------------------------------------------------------------- recorder

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub(super) struct RecSaved {
    pub(super) dir: String,
    pub(super) gated: bool,
    pub(super) split: bool,
    pub(super) gate_db: f64,
    pub(super) hang_sec: f64,
    pub(super) clean: bool,
    pub(super) iq_format: String,
    pub(super) iq_channel: bool,
    pub(super) sigmf: bool,
    pub(super) pattern: String,
    pub(super) format: AudioFormat,
    /// Go on when the mode or the frequency changes, or the receiver stops.
    pub(super) keep: bool,
    /// Record each voice call to its own file (as the C++ "Record calls").
    pub(super) calls: bool,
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
            format: AudioFormat::Wav,
            keep: false,
            calls: false,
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
    pub(super) audio: AudioRecorder,
    pub(super) iq: IqRecorder,
    pub(super) s: RecSaved,
    cleanup: CleanupSettings,
    pub(super) error: String,
    /// The mode and the frequency the audio recording started in.
    pub(super) started: (String, f64),
    /// The recordings folder, for the Recording library panel.
    pub(super) dir_out: Arc<std::sync::Mutex<String>>,
    /// Saves the captions beside an audio recording (None in tests).
    pub(super) captions: Option<Arc<super::stt_hub::SttHub>>,
    /// "Record each call".
    pub(super) calls: super::call_rec::CallRecorder,
}

impl RecorderPanel {
    /// `live`: the Audio cleanup settings of the mode ("Record the cleaned
    /// sound" of the pop-up); the recorder's own clean-up goes first.
    pub(super) fn start_audio(&mut self, mode: &str, freq: f64, live: &CleanupSettings) {
        let moved = match ready_dir(&mut self.s.dir, "Recordings") {
            Ok(m) => m,
            Err(e) => {
                self.error = e;
                return;
            }
        };
        let p = Path::new(&self.s.dir).join(audio_file_name(mode, freq, Utc::now()));
        let mut o = AudioRecOptions {
            gated: self.s.gated,
            split: self.s.split,
            gate_db: self.s.gate_db,
            hang_sec: self.s.hang_sec,
            cleanup: self.s.clean.then(|| self.cleanup.clone()),
            format: if mp3_available() { self.s.format } else { AudioFormat::Wav },
            ..Default::default()
        };
        if o.cleanup.is_none() {
            o = o.with_cleanup(live);
        }
        self.error = self.audio.start(&p, o).err().or(moved).unwrap_or_default();
        self.started = (mode.to_owned(), freq);
        if let Some(c) = &self.captions {
            c.record_start();
        }
    }

    /// Ends the audio recording; the captions that ran go beside its file
    /// as .srt and .vtt (when that setting is on).
    pub(super) fn stop_audio(&mut self) {
        if !self.audio.active() {
            return;
        }
        let path = self.audio.stats().path;
        self.audio.stop();
        if let Some(c) = &self.captions {
            c.record_stop(&path);
        }
    }

    pub(super) fn start_iq(&mut self, cx: &PanelCtx<'_>) {
        let moved = match ready_dir(&mut self.s.dir, "Recordings") {
            Ok(m) => m,
            Err(e) => {
                self.error = e;
                return;
            }
        };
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
        self.error = self.iq.start(&p, o).err().or(moved).unwrap_or_default();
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
        self.stop_audio();
        self.iq.stop();
        self.calls.reset();
        engine.add_tap(self.audio.tap());
        engine.add_tap(self.iq.tap());
        engine.add_tap(self.calls.tap());
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        self.keep_or_stop(cx);
        self.calls.tick(self.s.calls, &self.s.dir, cx.snapshot, cx.new_decodes);
    }
    fn slot_ui(&mut self, slot: Slot, ui: &mut Ui, cx: &mut PanelCtx<'_>) -> bool {
        if slot != Slot::Record {
            return false;
        }
        self.record_slot(ui, cx);
        true
    }
    fn recording(&self) -> bool {
        self.audio.active() || self.iq.active() || self.calls.busy()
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
                    self.stop_audio();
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
                    if a.active && a.gate_open { ", sound present" } else { "" },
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
