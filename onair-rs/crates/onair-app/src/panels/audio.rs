// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `audio` (onair-audio, onair-voice); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//! Menu: `PanelGroup::Radio`.

use super::{EngineHost, Panel, PanelCtx, PanelGroup, Slot};
use egui::Ui;
use onair_audio::timefmt::Utc;
use onair_audio::{
    AudioProfile, AudioRecOptions, AudioRecorder, CleanupSettings, IqRecOptions, IqRecorder, IqTapPoint, Listener, OutputDevice,
    TimeMachine, audio_file_name, iq_file_name, output_devices,
};
use onair_engine::Command;
use onair_source::IqFormat;
use onair_voice::clips::{Clip, ClipHistory, ClipPolicy, ClipRing, now_unix};
use onair_voice::codec::{CODEC_NOTICE, CODECS, CodecRegistry};
use onair_voice::keys::{KeyStore, VoiceKey};
use onair_voice::{ExternalEngine, Monitor, MonitorLink, MonitorSettings, SpeechEngine, TranscribeConfig, Transcriber};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    vec![
        Box::new(OutputPanel::default()),
        Box::new(RecorderPanel::default()),
        Box::new(TimeMachinePanel::default()),
        Box::new(VoicePanel::default()),
        Box::new(CodecKeyPanel::default()),
    ]
}

fn home() -> PathBuf {
    std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE")).map(PathBuf::from).unwrap_or_default()
}

fn default_dir(sub: &str) -> String {
    home().join("OnAir").join(sub).to_string_lossy().into_owned()
}

fn folder_row(ui: &mut Ui, label: &str, dir: &mut String) {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.text_edit_singleline(dir);
        if ui.button("Select...").clicked()
            && let Some(p) = rfd::FileDialog::new().set_directory(&*dir).pick_folder()
        {
            *dir = p.to_string_lossy().into_owned();
        }
    });
}

fn mb(b: u64) -> String {
    format!("{:.1} MB", b as f64 / 1e6)
}

fn cleanup_ui(ui: &mut Ui, s: &mut CleanupSettings) -> bool {
    let old = s.clone();
    ui.horizontal_wrapped(|ui| {
        ui.label("Profile:");
        for p in AudioProfile::ALL {
            if ui.button(p.name()).clicked() {
                *s = p.preset();
            }
        }
    });
    ui.checkbox(&mut s.master, "Clean-up on");
    ui.add_enabled_ui(s.master, |ui| {
        egui::Grid::new("audio_cleanup_grid").num_columns(2).show(ui, |ui| {
            ui.checkbox(&mut s.nr, "Noise reduction");
            ui.add(egui::Slider::new(&mut s.nr_strength, 0.0..=1.0).text("strength"));
            ui.end_row();
            ui.checkbox(&mut s.auto_notch, "Auto notch (tones)");
            ui.label("");
            ui.end_row();
            ui.checkbox(&mut s.notch, "Manual notch");
            ui.add(egui::Slider::new(&mut s.notch_hz, 20.0..=5000.0).text("Hz"));
            ui.end_row();
            ui.checkbox(&mut s.level, "Leveller");
            ui.add(egui::Slider::new(&mut s.level_target_db, -40.0..=-6.0).text("target dB"));
            ui.end_row();
            ui.checkbox(&mut s.gate, "Noise gate");
            ui.add(egui::Slider::new(&mut s.gate_offset_db, 3.0..=30.0).text("dB above floor"));
            ui.end_row();
            ui.checkbox(&mut s.voice, "Voice band");
            ui.add(egui::Slider::new(&mut s.voice_amount, 0.0..=1.0).text("amount"));
            ui.end_row();
            ui.checkbox(&mut s.deess, "De-esser");
            ui.add(egui::Slider::new(&mut s.deess_amount, 0.0..=1.0).text("amount"));
            ui.end_row();
            ui.checkbox(&mut s.sub_hp, "Remove sub-audible tones");
            ui.end_row();
        });
    });
    *s != old
}

// ---------------------------------------------------------------- output

#[derive(Serialize, Deserialize, Default)]
#[serde(default)]
struct OutputSaved {
    device: String,
    on: bool,
    volume: f32,
    cleanup: CleanupSettings,
}

#[derive(Default)]
struct OutputPanel {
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
                .selected_text(if self.saved.device.is_empty() { "Default device" } else { &self.saved.device })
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
            if ui.add(egui::Slider::new(&mut self.saved.volume, 0.0..=2.0).text("volume")).changed() {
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
                st.device, st.input_rate, st.device_rate, st.dropped, st.overflow, st.cleanup.nr_gain_db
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
struct RecSaved {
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

const IQ_FORMATS: &[(&str, IqFormat)] =
    &[("cu8", IqFormat::Cu8), ("cs8", IqFormat::Cs8), ("cs16", IqFormat::CI16), ("cf32", IqFormat::CF32)];

fn iq_format(s: &str) -> IqFormat {
    IQ_FORMATS.iter().find(|f| f.0 == s).map_or(IqFormat::Cs8, |f| f.1)
}

#[derive(Default)]
struct RecorderPanel {
    audio: AudioRecorder,
    iq: IqRecorder,
    s: RecSaved,
    cleanup: CleanupSettings,
    error: String,
}

impl RecorderPanel {
    fn start_audio(&mut self, mode: &str, freq: f64) {
        let p = Path::new(&self.s.dir).join(audio_file_name(mode, freq, Utc::now()));
        let o = AudioRecOptions {
            gated: self.s.gated,
            split: self.s.split,
            gate_db: self.s.gate_db,
            hang_sec: self.s.hang_sec,
            cleanup: self.s.clean.then(|| self.cleanup.clone()),
            ..Default::default()
        };
        self.error = self.audio.start(&p, o).err().unwrap_or_default();
    }

    fn start_iq(&mut self, cx: &PanelCtx<'_>) {
        let f = iq_format(&self.s.iq_format);
        let rate = cx.snapshot.sample_rate;
        let st = cx.station;
        let p = Path::new(&self.s.dir).join(iq_file_name(cx.mode.0, cx.center, rate, f, &self.s.pattern, Utc::now()));
        let o = IqRecOptions {
            format: f,
            point: if self.s.iq_channel { IqTapPoint::Channel } else { IqTapPoint::Radio },
            sigmf: self.s.sigmf,
            hw: cx.snapshot.source.clone(),
            position: st.position,
            ..Default::default()
        };
        self.error = self.iq.start(&p, o).err().unwrap_or_default();
    }

    /// The Record section of the left panel: the C++ app's two rows
    /// (Record IQ + format, SigMF; Record audio + format; Skip silence, Split).
    fn record_slot(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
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
                    self.audio.stop();
                } else {
                    self.start_audio(cx.mode.0, cx.center + cx.offset);
                }
            }
            ui.add_enabled_ui(false, |ui| {
                egui::ComboBox::from_id_salt("side-audio-fmt").selected_text("WAV").width(64.0).show_ui(ui, |_| {});
            })
            .response
            .on_disabled_hover_text("Audio is saved as WAV. Other formats (MP3) are not available yet.");
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.s.gated, "Skip silence").on_hover_text("Save only while there is signal");
            ui.add_enabled(self.s.gated, egui::Checkbox::new(&mut self.s.split, "Split")).on_hover_text("One file for each transmission");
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
        if ui.small_button("Recorder…").on_hover_text("Folder, names and the other recorder settings").clicked() {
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
            ui.checkbox(&mut self.s.clean, "Clean-up (settings of the output panel profile)");
        });
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut self.s.gate_db).range(-90.0..=0.0).suffix(" dB gate"));
            ui.add(egui::DragValue::new(&mut self.s.hang_sec).range(0.0..=30.0).speed(0.1).suffix(" s hang"));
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
                self.start_audio(mode, freq);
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
                    if a.dropped > 0 { format!(", lost {}", a.dropped) } else { String::new() }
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
            egui::ComboBox::from_id_salt("audio_iq_fmt").selected_text(self.s.iq_format.clone()).show_ui(ui, |ui| {
                for (n, _) in IQ_FORMATS {
                    ui.selectable_value(&mut self.s.iq_format, (*n).to_owned(), *n);
                }
            });
            ui.checkbox(&mut self.s.iq_channel, "Channel only (small files)");
            ui.checkbox(&mut self.s.sigmf, "SigMF metadata");
        });
        ui.horizontal(|ui| {
            ui.label("Name pattern:");
            ui.text_edit_singleline(&mut self.s.pattern)
                .on_hover_text("Empty: the default name. Tokens: {mode} {freq} {khz} {rate} {date} {time}");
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
                    if q.dropped > 0 { format!(", lost {}", q.dropped) } else { String::new() },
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

// ---------------------------------------------------------------- time machine

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct TmSaved {
    on: bool,
    seconds: f64,
    decimate: u32,
    budget_mb: u32,
    pre: f64,
    post: f64,
    dir: String,
}

impl Default for TmSaved {
    fn default() -> Self {
        TmSaved { on: false, seconds: 30.0, decimate: 1, budget_mb: 1024, pre: 30.0, post: 5.0, dir: default_dir("Recordings") }
    }
}

#[derive(Default)]
struct TimeMachinePanel {
    tm: TimeMachine,
    s: TmSaved,
    rate: f64,
    error: String,
}

impl TimeMachinePanel {
    fn apply(&mut self, rate: f64) {
        self.rate = rate;
        if self.s.on && rate > 0.0 {
            self.tm.configure(self.s.seconds, rate, self.s.decimate.max(1), self.s.budget_mb);
        } else {
            self.tm.off();
        }
    }
}

impl TimeMachinePanel {
    fn save_clip(&mut self, cx: &PanelCtx<'_>, stored_rate: f64) {
        let name = iq_file_name(cx.mode.0, cx.center, stored_rate, IqFormat::Cs8, "", Utc::now());
        let p = Path::new(&self.s.dir).join(format!("rewind_{name}"));
        self.error = self.tm.trigger(&p, self.s.pre, self.s.post, cx.center, true).err().unwrap_or_default();
    }
}

impl Panel for TimeMachinePanel {
    fn id(&self) -> &'static str {
        "audio_time_machine"
    }
    fn title(&self) -> &str {
        "Time machine (IQ rewind)"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        engine.add_tap(self.tm.tap());
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        let r = cx.snapshot.sample_rate;
        if r != self.rate {
            self.apply(r);
        }
    }
    fn slot_ui(&mut self, slot: Slot, ui: &mut Ui, cx: &mut PanelCtx<'_>) -> bool {
        if slot != Slot::Record {
            return false;
        }
        let st = self.tm.stats();
        ui.horizontal(|ui| {
            if ui.toggle_value(&mut self.s.on, "Rewind").on_hover_text("Keep the last seconds of IQ in memory (time machine)").changed() {
                self.apply(cx.snapshot.sample_rate);
            }
            if ui
                .add_enabled(st.enabled && !st.saving, egui::Button::new("Clip"))
                .on_hover_text("Save the IQ that is in memory (and a few seconds more) to a file")
                .on_disabled_hover_text("Turn Rewind on first")
                .clicked()
            {
                self.save_clip(cx, st.stored_rate);
            }
            if st.enabled {
                ui.weak(format!("{:.0} s", st.filled_seconds));
            }
            if ui.small_button("…").on_hover_text("Time machine settings").clicked() {
                cx.open_panel("audio_time_machine");
            }
        });
        true
    }
    fn recording(&self) -> bool {
        self.tm.stats().saving
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.label("Keeps the last seconds of the radio's IQ in memory, so you can save what already went past.");
        let mut ch = ui.checkbox(&mut self.s.on, "On").changed();
        ui.horizontal(|ui| {
            ch |= ui.add(egui::DragValue::new(&mut self.s.seconds).range(1.0..=3600.0).suffix(" s")).changed();
            ch |= ui.add(egui::DragValue::new(&mut self.s.decimate).range(1..=64).prefix("1/")).changed();
            ch |= ui.add(egui::DragValue::new(&mut self.s.budget_mb).range(16..=16384).suffix(" MB max")).changed();
        });
        if ch {
            self.apply(cx.snapshot.sample_rate);
        }
        let st = self.tm.stats();
        if st.enabled {
            ui.label(format!(
                "{:.0} of {:.0} s in memory ({}), {:.0} samples/s",
                st.filled_seconds,
                st.window_seconds,
                mb(st.bytes),
                st.stored_rate
            ));
        }
        folder_row(ui, "Folder:", &mut self.s.dir);
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut self.s.pre).range(0.0..=3600.0).prefix("before ").suffix(" s"));
            ui.add(egui::DragValue::new(&mut self.s.post).range(0.0..=600.0).prefix("after ").suffix(" s"));
            if ui.add_enabled(st.enabled && !st.saving, egui::Button::new("Save")).clicked() {
                self.save_clip(cx, st.stored_rate);
            }
            if ui.button("Discard").clicked() {
                self.tm.discard();
            }
        });
        if st.saving {
            ui.add(egui::ProgressBar::new((st.save_pct / 100.0) as f32));
        } else if st.saves > 0 {
            ui.label(format!("Saved {:.1} s to {}", st.last_seconds, st.last_path.display()));
        }
        for e in [&st.error, &self.error] {
            if !e.is_empty() {
                ui.colored_label(egui::Color32::LIGHT_RED, e);
            }
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str(saved) {
            self.s = s;
            self.rate = -1.0;
        }
    }
}

// ---------------------------------------------------------------- voice

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct VoiceSaved {
    monitor: String,
    clip_seconds: f64,
    clip_dir: String,
    clip_policy: ClipPolicy,
    clip_pins: String,
    stt_on: bool,
    stt_program: String,
    stt_args: String,
    stt_language: String,
}

impl Default for VoiceSaved {
    fn default() -> Self {
        VoiceSaved {
            monitor: String::new(),
            clip_seconds: 60.0,
            clip_dir: default_dir("Clips"),
            clip_policy: ClipPolicy::default(),
            clip_pins: String::new(),
            stt_on: false,
            stt_program: "whisper-cli".into(),
            stt_args: "-m ggml-base.en.bin -f {wav} -l {lang} -t {threads} -nt -np".into(),
            stt_language: "en".into(),
        }
    }
}

#[derive(PartialEq, Clone, Copy, Default)]
enum VoiceTab {
    #[default]
    Calls,
    Settings,
    Clips,
    Transcripts,
}

struct VoicePanel {
    link: MonitorLink,
    ms: MonitorSettings,
    ring: ClipRing,
    clips: ClipHistory,
    stt: Transcriber,
    s: VoiceSaved,
    tab: VoiceTab,
    query: String,
    msg: String,
}

impl Default for VoicePanel {
    fn default() -> Self {
        let m = Arc::new(Monitor::new("voice", &home().join("OnAir").join("Voice")));
        VoicePanel {
            ms: m.settings(),
            link: MonitorLink::new(m),
            ring: ClipRing::new(),
            clips: ClipHistory::new("audio"),
            stt: Transcriber::new(TranscribeConfig::default()),
            s: VoiceSaved::default(),
            tab: VoiceTab::default(),
            query: String::new(),
            msg: String::new(),
        }
    }
}

impl VoicePanel {
    fn apply_stt(&mut self) {
        let mut c = self.stt.config();
        c.enabled = self.s.stt_on;
        c.speech.language = self.s.stt_language.clone();
        self.stt.configure(c);
        if self.s.stt_on && !self.s.stt_program.trim().is_empty() {
            let args: Vec<&str> = self.s.stt_args.split_whitespace().collect();
            let e: Arc<dyn SpeechEngine> = Arc::new(ExternalEngine::new(self.s.stt_program.trim(), &args));
            self.stt.set_engine(Some(e));
        } else {
            self.stt.set_engine(None);
        }
    }

    fn calls_ui(&mut self, ui: &mut Ui) {
        let m = self.link.monitor().clone();
        match m.now_talking() {
            Some(c) => {
                ui.heading(format!("{}  from {}", c.label, c.src_label));
                ui.horizontal(|ui| {
                    if ui.button("Hold this talkgroup").clicked() {
                        m.hold_current();
                    }
                    if ui.button("Mute this talkgroup").clicked() {
                        m.mute_token(&c.info.target_token());
                    }
                });
            }
            None => {
                ui.label("No call now.");
            }
        }
        if ui.button("Release hold").clicked() {
            m.release_hold();
        }
        let (n, lost) = self.link.stats();
        ui.label(format!("{n} call updates, {lost} lost"));
        ui.horizontal(|ui| {
            ui.label("Find:");
            ui.text_edit_singleline(&mut self.query);
            if ui.button("Clear history").clicked() {
                m.clear_history();
            }
        });
        egui::ScrollArea::vertical().max_height(300.0).show(ui, |ui| {
            egui::Grid::new("audio_calls").striped(true).show(ui, |ui| {
                for h in ["Time (UTC)", "To", "From", "s", "Result", "File"] {
                    ui.strong(h);
                }
                ui.end_row();
                for c in m.history(&self.query, 200) {
                    ui.label(Utc::from_unix(c.wall_start).text());
                    ui.label(&c.label);
                    ui.label(&c.src_label);
                    ui.label(format!("{:.0}", c.seconds()));
                    ui.label(c.verdict.text());
                    ui.label(c.file.file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default());
                    ui.end_row();
                }
            });
        });
    }

    fn settings_ui(&mut self, ui: &mut Ui) {
        let mut ch = false;
        ch |= ui.checkbox(&mut self.ms.record, "Record the calls (WAV)").changed();
        let mut dir = self.ms.record_dir.clone();
        folder_row(ui, "Folder (empty: default):", &mut dir);
        if dir != self.ms.record_dir {
            self.ms.record_dir = dir;
            ch = true;
        }
        ch |= ui.checkbox(&mut self.ms.allow_only, "Only the allowed list").changed();
        for (label, t) in [
            ("Allowed", &mut self.ms.allow),
            ("Muted", &mut self.ms.mute),
            ("Priority", &mut self.ms.priority),
            ("Labels (id=name)", &mut self.ms.labels),
        ] {
            ui.label(label);
            ch |= ui.add(egui::TextEdit::multiline(t).desired_rows(2)).changed();
        }
        ch |= ui.add(egui::DragValue::new(&mut self.ms.hang_sec).range(0.0..=30.0).speed(0.1).suffix(" s hang")).changed();
        if ch {
            self.link.monitor().set_settings(self.ms.clone());
            self.ms = self.link.monitor().settings();
        }
    }

    fn clips_ui(&mut self, ui: &mut Ui) {
        ui.label("Keeps the last audio in memory, so you can save a clip of what you just heard.");
        ui.horizontal(|ui| {
            let mut on = self.ring.enabled();
            if ui.checkbox(&mut on, "On").changed()
                || ui.add(egui::DragValue::new(&mut self.s.clip_seconds).range(5.0..=600.0).suffix(" s")).changed()
            {
                self.ring.configure(if on { self.s.clip_seconds } else { 0.0 });
            }
            ui.label(format!("{:.0} s ready", self.ring.available_seconds()));
        });
        folder_row(ui, "Folder:", &mut self.s.clip_dir);
        ui.horizontal(|ui| {
            for secs in [10.0, 30.0, 60.0] {
                if ui.button(format!("Save last {secs:.0} s")).clicked() {
                    let now = now_unix();
                    let p = Path::new(&self.s.clip_dir).join(format!("audio_clip_{}.wav", Utc::from_unix(now).stamp()));
                    match self.ring.save(&p, secs) {
                        Ok(sec) => {
                            let bytes = std::fs::metadata(&p).map_or(0, |m| m.len());
                            self.clips.add(Clip {
                                path: p,
                                mode: "audio".into(),
                                label: String::new(),
                                wall_start: now - sec as i64,
                                seconds: sec,
                                bytes,
                                pinned: false,
                            });
                            let _ = self.clips.prune(now);
                            self.msg.clear();
                        }
                        Err(e) => self.msg = e,
                    }
                }
            }
        });
        ui.label(format!("{} clips, {}", self.clips.len(), mb(self.clips.total_bytes())));
        let mut pin = None;
        egui::ScrollArea::vertical().max_height(250.0).show(ui, |ui| {
            for c in self.clips.clips().iter().rev() {
                ui.horizontal(|ui| {
                    let mut p = c.pinned;
                    if ui.checkbox(&mut p, "keep").changed() {
                        pin = Some((c.path.clone(), p));
                    }
                    ui.label(format!("{}  {:.0} s  {}", Utc::from_unix(c.wall_start).text(), c.seconds, c.path.display()));
                });
            }
        });
        if let Some((p, on)) = pin {
            self.clips.set_pinned(&p, on);
            self.s.clip_pins = self.clips.save_pins();
        }
    }

    fn stt_ui(&mut self, ui: &mut Ui) {
        ui.label("Speech to text with a program that you installed (for example whisper.cpp). OnAir does not include a speech engine.");
        let mut ch = ui.checkbox(&mut self.s.stt_on, "On").changed();
        ui.horizontal(|ui| {
            ui.label("Program:");
            ch |= ui.text_edit_singleline(&mut self.s.stt_program).lost_focus();
        });
        ui.horizontal(|ui| {
            ui.label("Arguments:");
            ch |= ui.text_edit_singleline(&mut self.s.stt_args).lost_focus();
        });
        ui.horizontal(|ui| {
            ui.label("Language:");
            ch |= ui.text_edit_singleline(&mut self.s.stt_language).lost_focus();
        });
        if ch {
            self.apply_stt();
        }
        let st = self.stt.stats();
        ui.label(format!(
            "{} transmissions, {} kept, {} filtered, {} skipped, {} waiting{}",
            st.segments,
            st.kept,
            st.filtered,
            st.dropped,
            st.queued,
            if st.busy { ", working" } else { "" }
        ));
        if !st.error.is_empty() {
            ui.colored_label(egui::Color32::LIGHT_RED, &st.error);
        }
        ui.horizontal(|ui| {
            if ui.button("Copy as text").clicked() {
                ui.ctx().copy_text(self.stt.export_text());
            }
            if ui.button("Clear").clicked() {
                self.stt.clear();
            }
        });
        egui::ScrollArea::vertical().max_height(300.0).stick_to_bottom(true).show(ui, |ui| {
            for e in self.stt.entries() {
                let cs: Vec<&str> = e.callsigns.iter().map(|c| c.key.as_str()).collect();
                ui.label(format!(
                    "{} {:.3} MHz {}{}: {}",
                    Utc::from_unix(e.start_ms / 1000).text(),
                    e.freq_hz / 1e6,
                    e.speaker,
                    if cs.is_empty() { String::new() } else { format!(" [{}]", cs.join(", ")) },
                    e.text
                ));
            }
        });
    }
}

impl Panel for VoicePanel {
    fn id(&self) -> &'static str {
        "audio_voice"
    }
    fn title(&self) -> &str {
        "Voice monitor, clips and transcripts"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        engine.add_tap(self.link.tap(""));
        engine.add_tap(self.ring.tap());
        engine.add_tap(self.stt.tap());
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            for (t, n) in [
                (VoiceTab::Calls, "Calls"),
                (VoiceTab::Settings, "Monitor settings"),
                (VoiceTab::Clips, "Clips"),
                (VoiceTab::Transcripts, "Transcripts"),
            ] {
                ui.selectable_value(&mut self.tab, t, n);
            }
        });
        ui.separator();
        match self.tab {
            VoiceTab::Calls => self.calls_ui(ui),
            VoiceTab::Settings => self.settings_ui(ui),
            VoiceTab::Clips => self.clips_ui(ui),
            VoiceTab::Transcripts => self.stt_ui(ui),
        }
        if !self.msg.is_empty() {
            ui.colored_label(egui::Color32::LIGHT_RED, &self.msg);
        }
    }
    fn save(&self) -> Option<String> {
        let mut s = serde_json::to_value(&self.s).ok()?;
        s["monitor"] = serde_json::Value::String(self.link.monitor().save_settings());
        s["clip_on"] = serde_json::Value::Bool(self.ring.enabled());
        Some(s.to_string())
    }
    fn load(&mut self, saved: &str) {
        let Ok(v) = serde_json::from_str::<serde_json::Value>(saved) else {
            return;
        };
        if let Ok(s) = serde_json::from_value::<VoiceSaved>(v.clone()) {
            self.s = s;
        }
        self.s.clip_policy = self.s.clip_policy.clamped();
        self.link.monitor().load_settings(&self.s.monitor);
        self.ms = self.link.monitor().settings();
        if v["clip_on"].as_bool() == Some(true) {
            self.ring.configure(self.s.clip_seconds);
        }
        self.clips.set_policy(self.s.clip_policy);
        self.clips.scan_folder(Path::new(&self.s.clip_dir), "audio_clip_");
        self.clips.load_pins(&self.s.clip_pins);
        self.apply_stt();
    }
}

// ---------------------------------------------------------------- codecs and keys

#[derive(Serialize, Deserialize, Default)]
#[serde(default)]
struct CodecKeySaved {
    codec_dir: String,
    accepted: Vec<String>,
    keys_legal: bool,
}

#[derive(Default)]
struct CodecKeyPanel {
    reg: CodecRegistry,
    keys: KeyStore,
    s: CodecKeySaved,
    csv: String,
    msg: String,
}

impl CodecKeyPanel {
    fn folder(&self) -> PathBuf {
        if self.s.codec_dir.is_empty() { home().join("OnAir").join("codecs") } else { PathBuf::from(&self.s.codec_dir) }
    }
    fn scan(&mut self) {
        let acc = self.s.accepted.clone();
        let r = self.reg.register_programs(&[self.folder()], &|id| acc.iter().any(|a| a == id));
        self.msg = format!("{} codec programs found", r.len());
    }
}

impl Panel for CodecKeyPanel {
    fn id(&self) -> &'static str {
        "audio_codecs_keys"
    }
    fn title(&self) -> &str {
        "Voice codecs and keys"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.heading("Voice codecs");
        ui.label(CODEC_NOTICE);
        let mut dir = self.s.codec_dir.clone();
        folder_row(ui, "Codec program folder (empty: default):", &mut dir);
        self.s.codec_dir = dir;
        if ui.button("Look for codec programs").clicked() {
            self.scan();
        }
        let folder = self.folder();
        let mut changed = false;
        egui::Grid::new("audio_codecs").striped(true).show(ui, |ui| {
            for c in CODECS {
                let mut ok = self.s.accepted.iter().any(|a| a == c.id);
                if ui.checkbox(&mut ok, c.name).on_hover_text("I accept the notice for this codec").changed() {
                    self.s.accepted.retain(|a| a != c.id);
                    if ok {
                        self.s.accepted.push(c.id.to_owned());
                    }
                    changed = true;
                }
                ui.label(c.modes);
                ui.label(self.reg.status_line(c.id, &folder));
                ui.end_row();
            }
        });
        if changed {
            self.scan();
        }
        ui.separator();
        ui.heading("Voice keys");
        let mut legal = self.keys.legal_accepted();
        if ui.checkbox(&mut legal, "I am permitted to decrypt these transmissions (my own system, or with permission)").changed() {
            self.keys.set_legal_accepted(legal);
            self.s.keys_legal = legal;
        }
        ui.label("Keys are kept only in memory for this session. Import them again after a restart.");
        ui.add_enabled_ui(legal, |ui| {
            egui::Grid::new("audio_keys").striped(true).show(ui, |ui| {
                for h in ["Name", "Protocol", "Algorithm", "Key id", "Talkgroup", "On"] {
                    ui.strong(h);
                }
                ui.end_row();
                let mut toggle = None;
                for (i, k) in self.keys.list().into_iter().enumerate() {
                    ui.label(&k.name);
                    ui.label(k.protocol.name());
                    ui.label(k.algorithm.name());
                    ui.label(k.key_id.map(|v| v.to_string()).unwrap_or_default());
                    ui.label(k.talkgroup.map(|v| v.to_string()).unwrap_or_default());
                    let mut on = k.enabled;
                    if ui.checkbox(&mut on, "").changed() {
                        toggle = Some((i, VoiceKey { enabled: on, ..k }));
                    }
                    ui.end_row();
                }
                if let Some((i, k)) = toggle {
                    self.keys.update(i, k);
                }
            });
            ui.label("CSV (name,protocol,algorithm,key,...):");
            ui.add(egui::TextEdit::multiline(&mut self.csv).desired_rows(3).password(true));
            ui.horizontal(|ui| {
                if ui.button("Import").clicked() {
                    let (n, errs) = self.keys.import_csv(&self.csv);
                    self.csv.clear();
                    self.msg =
                        format!("{n} keys imported{}", if errs.is_empty() { String::new() } else { format!("; {}", errs.join("; ")) });
                }
                if ui.button("Copy as CSV").clicked() {
                    ui.ctx().copy_text(self.keys.export_csv());
                }
                if ui.button("Remove all").clicked() {
                    self.keys.clear();
                }
            });
        });
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<CodecKeySaved>(saved) {
            self.s = s;
            self.keys.set_legal_accepted(self.s.keys_legal);
            self.scan();
        }
    }
}
