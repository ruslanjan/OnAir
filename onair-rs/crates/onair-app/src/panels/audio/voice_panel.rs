// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice: the monitor and the transcriber.

use super::*;

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub(super) struct VoiceSaved {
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
pub(super) enum VoiceTab {
    #[default]
    Calls,
    Settings,
    Clips,
    Transcripts,
}

pub(super) struct VoicePanel {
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
        let m = Arc::new(Monitor::new("voice", &home().join("RustyAirSDR").join("Voice")));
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
    pub(super) fn apply_stt(&mut self) {
        let mut c = self.stt.config();
        c.enabled = self.s.stt_on;
        c.speech.language = self.s.stt_language.clone();
        self.stt.configure(c);
        if self.s.stt_on && !self.s.stt_program.trim().is_empty() {
            let args: Vec<&str> = self.s.stt_args.split_whitespace().collect();
            let e: Arc<dyn SpeechEngine> =
                Arc::new(ExternalEngine::new(self.s.stt_program.trim(), &args));
            self.stt.set_engine(Some(e));
        } else {
            self.stt.set_engine(None);
        }
    }

    pub(super) fn calls_ui(&mut self, ui: &mut Ui) {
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
        egui::ScrollArea::vertical()
            .max_height(300.0)
            .show(ui, |ui| {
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
                        ui.label(
                            c.file
                                .file_name()
                                .map(|f| f.to_string_lossy().into_owned())
                                .unwrap_or_default(),
                        );
                        ui.end_row();
                    }
                });
            });
    }

    pub(super) fn settings_ui(&mut self, ui: &mut Ui) {
        let mut ch = false;
        ch |= ui
            .checkbox(&mut self.ms.record, "Record the calls (WAV)")
            .changed();
        let mut dir = self.ms.record_dir.clone();
        folder_row(ui, "Folder (empty: default):", &mut dir);
        if dir != self.ms.record_dir {
            self.ms.record_dir = dir;
            ch = true;
        }
        ch |= ui
            .checkbox(&mut self.ms.allow_only, "Only the allowed list")
            .changed();
        for (label, t) in [
            ("Allowed", &mut self.ms.allow),
            ("Muted", &mut self.ms.mute),
            ("Priority", &mut self.ms.priority),
            ("Labels (id=name)", &mut self.ms.labels),
        ] {
            ui.label(label);
            ch |= ui
                .add(egui::TextEdit::multiline(t).desired_rows(2))
                .changed();
        }
        ch |= ui
            .add(
                egui::DragValue::new(&mut self.ms.hang_sec)
                    .range(0.0..=30.0)
                    .speed(0.1)
                    .suffix(" s hang"),
            )
            .changed();
        if ch {
            self.link.monitor().set_settings(self.ms.clone());
            self.ms = self.link.monitor().settings();
        }
    }

    pub(super) fn clips_ui(&mut self, ui: &mut Ui) {
        ui.label("Keeps the last audio in memory, so you can save a clip of what you just heard.");
        ui.horizontal(|ui| {
            let mut on = self.ring.enabled();
            if ui.checkbox(&mut on, "On").changed()
                || ui
                    .add(
                        egui::DragValue::new(&mut self.s.clip_seconds)
                            .range(5.0..=600.0)
                            .suffix(" s"),
                    )
                    .changed()
            {
                self.ring
                    .configure(if on { self.s.clip_seconds } else { 0.0 });
            }
            ui.label(format!("{:.0} s ready", self.ring.available_seconds()));
        });
        folder_row(ui, "Folder:", &mut self.s.clip_dir);
        ui.horizontal(|ui| {
            for secs in [10.0, 30.0, 60.0] {
                if ui.button(format!("Save last {secs:.0} s")).clicked() {
                    let now = now_unix();
                    let p = Path::new(&self.s.clip_dir)
                        .join(format!("audio_clip_{}.wav", Utc::from_unix(now).stamp()));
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
        ui.label(format!(
            "{} clips, {}",
            self.clips.len(),
            mb(self.clips.total_bytes())
        ));
        let mut pin = None;
        egui::ScrollArea::vertical()
            .max_height(250.0)
            .show(ui, |ui| {
                for c in self.clips.clips().iter().rev() {
                    ui.horizontal(|ui| {
                        let mut p = c.pinned;
                        if ui.checkbox(&mut p, "keep").changed() {
                            pin = Some((c.path.clone(), p));
                        }
                        ui.label(format!(
                            "{}  {:.0} s  {}",
                            Utc::from_unix(c.wall_start).text(),
                            c.seconds,
                            c.path.display()
                        ));
                    });
                }
            });
        if let Some((p, on)) = pin {
            self.clips.set_pinned(&p, on);
            self.s.clip_pins = self.clips.save_pins();
        }
    }

    pub(super) fn stt_ui(&mut self, ui: &mut Ui) {
        ui.label("Speech to text with a program that you installed (for example whisper.cpp). OnAir does not include a speech engine.");
        let mut ch = ui.checkbox(&mut self.s.stt_on, "On").changed();
        ui.horizontal(|ui| {
            ui.label("Program:");
            ch |= ui
                .text_edit_singleline(&mut self.s.stt_program)
                .lost_focus();
        });
        ui.horizontal(|ui| {
            ui.label("Arguments:");
            ch |= ui.text_edit_singleline(&mut self.s.stt_args).lost_focus();
        });
        ui.horizontal(|ui| {
            ui.label("Language:");
            ch |= ui
                .text_edit_singleline(&mut self.s.stt_language)
                .lost_focus();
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
        egui::ScrollArea::vertical()
            .max_height(300.0)
            .stick_to_bottom(true)
            .show(ui, |ui| {
                for e in self.stt.entries() {
                    let cs: Vec<&str> = e.callsigns.iter().map(|c| c.key.as_str()).collect();
                    ui.label(format!(
                        "{} {:.3} MHz {}{}: {}",
                        Utc::from_unix(e.start_ms / 1000).text(),
                        e.freq_hz / 1e6,
                        e.speaker,
                        if cs.is_empty() {
                            String::new()
                        } else {
                            format!(" [{}]", cs.join(", "))
                        },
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
        self.clips
            .scan_folder(Path::new(&self.s.clip_dir), "audio_clip_");
        self.clips.load_pins(&self.s.clip_pins);
        self.apply_stt();
    }
}
