// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice: the monitor and the clips. The transcripts have their own window
//! (`stt_panel.rs`).

use super::*;

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub(super) struct VoiceSaved {
    monitor: String,
    clip_seconds: f64,
    clip_dir: String,
    clip_policy: ClipPolicy,
    clip_pins: String,
}

impl Default for VoiceSaved {
    fn default() -> Self {
        VoiceSaved {
            monitor: String::new(),
            clip_seconds: 60.0,
            clip_dir: default_dir("Clips"),
            clip_policy: ClipPolicy::default(),
            clip_pins: String::new(),
        }
    }
}

#[derive(PartialEq, Clone, Copy, Default)]
pub(super) enum VoiceTab {
    #[default]
    Calls,
    Settings,
    Clips,
}

pub(super) struct VoicePanel {
    link: MonitorLink,
    ms: MonitorSettings,
    ring: ClipRing,
    clips: ClipHistory,
    s: VoiceSaved,
    tab: VoiceTab,
    query: String,
    msg: String,
}

impl Default for VoicePanel {
    fn default() -> Self {
        let m = Arc::new(Monitor::new("voice", &user_dir().join("Voice")));
        #[cfg(test)]
        let seeded = std::env::var("AUDIT_SEED").is_ok().then(|| seed(&m));
        #[allow(unused_mut)]
        let mut p = VoicePanel {
            ms: m.settings(),
            link: MonitorLink::new(m),
            ring: ClipRing::new(),
            clips: ClipHistory::new("audio"),
            s: VoiceSaved::default(),
            tab: VoiceTab::default(),
            query: String::new(),
            msg: String::new(),
        };
        #[cfg(test)]
        if let Some(dir) = seeded {
            p.ms = p.link.monitor().settings();
            p.s.clip_dir = dir.to_string_lossy().into_owned();
            p.clips.scan_folder(&dir, "audio_clip_");
        }
        p
    }
}

/// `AUDIT_SEED=1` (the UI audit): a recorded call in the history, a call on
/// the air with its talkgroup held, and a saved clip, so the hold, mute,
/// release and clip buttons have something to act on. Made-up IDs.
#[cfg(test)]
fn seed(m: &Monitor) -> std::path::PathBuf {
    use rusty_air_sdr_voice::CallInfo;
    let dir = user_dir().join("Voice");
    m.set_settings(MonitorSettings { record: true, record_dir: dir.to_string_lossy().into_owned(), hold_sec: 3600.0, hang_sec: 3600.0, ..m.settings() });
    let done = CallInfo { src: 1001, dst: 10, slot: 1, ..Default::default() };
    m.offer(&done);
    m.audio(&done, &[0.1; 8000], 1, 8000);
    m.end_call(&done);
    let live = CallInfo { src: 1002, dst: 20, slot: 2, ..Default::default() };
    m.offer(&live);
    m.audio(&live, &[0.1; 800], 1, 8000);
    m.hold_current();
    let clips = user_dir().join("Clips");
    let _ = std::fs::create_dir_all(&clips);
    if let Ok(mut w) = rusty_air_sdr_audio::wav::WavWriter::create(clips.join("audio_clip_seed.wav"), 8000, 1) {
        let _ = w.write_i16(&[1000; 8000]);
        let _ = w.finish();
    }
    clips
}

impl VoicePanel {
    pub(super) fn calls_ui(&mut self, ui: &mut Ui) {
        let m = self.link.monitor().clone();
        match m.now_talking() {
            Some(c) => {
                ui.heading(format!("{}  from {}", c.label, c.src_label));
                let tok = c.info.target_token();
                let s = m.settings();
                let held = !tok.is_empty() && s.hold.trim().eq_ignore_ascii_case(tok.trim());
                let muted = s.mute.split(',').any(|t| t.trim().eq_ignore_ascii_case(tok.trim()));
                ui.horizontal(|ui| {
                    if crate::widgets::act_button(ui, "Hold this talkgroup", !held, "This talkgroup is held").clicked() {
                        m.hold_current();
                    }
                    let mute = if muted { "Muted" } else { "Mute this talkgroup" };
                    if crate::widgets::act_button(ui, mute, !muted, "Monitor settings lists the muted talkgroups").clicked() {
                        m.mute_token(&tok);
                    }
                });
            }
            None => {
                ui.label("No call now.");
            }
        }
        let held = m.settings().hold;
        let text = if held.is_empty() { "Release hold".to_owned() } else { format!("Release hold ({held})") };
        if crate::widgets::act_button(ui, &text, !held.is_empty(), "No talkgroup is held").clicked() {
            m.release_hold();
        }
        let (n, lost) = self.link.stats();
        ui.label(format!("{n} call updates, {lost} lost"));
        ui.horizontal(|ui| {
            let name_lbl = ui.label("Find:");
            ui.text_edit_singleline(&mut self.query).labelled_by(name_lbl.id);
            if crate::widgets::act_button(ui, "Clear history", !m.history("", 1).is_empty(), crate::widgets::NOTHING_YET).clicked() {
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
}

impl Panel for VoicePanel {
    fn id(&self) -> &'static str {
        "audio_voice"
    }
    fn title(&self) -> &str {
        "Voice monitor and clips"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        engine.add_tap(self.link.tap(""));
        engine.add_tap(self.ring.tap());
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            for (t, n) in [
                (VoiceTab::Calls, "Calls"),
                (VoiceTab::Settings, "Monitor settings"),
                (VoiceTab::Clips, "Clips"),
            ] {
                ui.selectable_value(&mut self.tab, t, n);
            }
            if ui.button("Transcripts…").on_hover_text("Speech to text, captions and the speech model").clicked() {
                cx.open_panel("audio_transcripts");
            }
        });
        ui.separator();
        match self.tab {
            VoiceTab::Calls => self.calls_ui(ui),
            VoiceTab::Settings => self.settings_ui(ui),
            VoiceTab::Clips => self.clips_ui(ui),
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
    }
}
