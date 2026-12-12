// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The speech codecs and the voice keys.

use super::*;

#[derive(Serialize, Deserialize, Default)]
#[serde(default)]
pub(super) struct CodecKeySaved {
    codec_dir: String,
    accepted: Vec<String>,
    keys_legal: bool,
}

#[derive(Default)]
pub(super) struct CodecKeyPanel {
    reg: CodecRegistry,
    keys: KeyStore,
    s: CodecKeySaved,
    csv: String,
    msg: String,
}

impl CodecKeyPanel {
    pub(super) fn folder(&self) -> PathBuf {
        if self.s.codec_dir.is_empty() {
            user_dir().join("codecs")
        } else {
            PathBuf::from(&self.s.codec_dir)
        }
    }
    pub(super) fn scan(&mut self) {
        let acc = self.s.accepted.clone();
        let r = self
            .reg
            .register_programs(&[self.folder()], &|id| acc.iter().any(|a| a == id));
        self.msg = rusty_air_sdr_voice::codec::scan_summary(&r);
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
        egui::Grid::new("audio_codecs")
            .striped(true)
            .show(ui, |ui| {
                for c in CODECS {
                    let mut ok = self.s.accepted.iter().any(|a| a == c.id);
                    if ui
                        .checkbox(&mut ok, c.name)
                        .on_hover_text("I accept the notice for this codec")
                        .changed()
                    {
                        self.s.accepted.retain(|a| a != c.id);
                        if ok {
                            self.s.accepted.push(c.id.to_owned());
                        }
                        changed = true;
                    }
                    ui.label(c.modes);
                    ui.label(self.reg.status_line(c, &folder));
                    ui.end_row();
                }
            });
        if changed {
            self.scan();
        }
        ui.separator();
        ui.heading("Voice keys");
        let mut legal = self.keys.legal_accepted();
        if ui
            .checkbox(
                &mut legal,
                "I am permitted to decrypt these transmissions (my own system, or with permission)",
            )
            .changed()
        {
            self.keys.set_legal_accepted(legal);
            self.s.keys_legal = legal;
        }
        ui.label(
            "Keys are kept only in memory for this session. Import them again after a restart.",
        );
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
                    if crate::widgets::named_checkbox(ui, &mut on, &format!("Use the key {}", k.name)).changed() {
                        toggle = Some((i, VoiceKey { enabled: on, ..k }));
                    }
                    ui.end_row();
                }
                if let Some((i, k)) = toggle {
                    self.keys.update(i, k);
                }
            });
            ui.label("CSV (name,protocol,algorithm,key,...):");
            ui.add(
                egui::TextEdit::multiline(&mut self.csv)
                    .desired_rows(3)
                    .password(true),
            );
            ui.horizontal(|ui| {
                if ui.button("Import").clicked() {
                    let (n, errs) = self.keys.import_csv(&self.csv);
                    self.csv.clear();
                    self.msg = format!(
                        "{n} keys imported{}",
                        if errs.is_empty() {
                            String::new()
                        } else {
                            format!("; {}", errs.join("; "))
                        }
                    );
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
