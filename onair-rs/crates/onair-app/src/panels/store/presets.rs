// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `store_presets`: the presets of the receiver.

use super::*;

pub(super) struct PresetsPanel {
    sh: Sh,
    store: Option<preset::Store>,
    name: String,
    status: String,
}

impl PresetsPanel {
    pub(super) fn new(sh: Sh) -> Self {
        PresetsPanel {
            sh,
            store: None,
            name: String::new(),
            status: String::new(),
        }
    }

    pub(super) fn path(&self) -> PathBuf {
        self.sh.borrow_mut().root().join("presets.json")
    }

    pub(super) fn persist(&mut self) {
        if let Some(s) = &self.store {
            let _ = write_later(self.path(), s.to_text().into_bytes());
        }
    }

    /// Apply what this program can: the frequency, the gain, the radio settings.
    pub(super) fn apply(&mut self, p: &Preset, cx: &mut PanelCtx<'_>) {
        let r = preset::apply_preset(p, &preset::RadioCaps::default());
        let mut done = Vec::new();
        if let Some(PValue::Num(mhz)) = r.apply.get("freqMhz") {
            tune_to(cx, mhz * 1e6, &p.mode);
            done.push("frequency");
        } else if mode_known(&p.mode) {
            let here = cx.center + cx.offset;
            tune_to(cx, here, &p.mode);
        }
        if let Some(PValue::Flag(true)) = r.apply.get("autoGain") {
            cx.send(Command::SetGain(None));
            done.push("automatic gain");
        } else if let Some(PValue::Num(g)) = r.apply.get("gainDb") {
            cx.send(Command::SetGain(Some(*g as f32)));
            done.push("gain");
        }
        let radio_keys = r.apply.keys().filter(|k| *k == "ppm" || k.starts_with("radio.")).count();
        if radio_keys > 0 {
            let (radio, ppm) = preset::radio_from(&r.apply, &cx.snapshot.radio);
            cx.set_radio(radio, ppm);
            done.push("radio settings");
        }
        let rest = (r.apply.len() + 1).saturating_sub(done.len() + radio_keys.max(1));
        self.status = format!(
            "{}: set {}{}{}",
            p.name,
            if done.is_empty() {
                "nothing".into()
            } else {
                done.join(", ")
            },
            if rest > 0 {
                format!("; {rest} settings this program does not take yet")
            } else {
                String::new()
            },
            if r.notes.is_empty() {
                String::new()
            } else {
                format!("; {}", r.notes.join("; "))
            }
        );
    }
}

impl PresetsPanel {
    pub(super) fn load_store(&mut self) {
        if self.store.is_none() {
            let (s, notes) =
                preset::Store::load(&self.path()).unwrap_or_else(|e| (preset::Store::default(), e));
            if !notes.is_empty() {
                self.status = notes;
            }
            self.store = Some(s);
        }
    }
}

impl Panel for PresetsPanel {
    fn id(&self) -> &'static str {
        "store_presets"
    }
    fn title(&self) -> &str {
        "Presets"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn slot_ui(&mut self, slot: Slot, ui: &mut Ui, cx: &mut PanelCtx<'_>) -> bool {
        if slot != Slot::Presets {
            return false;
        }
        self.load_store();
        let mode = cx.mode.as_str().to_string();
        let list: Vec<Preset> = self
            .store
            .as_ref()
            .expect("loaded above")
            .for_mode(&mode)
            .into_iter()
            .cloned()
            .collect();
        let mut apply = None;
        ui.horizontal_wrapped(|ui| {
            if ui
                .button("Presets")
                .on_hover_text("Save, import and manage the presets")
                .clicked()
            {
                cx.open_panel("store_presets");
            }
            for p in list.iter().take(8) {
                if ui
                    .small_button(&p.name)
                    .on_hover_text("Apply this preset")
                    .clicked()
                {
                    apply = Some(p.clone());
                }
            }
        });
        if let Some(p) = apply {
            self.apply(&p, cx);
            if let Some(s) = self.store.as_mut() {
                s.touch(&p.id);
            }
            self.persist();
        }
        true
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        self.load_store();
        let mode = cx.mode.as_str().to_string();
        ui.label(format!("Presets for {mode}"));
        let list: Vec<Preset> = self
            .store
            .as_ref()
            .expect("loaded above")
            .for_mode(&mode)
            .into_iter()
            .cloned()
            .collect();
        let mut apply = None;
        let mut remove = None;
        let mut export_p = None;
        egui::Grid::new("store-presets")
            .striped(true)
            .show(ui, |ui| {
                for p in &list {
                    ui.label(&p.name);
                    if ui.small_button("Apply").clicked() {
                        apply = Some(p.clone());
                    }
                    if ui.small_button("Export").clicked() {
                        export_p = Some(p.clone());
                    }
                    if !p.builtin && ui.small_button("Delete").clicked() {
                        remove = Some(p.id.clone());
                    }
                    ui.end_row();
                }
            });
        if let Some(p) = apply {
            self.apply(&p, cx);
            if let Some(s) = self.store.as_mut() {
                s.touch(&p.id);
            }
            self.persist();
        }
        if let Some(id) = remove {
            if let Some(s) = self.store.as_mut() {
                s.remove(&id);
            }
            self.persist();
        }
        if let Some(p) = export_p
            && let Some(path) = rfd::FileDialog::new()
                .set_file_name(preset::suggested_file_name(&p))
                .add_filter("OnAir preset", &["onairpreset"])
                .save_file()
        {
            let _ = write_later(path, preset::export_text(&p, false).into_bytes());
        }
        ui.separator();
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.name)
                    .hint_text("name")
                    .desired_width(140.0),
            );
            if ui
                .button("Save as a preset")
                .on_hover_text("Save the frequency and the Radio settings (correction, converter, direct sampling ...) under this name")
                .clicked()
            {
                let mut p = Preset {
                    version: preset::SCHEMA_VERSION,
                    name: if self.name.trim().is_empty() {
                        "Preset".into()
                    } else {
                        self.name.trim().into()
                    },
                    mode: mode.clone(),
                    ..Default::default()
                };
                let mhz = (cx.center + cx.offset) / 1e6;
                if preset::validate("freqMhz", &PValue::Num(mhz)).is_ok() {
                    p.values.insert("freqMhz".into(), PValue::Num(mhz));
                }
                preset::put_radio(&mut p, &cx.snapshot.radio, cx.ppm);
                if let Some(s) = self.store.as_mut() {
                    s.add(p);
                }
                self.name.clear();
                self.persist();
            }
            if ui.button("Import...").clicked()
                && let Some(path) = rfd::FileDialog::new()
                    .add_filter("OnAir preset", &["onairpreset", "json"])
                    .pick_file()
            {
                let r = std::fs::read_to_string(&path)
                    .map_err(|e| e.to_string())
                    .and_then(|t| preset::import_text(&t));
                match r {
                    Ok((p, notes)) => {
                        if let Some(s) = self.store.as_mut() {
                            s.add(p);
                        }
                        self.status = if notes.is_empty() {
                            "imported".into()
                        } else {
                            notes
                        };
                        self.persist();
                    }
                    Err(e) => self.status = e,
                }
            }
        });
        ui.label(&self.status);
    }
}
