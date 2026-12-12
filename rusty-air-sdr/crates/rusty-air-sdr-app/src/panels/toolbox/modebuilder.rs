// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools > Mode Builder (port of the editor of `app/panels/modebuilder_ui.cpp`):
//! write a mode definition (JSON, the format of `docs/MODE-BUILDER.md`),
//! check it, test it on generated signals, keep it in the data folder and
//! use it in the receiver (the mode "Mode Builder" with this definition).
//! The decoder is `rusty_air_sdr_mode_modebuilder`.

use crate::panels::{Panel, PanelCtx, PanelGroup};
use super::modebuilder_form::form;
use super::modebuilder_run::{GenSet, TestResult, frames_csv, frames_json, run_generated, run_recording, save_signal, table};
use egui::{Color32, RichText, Ui};
use rusty_air_sdr_engine::Command;
use rusty_air_sdr_mode_modebuilder::def::{Mod, to_json};
use rusty_air_sdr_mode_modebuilder::{DEFAULT_EXAMPLE, Definition, EXAMPLES, ID, parse_definition};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

/// A file name for a definition id: `[a-z0-9_-]`, at most 64 characters.
pub(super) fn file_name(id: &str) -> String {
    let s: String =
        id.chars().filter_map(|c| (c.is_ascii_alphanumeric() || c == '-' || c == '_').then_some(c.to_ascii_lowercase())).take(64).collect();
    format!("{}.json", if s.is_empty() { "definition" } else { &s })
}

/// The saved definitions (file stems), sorted.
pub(super) fn saved_list(dir: &Path) -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(dir)
        .map(|rd| {
            rd.flatten()
                .filter_map(|e| {
                    e.path().extension().is_some_and(|x| x == "json").then(|| e.path().file_stem()?.to_str().map(str::to_string)).flatten()
                })
                .collect()
        })
        .unwrap_or_default();
    v.sort();
    v
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct Saved {
    pub(super) text: String,
    /// Show the form (not the JSON text).
    pub(super) form: bool,
    /// The form keeps "cycle symbols" at the smallest correct value.
    pub(super) keep_cycle_min: bool,
    pub(super) generated: GenSet,
    /// The recording for the test.
    pub(super) rec_path: String,
    /// Samples per second; 0: from the file, or the rate of the definition.
    pub(super) rec_rate: f64,
    /// The signal frequency minus the centre of the recording, Hz.
    pub(super) rec_offset: f64,
}

impl Default for Saved {
    fn default() -> Self {
        Saved {
            text: EXAMPLES.iter().find(|e| e.0 == DEFAULT_EXAMPLE).map_or(String::new(), |e| e.1.to_string()),
            form: true,
            keep_cycle_min: true,
            generated: GenSet::default(),
            rec_path: String::new(),
            rec_rate: 0.0,
            rec_offset: 0.0,
        }
    }
}

/// The state that the worker thread and the window share.
#[derive(Default)]
pub(super) struct Job {
    pub(super) busy: bool,
    pub(super) result: Option<TestResult>,
    /// The message of the last job that gave no frames (a written file, an error).
    pub(super) msg: String,
}

pub(crate) struct ModeBuilderPanel {
    pub(super) s: Saved,
    dir: PathBuf,
    /// The problems of the last check (error, text).
    pub(super) issues: Vec<(bool, String)>,
    pub(super) note: String,
    pub(super) job: Arc<Mutex<Job>>,
    /// The text that `def` came from, and the definition in the form.
    cache: Option<(String, Definition)>,
}

fn lock(j: &Mutex<Job>) -> std::sync::MutexGuard<'_, Job> {
    j.lock().unwrap_or_else(|e| e.into_inner())
}

fn seed_now() -> u32 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(1, |d| d.as_secs() as u32)
}

impl ModeBuilderPanel {
    pub(crate) fn new(data_dir: PathBuf) -> Self {
        ModeBuilderPanel {
            s: Saved::default(),
            dir: data_dir.join("modebuilder"),
            issues: Vec::new(),
            note: String::new(),
            job: Arc::default(),
            cache: None,
        }
    }

    /// The definition for the form: `None` when the text is not a JSON
    /// object or is an OFDM definition (the form has no OFDM values).
    pub(super) fn form_def(&mut self) -> Option<&mut Definition> {
        if self.cache.as_ref().is_none_or(|c| c.0 != self.s.text) {
            let object = serde_json::from_str::<serde_json::Value>(&self.s.text).is_ok_and(|v| v.is_object());
            let d = parse_definition(&self.s.text).def;
            self.cache = (object && d.modulation != Mod::Ofdm).then(|| (self.s.text.clone(), d));
        }
        self.cache.as_mut().map(|c| &mut c.1)
    }

    /// Write the definition of the form into the text and check it.
    pub(super) fn form_changed(&mut self) {
        if let Some(c) = self.cache.as_mut() {
            self.s.text = to_json(&c.1);
            c.0 = self.s.text.clone();
        }
        self.note.clear();
        self.check();
    }

    /// Write the text again in the standard layout.
    pub(super) fn tidy(&mut self) {
        match self.check() {
            Some(d) => self.s.text = to_json(&d),
            None => self.note = "Fix the errors first.".into(),
        }
    }

    /// Parse the text; keep the problems. The definition when it has no errors.
    pub(super) fn check(&mut self) -> Option<Definition> {
        let r = parse_definition(&self.s.text);
        self.issues = r.issues.iter().map(|i| (i.error, i.text())).collect();
        r.ok.then_some(r.def)
    }

    pub(super) fn set_text(&mut self, t: &str) {
        self.s.text = t.to_string();
        self.issues.clear();
        self.note.clear();
    }

    pub(super) fn save_def(&mut self) {
        let Some(d) = self.check() else {
            self.note = "Fix the errors first.".into();
            return;
        };
        let path = self.dir.join(file_name(&d.id));
        let _ = std::fs::create_dir_all(&self.dir);
        self.note = match std::fs::write(&path, &self.s.text) {
            Ok(()) => format!("Saved {}", path.display()),
            Err(e) => format!("Could not save {}: {e}", path.display()),
        };
    }

    pub(super) fn load_def(&mut self, stem: &str) {
        match std::fs::read_to_string(self.dir.join(format!("{stem}.json"))) {
            Ok(t) => self.set_text(&t),
            Err(e) => self.note = format!("Could not read {stem}: {e}"),
        }
    }

    /// Use the definition in the receiver: the mode and its "definition" setting.
    pub(super) fn use_in_receiver(&mut self, cx: &mut PanelCtx<'_>) {
        if self.check().is_none() {
            self.note = "Fix the errors first.".into();
            return;
        }
        cx.set_mode(ID);
        cx.send(Command::SetParam { key: "definition".into(), value: self.s.text.clone() });
        self.note = "The receiver now uses this definition (mode Mode Builder).".into();
    }

    /// Do `f` on a worker thread; one job at a time.
    fn start_work(&mut self, f: impl FnOnce() -> Result<TestResult, String> + Send + 'static) {
        let job = self.job.clone();
        {
            let mut j = lock(&job);
            if j.busy {
                return;
            }
            j.busy = true;
            j.msg.clear();
        }
        let r = std::thread::Builder::new().name("modebuilder-test".into()).spawn(move || {
            let res = f();
            let mut j = lock(&job);
            j.busy = false;
            match res {
                Ok(r) => j.result = Some(r),
                Err(m) => j.msg = m,
            }
        });
        if r.is_err() {
            lock(&self.job).busy = false;
        }
    }

    pub(super) fn start_test(&mut self) {
        let Some(d) = self.check() else { return };
        let g = self.s.generated.clone();
        self.start_work(move || Ok(run_generated(&d, &g, seed_now())));
    }

    pub(super) fn start_save_signal(&mut self, path: PathBuf) {
        let Some(d) = self.check() else { return };
        let g = self.s.generated.clone();
        // The message of a written file goes the same way as an error.
        self.start_work(move || Err(save_signal(&d, &g, seed_now(), &path).unwrap_or_else(|e| e)));
    }

    pub(super) fn start_recording_test(&mut self) {
        let Some(d) = self.check() else { return };
        let (path, rate, off) = (PathBuf::from(self.s.rec_path.trim()), self.s.rec_rate, self.s.rec_offset);
        self.start_work(move || run_recording(&d, &path, rate, off));
    }

    /// Write the measured deviation and offset of a test into the definition.
    pub(super) fn use_measured(&mut self, v: &rusty_air_sdr_mode_modebuilder::rx::SignalView) {
        let Some(mut d) = self.check() else {
            self.note = "Fix the errors first.".into();
            return;
        };
        super::modebuilder_signal::apply_measured(&mut d, v);
        self.s.text = to_json(&d);
        self.note = "The measured values are in the definition. Save it, or use it in the receiver.".into();
    }

    fn export(&mut self, json: bool) {
        let Some((name, text)) = lock(&self.job).result.as_ref().map(|r| {
            if json {
                (format!("{}-frames.json", r.def.id), frames_json(&r.def, &r.frames))
            } else {
                (format!("{}-frames.csv", r.def.id), frames_csv(&r.def, &r.frames))
            }
        }) else {
            return;
        };
        if let Some(p) = crate::filedlg::FileDialog::new().set_file_name(name).save_file() {
            self.note = match std::fs::write(&p, text) {
                Ok(()) => format!("Wrote {}", p.display()),
                Err(e) => format!("Cannot write {}: {e}", p.display()),
            };
        }
    }

    fn test_ui(&mut self, ui: &mut Ui) {
        let busy = lock(&self.job).busy;
        ui.horizontal_wrapped(|ui| {
            let g = &mut self.s.generated;
            ui.add(egui::DragValue::new(&mut g.frames).range(1..=500).prefix("Frames "));
            ui.add(egui::DragValue::new(&mut g.snr_db).range(0.0..=60.0).speed(0.5).prefix("SNR ").suffix(" dB"));
            ui.add(egui::DragValue::new(&mut g.cfo_hz).speed(10.0).prefix("Frequency error ").suffix(" Hz"));
            ui.add(egui::DragValue::new(&mut g.clock_ppm).range(-500.0..=500.0).prefix("Clock error ").suffix(" ppm"));
        });
        ui.horizontal_wrapped(|ui| {
            ui.add_enabled_ui(!busy, |ui| {
                if ui.button("Test on a generated signal").clicked() {
                    self.start_test();
                }
                if ui.button("Save the test signal...").clicked()
                    && let Some(d) = self.check()
                    && let Some(p) = crate::filedlg::FileDialog::new().set_file_name(format!("{}_{:.0}sps.cf32", d.id, d.sample_rate)).save_file()
                {
                    self.start_save_signal(p);
                }
            });
        });
        ui.horizontal_wrapped(|ui| {
            let name_lbl = ui.label("Recording");
            ui.add(egui::TextEdit::singleline(&mut self.s.rec_path).desired_width(260.0).hint_text("IQ file: raw, WAV or SigMF")).labelled_by(name_lbl.id);
            if ui.button("Browse...").clicked()
                && let Some(p) = crate::filedlg::FileDialog::new().pick_file()
            {
                self.s.rec_path = p.display().to_string();
            }
            ui.add(egui::DragValue::new(&mut self.s.rec_rate).range(0.0..=100e6).speed(1000.0).prefix("Rate ").suffix(" Hz"))
                .on_hover_text("Samples per second. 0: the rate of the file, or the rate of the definition.");
            ui.add(egui::DragValue::new(&mut self.s.rec_offset).speed(100.0).prefix("Offset ").suffix(" Hz"))
                .on_hover_text("The signal frequency minus the centre frequency of the recording.");
            if ui.add_enabled(!busy && !self.s.rec_path.trim().is_empty(), egui::Button::new("Test on the recording")).clicked() {
                self.start_recording_test();
            }
        });
        if busy {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Working...");
            });
        }
        let (mut csv, mut json) = (false, false);
        let mut measured = None;
        {
            let j = lock(&self.job);
            if !j.msg.is_empty() {
                ui.label(&j.msg);
            }
            if let Some(r) = j.result.as_ref() {
                ui.label(&r.text);
                table(ui, r);
                ui.add_enabled_ui(!r.frames.is_empty(), |ui| {
                    ui.horizontal(|ui| {
                        csv = ui.button("Export CSV...").clicked();
                        json = ui.button("Export JSON...").clicked();
                    });
                });
                egui::CollapsingHeader::new("Signal").id_salt("mb_signal").show(ui, |ui| {
                    if super::modebuilder_signal::show(ui, &r.signal) {
                        measured = Some(r.signal.clone());
                    }
                });
            }
        }
        if let Some(v) = measured {
            self.use_measured(&v);
        }
        if csv || json {
            self.export(json);
        }
    }
}

impl Panel for ModeBuilderPanel {
    fn id(&self) -> &'static str {
        "toolbox_mode_builder"
    }
    fn title(&self) -> &str {
        "Mode Builder"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("mb_example").selected_text("Load an example").show_ui(ui, |ui| {
                for (n, t) in EXAMPLES {
                    if ui.selectable_label(false, *n).clicked() {
                        self.set_text(t);
                    }
                }
            });
            let saved = saved_list(&self.dir);
            ui.add_enabled_ui(!saved.is_empty(), |ui| {
                egui::ComboBox::from_id_salt("mb_saved").selected_text("Load a saved one").show_ui(ui, |ui| {
                    for n in &saved {
                        if ui.selectable_label(false, n).clicked() {
                            self.load_def(n);
                        }
                    }
                });
            });
            if ui.button("Check").clicked() && self.check().is_some() {
                self.note = "No errors.".into();
            }
            if ui.button("Save").on_hover_text(format!("Into {}", self.dir.display())).clicked() {
                self.save_def();
            }
            if ui.button("Use in the receiver").clicked() {
                self.use_in_receiver(cx);
            }
        });
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.s.form, true, "Form");
            ui.selectable_value(&mut self.s.form, false, "JSON");
            if ui.button("Tidy").on_hover_text("Write the JSON text again in the standard layout.").clicked() {
                self.tidy();
                crate::notice::show(ui.ctx(), "The JSON text is in the standard layout");
            }
        });
        if !self.note.is_empty() {
            ui.label(&self.note);
        }
        for (err, t) in &self.issues {
            let c = if *err { Color32::from_rgb(230, 80, 70) } else { Color32::from_rgb(230, 170, 40) };
            ui.label(RichText::new(format!("{} {t}", if *err { "Error:" } else { "Warning:" })).color(c));
        }
        egui::CollapsingHeader::new("Test").id_salt("mb_test").show(ui, |ui| self.test_ui(ui));
        ui.separator();
        egui::ScrollArea::vertical().id_salt("mb_text").show(ui, |ui| {
            if self.s.form {
                let mut keep = self.s.keep_cycle_min;
                match self.form_def() {
                    Some(d) => {
                        if form(ui, d, &mut keep) {
                            self.form_changed();
                        }
                    }
                    None => {
                        ui.label("The form cannot show this text (JSON with syntax errors, or an OFDM definition). Use the JSON view.");
                    }
                }
                self.s.keep_cycle_min = keep;
            } else if ui.add(egui::TextEdit::multiline(&mut self.s.text).code_editor().desired_width(f32::INFINITY).desired_rows(24)).changed() {
                self.issues.clear();
            }
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str(saved) {
            self.s = s;
        }
    }
}
