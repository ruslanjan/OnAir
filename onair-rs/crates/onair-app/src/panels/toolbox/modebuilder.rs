// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools > Mode Builder (port of the editor of `app/panels/modebuilder_ui.cpp`):
//! write a mode definition (JSON, the format of `docs/MODE-BUILDER.md`),
//! check it, test it on generated signals, keep it in the data folder and
//! use it in the receiver (the mode "Mode Builder" with this definition).
//! The decoder is `onair_mode_modebuilder`.

use crate::panels::{Panel, PanelCtx, PanelGroup};
use egui::{Color32, RichText, Ui};
use onair_engine::Command;
use onair_mode_modebuilder::signal::{GenOptions, Rng, generate, random_frame};
use onair_mode_modebuilder::{DEFAULT_EXAMPLE, Definition, EXAMPLES, ID, parse_definition, rx};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

/// Frames sent in one test.
const TEST_FRAMES: usize = 8;

/// The result of one test on generated signals.
#[derive(Debug, Clone, Default, PartialEq)]
pub(super) struct TestResult {
    pub(super) sent: usize,
    /// Good frames that were sent.
    pub(super) matched: usize,
    /// Good frames that were not sent (must be 0).
    pub(super) false_frames: usize,
    /// The display lines of the good frames.
    pub(super) lines: Vec<String>,
}

/// Send random frames through the generator (with noise) and the receiver.
pub(super) fn run_test(d: &Definition, snr_db: f64, seed: u32) -> TestResult {
    let mut rng = Rng::new(seed.wrapping_mul(7919) | 1);
    let sent: Vec<Vec<u8>> = (0..TEST_FRAMES).map(|_| random_frame(d, &mut rng)).collect();
    let o = GenOptions { snr_db, seed, ..GenOptions::default() };
    let iq = generate(d, &sent, &o);
    let mut core = rx::Core::new(d.clone(), d.sample_rate, 0.0);
    let mut got = Vec::new();
    for c in iq.chunks(4096) {
        core.feed(c);
        got.extend(core.take());
    }
    core.flush();
    got.extend(core.take());
    got.retain(|f| f.good());
    let matched = got.iter().filter(|f| sent.contains(&f.bytes)).count();
    TestResult {
        sent: sent.len(),
        matched,
        false_frames: got.len() - matched,
        lines: got.iter().map(|f| if f.display.is_empty() { f.payload.clone() } else { f.display.clone() }).collect(),
    }
}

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
struct Saved {
    text: String,
    snr_db: f64,
}

impl Default for Saved {
    fn default() -> Self {
        Saved { text: EXAMPLES.iter().find(|e| e.0 == DEFAULT_EXAMPLE).map_or(String::new(), |e| e.1.to_string()), snr_db: 20.0 }
    }
}

pub(crate) struct ModeBuilderPanel {
    s: Saved,
    dir: PathBuf,
    /// The problems of the last check (error, text).
    pub(super) issues: Vec<(bool, String)>,
    pub(super) note: String,
    pub(super) test: Arc<Mutex<Option<TestResult>>>,
    pub(super) testing: Arc<Mutex<bool>>,
}

impl ModeBuilderPanel {
    pub(crate) fn new(data_dir: PathBuf) -> Self {
        ModeBuilderPanel {
            s: Saved::default(),
            dir: data_dir.join("modebuilder"),
            issues: Vec::new(),
            note: String::new(),
            test: Arc::default(),
            testing: Arc::default(),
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

    pub(super) fn start_test(&mut self) {
        let Some(d) = self.check() else { return };
        let (out, busy, snr) = (self.test.clone(), self.testing.clone(), self.s.snr_db);
        *busy.lock().unwrap_or_else(|e| e.into_inner()) = true;
        let r = std::thread::Builder::new().name("modebuilder-test".into()).spawn(move || {
            let res = run_test(&d, snr, 1);
            *out.lock().unwrap_or_else(|e| e.into_inner()) = Some(res);
            *busy.lock().unwrap_or_else(|e| e.into_inner()) = false;
        });
        if r.is_err() {
            *self.testing.lock().unwrap_or_else(|e| e.into_inner()) = false;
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
            ui.add(egui::Slider::new(&mut self.s.snr_db, 5.0..=40.0).text("SNR (dB)"));
            let busy = *self.testing.lock().unwrap_or_else(|e| e.into_inner());
            if ui.add_enabled(!busy, egui::Button::new(if busy { "Testing..." } else { "Test on generated signals" })).clicked() {
                self.start_test();
            }
        });
        if !self.note.is_empty() {
            ui.label(&self.note);
        }
        for (err, t) in &self.issues {
            let c = if *err { Color32::from_rgb(230, 80, 70) } else { Color32::from_rgb(230, 170, 40) };
            ui.label(RichText::new(format!("{} {t}", if *err { "Error:" } else { "Warning:" })).color(c));
        }
        if let Some(r) = self.test.lock().unwrap_or_else(|e| e.into_inner()).as_ref() {
            ui.label(format!("Test: {} of {} frames decoded, {} false frames.", r.matched, r.sent, r.false_frames));
            for l in r.lines.iter().take(TEST_FRAMES) {
                ui.monospace(l);
            }
        }
        ui.separator();
        egui::ScrollArea::vertical().id_salt("mb_text").show(ui, |ui| {
            if ui.add(egui::TextEdit::multiline(&mut self.s.text).code_editor().desired_width(f32::INFINITY).desired_rows(24)).changed() {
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
