// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `store_frequencies`: the frequency database window, as the C++
//! Frequencies panel (app/freqdb/freqdb_ui.cpp). The built-in table and the
//! user's entries, with a search, three filters, stars, import and export.
//!
//! The user's entries are in `frequencies.json` of the data folder (a
//! memory-bank file). The stars and the filters are saved with the app
//! settings. The list of matches is made again only when the search, a
//! filter or the data changes, so a large imported schedule costs nothing
//! while the window only shows.

use super::*;
use rusty_air_sdr_store::freqdb::{FreqEntry, FreqQuery};
use rusty_air_sdr_store::freqdb_user as user;
use std::collections::BTreeSet;

use super::freq_form::AddForm;

const FILE: &str = "frequencies.json";

/// What the app settings keep.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct Saved {
    pub(super) stars: BTreeSet<String>,
    mode: String,
    region: String,
    category: String,
    pub(super) stars_only: bool,
    pub(super) mine_only: bool,
}

pub(super) struct FrequenciesPanel {
    sh: Sh,
    /// The built-in entries, then the user's.
    pub(super) all: Vec<FreqEntry>,
    pub(super) n_builtin: usize,
    loaded: bool,
    pub(super) saved: Saved,
    pub(super) text: String,
    /// Indexes into `all` of the rows that match; `None`: make it again.
    rows: Option<Vec<usize>>,
    selected: Option<String>,
    pub(super) add: AddForm,
    pub(super) status: String,
    job: Option<Receiver<Result<String, String>>>,
}

impl FrequenciesPanel {
    pub(super) fn new(sh: Sh) -> Self {
        FrequenciesPanel {
            sh,
            all: Vec::new(),
            n_builtin: 0,
            loaded: false,
            saved: Saved::default(),
            text: String::new(),
            rows: None,
            selected: None,
            add: AddForm::default(),
            status: String::new(),
            job: None,
        }
    }

    fn path(&self) -> PathBuf {
        self.sh.borrow_mut().root().join(FILE)
    }

    /// Read the built-in table and the user's file, once.
    pub(super) fn load_data(&mut self) {
        if self.loaded {
            return;
        }
        self.loaded = true;
        self.all = freqdb::builtin().to_vec();
        self.n_builtin = self.all.len();
        if let Ok(text) = std::fs::read_to_string(self.path()) {
            let mut mine = Vec::new();
            for l in user::import_text(&text, &mut mine).log {
                log::warn!("{FILE}: {l}");
            }
            self.all.extend(mine);
        }
        self.rows = None;
    }

    pub(super) fn mine(&self) -> &[FreqEntry] {
        &self.all[self.n_builtin..]
    }

    fn save_mine(&mut self) {
        let json = user::export_json(self.mine());
        self.job = Some(write_later(self.path(), json.into_bytes()));
        self.rows = None;
    }

    /// The rows that match the search and the filters.
    pub(super) fn matches(&self) -> Vec<usize> {
        let q = FreqQuery {
            text: self.text.clone(),
            mode: self.saved.mode.clone(),
            region: self.saved.region.clone(),
            category: self.saved.category.clone(),
        };
        let mut v = freqdb::search(&self.all, &q);
        v.retain(|&i| {
            (!self.saved.mine_only || i >= self.n_builtin)
                && (!self.saved.stars_only || self.saved.stars.contains(&user::key(&self.all[i])))
        });
        v
    }

    fn selected_index(&self) -> Option<usize> {
        let k = self.selected.as_ref()?;
        self.all.iter().position(|e| &user::key(e) == k)
    }

    pub(super) fn toggle_star(&mut self, e: &FreqEntry) {
        let k = user::key(e);
        if !self.saved.stars.remove(&k) {
            self.saved.stars.insert(k);
        }
        if self.saved.stars_only {
            self.rows = None;
        }
    }

    /// Add an entry of the user. False when the frequency and mode exist.
    pub(super) fn add_entry(&mut self, e: FreqEntry) -> bool {
        self.load_data();
        if self.all.iter().any(|x| user::key(x) == user::key(&e)) {
            return false;
        }
        self.selected = Some(user::key(&e));
        self.all.push(e);
        self.save_mine();
        true
    }

    /// Remove an entry of the user (built-in entries stay).
    pub(super) fn delete(&mut self, key: &str) {
        let before = self.all.len();
        let mut i = 0;
        self.all.retain(|e| {
            i += 1;
            i <= self.n_builtin || user::key(e) != key
        });
        if self.all.len() != before {
            self.saved.stars.remove(key);
            self.selected = None;
            self.save_mine();
            self.status = "Entry deleted.".into();
        }
    }

    pub(super) fn import_text(&mut self, text: &str) {
        self.load_data();
        // the new entries go behind the built-in ones and the user's
        let rep = user::import_text(text, &mut self.all);
        for l in &rep.log {
            log::info!("frequencies import: {l}");
        }
        self.status = if rep.loaded == 0 && rep.skipped == 0 {
            "Nothing to import in this file.".into()
        } else {
            format!(
                "Imported {} entries, {} skipped (duplicates or lines without a frequency).",
                rep.loaded, rep.skipped
            )
        };
        if rep.loaded > 0 {
            self.save_mine();
        }
    }

    fn import_file(&mut self) {
        let Some(path) = crate::filedlg::FileDialog::new()
            .set_title("Import frequencies")
            .add_filter("Frequency lists", &["json", "csv", "txt"])
            .pick_file()
        else {
            return;
        };
        match std::fs::read(&path) {
            Ok(b) => self.import_text(&String::from_utf8_lossy(&b)),
            Err(e) => self.status = format!("cannot read {}: {e}", path.display()),
        }
    }

    fn export(&mut self, name: &str, text: String) {
        if let Some(path) = crate::filedlg::FileDialog::new()
            .set_title("Export frequencies")
            .set_file_name(name)
            .save_file()
        {
            self.job = Some(write_later(path, text.into_bytes()));
        }
    }

    fn filter_combo(
        ui: &mut Ui,
        id: &str,
        all: &str,
        cur: &mut String,
        values: &[String],
        mode_names: bool,
    ) -> bool {
        let name = |v: &str| {
            if mode_names {
                rusty_air_sdr_modes::registry::lookup(v).map_or(v.to_string(), |d| d.info.name.to_string())
            } else {
                v.to_string()
            }
        };
        let before = cur.clone();
        egui::ComboBox::from_id_salt(id)
            .selected_text(if cur.is_empty() {
                all.to_string()
            } else {
                name(cur)
            })
            .width(110.0)
            .show_ui(ui, |ui| {
                ui.selectable_value(cur, String::new(), all);
                for v in values {
                    ui.selectable_value(cur, v.clone(), name(v));
                }
            });
        *cur != before
    }

    fn filters_ui(&mut self, ui: &mut Ui) {
        let mut changed = false;
        ui.horizontal_wrapped(|ui| {
            changed |= ui
                .add(
                    egui::TextEdit::singleline(&mut self.text)
                        .hint_text("Search name, notes, mode, frequency (162.4)")
                        .desired_width(250.0),
                )
                .changed();
            changed |= Self::filter_combo(
                ui,
                "freq-mode",
                "All modes",
                &mut self.saved.mode,
                &freqdb::distinct(&self.all, 0),
                true,
            );
            changed |= Self::filter_combo(
                ui,
                "freq-region",
                "All regions",
                &mut self.saved.region,
                &freqdb::distinct(&self.all, 1),
                false,
            );
            changed |= Self::filter_combo(
                ui,
                "freq-cat",
                "All categories",
                &mut self.saved.category,
                &freqdb::distinct(&self.all, 2),
                false,
            );
            changed |= ui
                .checkbox(&mut self.saved.stars_only, "Stars only")
                .changed();
            changed |= ui
                .checkbox(&mut self.saved.mine_only, "Mine")
                .on_hover_text("Only the entries that you added or imported")
                .changed();
        });
        if changed {
            self.rows = None;
        }
    }

    fn table_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        if self.rows.is_none() {
            self.rows = Some(self.matches());
        }
        let rows = self.rows.clone().unwrap_or_default();
        if rows.is_empty() {
            ui.weak("Nothing matches. Clear the search or the filters.");
        }
        let (mut star, mut delete) = (None, None);
        let height = ui.text_style_height(&egui::TextStyle::Monospace) + 2.0;
        egui::ScrollArea::both()
            .id_salt("store-freq-rows")
            .max_height(320.0)
            .auto_shrink([false, true])
            .show_rows(ui, height, rows.len(), |ui, range| {
                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                for &i in &rows[range] {
                    let e = &self.all[i];
                    let k = user::key(e);
                    let line = format!(
                        "{} {:>14}  {:<10} {}  [{}{}{}]",
                        if self.saved.stars.contains(&k) {
                            "*"
                        } else {
                            " "
                        },
                        memory::freq_mhz_text(e.hz),
                        e.mode,
                        e.name,
                        e.region,
                        if e.category.is_empty() {
                            String::new()
                        } else {
                            format!(" {}", e.category)
                        },
                        if i >= self.n_builtin { " mine" } else { "" }
                    );
                    let r = ui.selectable_label(
                        self.selected.as_deref() == Some(k.as_str()),
                        egui::RichText::new(line).monospace(),
                    );
                    let r = if e.notes.is_empty() {
                        r
                    } else {
                        r.on_hover_text(&e.notes)
                    };
                    if r.clicked() {
                        self.selected = Some(k.clone());
                    }
                    if r.double_clicked() {
                        tune_to(cx, e.hz as f64, &e.mode);
                        self.status =
                            format!("Tuned: {}  {} MHz", e.name, memory::freq_mhz_text(e.hz));
                    }
                    r.context_menu(|ui| {
                        if ui.button("Tune").clicked() {
                            tune_to(cx, e.hz as f64, &e.mode);
                            ui.close();
                        }
                        if ui.button("Frequency only").clicked() {
                            tune_to(cx, e.hz as f64, "");
                            ui.close();
                        }
                        if ui.button("Star").clicked() {
                            star = Some(i);
                            ui.close();
                        }
                        if i >= self.n_builtin && ui.button("Delete").clicked() {
                            delete = Some(k.clone());
                            ui.close();
                        }
                    });
                }
            });
        if let Some(i) = star {
            let e = self.all[i].clone();
            self.toggle_star(&e);
        }
        if let Some(k) = delete {
            self.delete(&k);
        }
    }

    fn actions_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let sel = self.selected_index().map(|i| (i, self.all[i].clone()));
        ui.horizontal_wrapped(|ui| {
            let on = sel.is_some();
            let (i, e) = sel.clone().unwrap_or_default();
            if ui.add_enabled(on, egui::Button::new("Tune")).on_hover_text("Tune to the frequency and change to the mode of the entry").clicked() {
                tune_to(cx, e.hz as f64, &e.mode);
                self.status = if mode_known(&e.mode) || e.mode == user::GENERAL {
                    format!("Tuned: {}  {} MHz", e.name, memory::freq_mhz_text(e.hz))
                } else {
                    format!("Tuned to the frequency only: the mode {} is not in this build.", e.mode)
                };
            }
            if ui.add_enabled(on, egui::Button::new("Frequency only")).clicked() {
                tune_to(cx, e.hz as f64, "");
            }
            if ui.add_enabled(on, egui::Button::new("Add to Memory")).clicked() {
                let mode = if e.mode == user::GENERAL { String::new() } else { e.mode.clone() };
                cx.add_memory(NewMemory { freq_hz: e.hz as f64, mode, name: e.name.clone(), group: e.region.clone(), bandwidth_hz: e.bw_hz, toggle: false });
                self.status = "Added to Memory.".into();
            }
            if ui.add_enabled(on, egui::Button::new(if self.saved.stars.contains(&user::key(&e)) { "Remove the star" } else { "Star" })).clicked() {
                self.toggle_star(&e);
            }
            if on && i >= self.n_builtin && ui.button("Delete").clicked() {
                self.delete(&user::key(&e));
            }
            ui.separator();
            if ui.button("Add entry…").clicked() {
                self.add = AddForm { open: true, mode: cx.mode.as_str().to_string(), ..AddForm::default() };
                if let Some((_, e)) = &sel {
                    (self.add.mhz, self.add.mode) = (memory::freq_mhz_text(e.hz), e.mode.clone());
                }
            }
            if ui.button("Import…").on_hover_text("Reads a CSV or JSON file written by Export or by the Memory window, a plain list of 'frequency,name' lines (MHz), or a broadcast schedule (EiBi). Entries on a frequency and mode that exist already are skipped.").clicked() {
                self.import_file();
            }
            let mine = self.all.len() > self.n_builtin;
            if ui.add_enabled(mine, egui::Button::new("Export CSV…")).on_hover_text("Exports your own entries (not the built-in ones)").on_disabled_hover_text("You have no own entries yet").clicked() {
                let text = user::export_csv(self.mine());
                self.export("rustyairsdr-frequencies.csv", text);
            }
            if ui.add_enabled(mine, egui::Button::new("Export JSON…")).on_hover_text("Exports your own entries (not the built-in ones)").on_disabled_hover_text("You have no own entries yet").clicked() {
                let text = user::export_json(self.mine());
                self.export("rustyairsdr-frequencies.json", text);
            }
            if ui.button("Export results CSV…").on_hover_text("Saves the rows now in the table (built-in and yours) as a CSV file. Import and the Memory window read it back.").clicked() {
                let rows: Vec<FreqEntry> = self.rows.iter().flatten().map(|&i| self.all[i].clone()).collect();
                if rows.is_empty() {
                    self.status = "Nothing to export: no row matches the search.".into();
                } else {
                    self.export("rustyairsdr-search-results.csv", user::export_csv(&rows));
                }
            }
        });
        if let Some((_, e)) = &sel {
            let bw = if e.bw_hz >= 1e6 {
                format!("{:.3} MHz wide", e.bw_hz / 1e6)
            } else if e.bw_hz > 0.0 {
                format!("{} kHz wide", e.bw_hz / 1e3)
            } else {
                String::new()
            };
            let parts: Vec<&str> = [bw.as_str(), e.notes.as_str(), e.source.as_str()]
                .into_iter()
                .filter(|s| !s.is_empty())
                .collect();
            if !parts.is_empty() {
                ui.add(egui::Label::new(egui::RichText::new(parts.join("  |  ")).weak()).wrap());
            }
        }
    }
}

impl Panel for FrequenciesPanel {
    fn id(&self) -> &'static str {
        "store_frequencies"
    }
    fn title(&self) -> &str {
        "Frequencies"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(r) = poll(&mut self.job) {
            match r {
                Ok(m) if m.contains(FILE) => {}
                Ok(m) => self.status = m,
                Err(e) => self.status = e,
            }
        }
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        self.load_data();
        ui.set_min_width(560.0);
        self.filters_ui(ui);
        self.table_ui(ui, cx);
        self.actions_ui(ui, cx);
        self.add_form_ui(ui);
        ui.horizontal(|ui| {
            ui.weak(format!(
                "{} built in, {} yours, {} shown",
                self.n_builtin,
                self.all.len() - self.n_builtin,
                self.rows.as_ref().map_or(0, Vec::len)
            ));
            if !self.status.is_empty() {
                ui.label(&self.status);
            }
        });
    }

    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }

    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str(saved) {
            self.saved = s;
            self.rows = None;
        }
    }
}
