// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `store_memories`: the memory table, its lists, import and export.

use super::*;

pub(super) struct MemoriesPanel {
    sh: Sh,
    bank: Option<MemoryBank>,
    lists: listfmt::ListSet,
    q: MemoryQuery,
    sort: MemorySort,
    selected: Option<u64>,
    name: String,
    undo: Option<(Memory, usize, Instant)>,
    preview: Option<ImportPreview>,
    rule: MergeRule,
    export_fmt: ListFormat,
    builtin_list: usize,
    region: String,
    pub(super) status: String,
    job: Option<Receiver<Result<String, String>>>,
    dirty: bool,
    recent: recent::Recent,
}

impl MemoriesPanel {
    pub(super) fn new(sh: Sh) -> Self {
        MemoriesPanel {
            sh,
            bank: None,
            lists: Default::default(),
            q: MemoryQuery::default(),
            sort: MemorySort::Manual,
            selected: None,
            name: String::new(),
            undo: None,
            preview: None,
            rule: MergeRule::KeepExisting,
            export_fmt: ListFormat::OnAirJson,
            builtin_list: 0,
            region: String::new(),
            status: String::new(),
            job: None,
            dirty: false,
            recent: Default::default(),
        }
    }

    pub(super) fn path(&self, name: &str) -> PathBuf {
        self.sh.borrow_mut().root().join(name)
    }

    pub(super) fn bank(&mut self) -> &mut MemoryBank {
        if self.bank.is_none() {
            let mut b = MemoryBank::default();
            let rep = b.load(&self.path("memories.json"));
            if let Some(e) = &rep.error {
                self.status = format!("memories.json: {e}");
            }
            if let Ok(t) = std::fs::read_to_string(self.path("memory-lists.json")) {
                self.lists.from_json(&t);
            }
            self.lists.sync(&b);
            self.bank = Some(b);
        }
        self.bank.get_or_insert_with(MemoryBank::default)
    }

    pub(super) fn save(&mut self) {
        self.dirty = false;
        let Some(b) = &self.bank else { return };
        self.lists.sync(b);
        let json = b.to_json();
        let lists = self.lists.to_json();
        let (p1, p2) = (self.path("memories.json"), self.path("memory-lists.json"));
        self.job = Some(write_later(p1, json.into_bytes()));
        let _ = write_later(p2, lists.into_bytes());
    }

    pub(super) fn import(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .set_title("Import memories")
            .add_filter("Frequency lists", &["json", "csv", "xml", "txt"])
            .pick_file()
        else {
            return;
        };
        match std::fs::read(&path) {
            Ok(b) => {
                let text = String::from_utf8_lossy(&b).into_owned();
                let group = path
                    .file_stem()
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_default();
                let p = listfmt::preview_import(self.bank(), &text, ListFormat::Unknown, &group);
                self.status = match &p.rep.error {
                    Some(e) => e.clone(),
                    None => format!(
                        "{}: {} new, {} already there",
                        p.format.name(),
                        p.fresh,
                        p.duplicates
                    ),
                };
                self.preview = Some(p);
            }
            Err(e) => self.status = format!("cannot read {}: {e}", path.display()),
        }
    }

    pub(super) fn export(&mut self) {
        let f = self.export_fmt;
        let Some(path) = rfd::FileDialog::new()
            .set_title("Export memories")
            .set_file_name(format!("memories.{}", f.ext()))
            .add_filter(f.name(), &[f.ext()])
            .save_file()
        else {
            return;
        };
        let text = listfmt::write_list(self.bank().all(), f);
        self.job = Some(write_later(path, text.into_bytes()));
    }
}

impl Panel for MemoriesPanel {
    fn id(&self) -> &'static str {
        "store_memories"
    }
    fn title(&self) -> &str {
        "Memory"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if !cx.new_memories.is_empty() {
            self.take_new(cx.new_memories);
        }
        self.recent.note(
            cx.center + cx.offset,
            cx.mode.as_str(),
            cx.snapshot.running,
            Instant::now(),
        );
        cx.requests.starred = Some(self.starred(cx.center + cx.offset, cx.mode.as_str()));
        if let Some(r) = poll(&mut self.job) {
            match r {
                Ok(m) if m.contains("memories.json") => {}
                Ok(m) => self.status = m,
                Err(e) => self.status = e,
            }
        }
        if self
            .undo
            .as_ref()
            .is_some_and(|u| u.2.elapsed() > Duration::from_secs(20))
        {
            self.undo = None;
        }
    }

    fn slot_ui(&mut self, slot: Slot, ui: &mut Ui, cx: &mut PanelCtx<'_>) -> bool {
        if slot != Slot::KnownFrequencies {
            return false;
        }
        // the built-in table and the user's memories of this mode
        let mode = cx.mode.as_str();
        let starred: Vec<u64> = self
            .bank()
            .all()
            .iter()
            .filter(|m| m.mode == mode)
            .map(|m| m.freq_hz)
            .collect();
        // a built-in frequency that is also a memory shows once, with the star
        let mut known: Vec<(u64, String)> = onair_store::known::known_for_mode(mode)
            .into_iter()
            .map(|e| {
                (
                    e.hz,
                    format!(
                        "{} MHz  {}{}",
                        memory::freq_mhz_text(e.hz),
                        e.name,
                        if starred.contains(&e.hz) { " *" } else { "" }
                    ),
                )
            })
            .collect();
        let built_in: Vec<u64> = known.iter().map(|k| k.0).collect();
        known.extend(
            self.bank()
                .all()
                .iter()
                .filter(|m| m.mode == mode && !built_in.contains(&m.freq_hz))
                .map(|m| {
                    (
                        m.freq_hz,
                        format!("{} MHz  {} *", memory::freq_mhz_text(m.freq_hz), m.name),
                    )
                }),
        );
        let mut pick = None;
        egui::ComboBox::from_id_salt("side-known-freqs")
            .selected_text(format!("Known frequencies ({})", known.len()))
            .width(ui.available_width() - 8.0)
            .show_ui(ui, |ui| {
                if known.is_empty() {
                    ui.weak("None for this mode. Store one in Memories.");
                }
                for (hz, label) in &known {
                    if ui.selectable_label(false, label).clicked() {
                        pick = Some(*hz);
                    }
                }
            })
            .response
            .on_hover_text("Built-in frequencies of the mode, and your memories (*)");
        if let Some(hz) = pick {
            tune_to(cx, hz as f64, "");
        }
        true
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        self.bank();
        ui.set_min_width(520.0);
        if let Some((hz, mode)) = self.recent.ui(ui, cx) {
            let name = format!("{mode} {}", memory::freq_mhz_text(hz));
            self.bank()
                .add(Memory::new(&name, hz, &mode), DupPolicy::Update, 0);
            (self.status, self.dirty) = (format!("stored {name}"), true);
        }
        let here = cx.center + cx.offset;
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.name)
                    .hint_text("name")
                    .desired_width(140.0),
            );
            if ui
                .button(format!("Store {} {}", cx.mode, freq_text(here)))
                .clicked()
                && here > 0.0
            {
                let name = if self.name.trim().is_empty() {
                    format!("{} {}", cx.mode, memory::freq_mhz_text(here.round() as u64))
                } else {
                    self.name.trim().to_string()
                };
                let m = Memory::new(&name, here.round() as u64, cx.mode.as_str());
                let (what, _) = self.bank().add(m, DupPolicy::Update, 0);
                self.status = match what {
                    memory::MemoryAdd::Added => format!("stored {name}"),
                    memory::MemoryAdd::Duplicate => {
                        "updated the memory of this frequency and mode".into()
                    }
                    memory::MemoryAdd::Full => "the bank is full".into(),
                };
                self.name.clear();
                self.dirty = true;
            }
        });
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.q.text)
                    .hint_text("find (name, tag, MHz)")
                    .desired_width(160.0),
            );
            ui.checkbox(&mut self.q.favourites_only, "favourites");
            egui::ComboBox::from_id_salt("store-mem-sort")
                .selected_text(format!("{:?}", self.sort))
                .show_ui(ui, |ui| {
                    for s in [
                        MemorySort::Manual,
                        MemorySort::Name,
                        MemorySort::Frequency,
                        MemorySort::LastUsed,
                        MemorySort::Group,
                        MemorySort::Mode,
                    ] {
                        ui.selectable_value(&mut self.sort, s, format!("{s:?}"));
                    }
                });
        });
        let view = {
            let bank = self.bank.as_ref().expect("loaded above");
            let vis = self.lists.visible(bank, &self.q);
            let mut v = bank.view(&self.q, self.sort, false, true);
            v.retain(|i| vis.contains(i));
            v
        };
        let rows: Vec<Memory> = {
            let bank = self.bank.as_ref().expect("loaded above");
            view.iter().map(|&i| bank.all()[i].clone()).collect()
        };
        if rows.is_empty() {
            ui.weak(if self.bank().is_empty() {
                "No memories yet. Press the star beside the frequency to keep the tuned frequency and mode."
            } else {
                "No memory matches the search."
            });
        }
        egui::ScrollArea::both()
            .id_salt("store-mem-rows")
            .max_height(280.0)
            .show(ui, |ui| {
                // one line for each memory: a long name does not wrap into the next row
                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                for m in &rows {
                    let text = format!(
                        "{} {:>13}  {:<8} {}{}",
                        if m.favourite { "*" } else { " " },
                        memory::freq_mhz_text(m.freq_hz) + " MHz",
                        m.mode,
                        m.name,
                        if m.group.is_empty() {
                            String::new()
                        } else {
                            format!("  [{}]", m.group)
                        }
                    );
                    let r = ui.selectable_value(
                        &mut self.selected,
                        Some(m.id),
                        egui::RichText::new(text).monospace(),
                    );
                    if r.double_clicked() {
                        tune_to(cx, m.freq_hz as f64, &m.mode);
                        self.bank().touch(m.id, 0);
                        self.dirty = true;
                    }
                }
            });
        if let Some(m) = self
            .selected
            .and_then(|id| self.bank.as_ref().and_then(|b| b.find(id)).cloned())
        {
            ui.horizontal(|ui| {
                if ui.button("Recall").clicked() {
                    if mode_known(&m.mode) {
                        tune_to(cx, m.freq_hz as f64, &m.mode);
                    } else {
                        self.status =
                            format!("this mode is not in this build of OnAir: {}", m.mode);
                    }
                    if let Some(g) = m.has_gain.then_some(m.gain_db).filter(|g| *g != 0.0) {
                        cx.send(Command::SetGain(Some(g as f32)));
                    }
                    self.bank().touch(m.id, 0);
                    self.dirty = true;
                }
                if ui.button("Frequency only").clicked() {
                    cx.tune(Some(m.freq_hz as f64), Some(0.0));
                }
                if ui
                    .button(if m.favourite {
                        "Unfavourite"
                    } else {
                        "Favourite"
                    })
                    .clicked()
                {
                    let mut c = m.clone();
                    c.favourite = !c.favourite;
                    self.bank().update(m.id, c);
                    self.dirty = true;
                }
                if ui.button("Delete").clicked()
                    && let Some((mm, pos)) = self.bank().remove(m.id)
                {
                    self.undo = Some((mm, pos, Instant::now()));
                    self.selected = None;
                    self.dirty = true;
                }
            });
        }
        if let Some((m, pos, _)) = self.undo.clone()
            && ui.button(format!("Undo delete of {}", m.name)).clicked()
        {
            self.bank().restore(m, pos);
            self.undo = None;
            self.dirty = true;
        }
        ui.separator();
        ui.collapsing("Lists", |ui| {
            let lists: Vec<listfmt::ListInfo> = self.lists.lists().to_vec();
            for l in lists {
                let mut on = l.enabled;
                if ui.checkbox(&mut on, &l.name).changed() {
                    self.lists.set_enabled(&l.name, on);
                    self.dirty = true;
                }
            }
            ui.horizontal(|ui| {
                let names: Vec<&str> = freqdb::BUILTIN_LISTS.iter().map(|l| l.name).collect();
                egui::ComboBox::from_id_salt("store-mem-builtin")
                    .selected_text(names[self.builtin_list.min(names.len() - 1)])
                    .show_ui(ui, |ui| {
                        for (i, n) in names.iter().enumerate() {
                            ui.selectable_value(&mut self.builtin_list, i, *n);
                        }
                    });
                ui.add(
                    egui::TextEdit::singleline(&mut self.region)
                        .hint_text("region (EU, US...)")
                        .desired_width(80.0),
                );
                if ui.button("Add built-in list").clicked() {
                    let l = &freqdb::BUILTIN_LISTS
                        [self.builtin_list.min(freqdb::BUILTIN_LISTS.len() - 1)];
                    let v = freqdb::builtin_list(l.name, self.region.trim());
                    let n = v.len();
                    let mut added = 0;
                    for m in v {
                        if self.bank().add(m, DupPolicy::Skip, 0).0 == memory::MemoryAdd::Added {
                            added += 1;
                        }
                    }
                    self.status = format!("{}: {added} of {n} added", l.name);
                    self.dirty = true;
                }
            });
        });
        ui.horizontal(|ui| {
            if ui.button("Import...").clicked() {
                self.import();
            }
            egui::ComboBox::from_id_salt("store-mem-fmt")
                .selected_text(self.export_fmt.name())
                .show_ui(ui, |ui| {
                    for f in ListFormat::ALL {
                        ui.selectable_value(&mut self.export_fmt, f, f.name());
                    }
                });
            if ui.button("Export...").clicked() {
                self.export();
            }
        });
        let mut apply = false;
        let mut cancel = false;
        if let Some(p) = self.preview.as_mut() {
            ui.group(|ui| {
                ui.label(format!(
                    "Import: {} rows ({} new, {} already in the bank)",
                    p.rows.len(),
                    p.fresh,
                    p.duplicates
                ));
                egui::ScrollArea::vertical()
                    .id_salt("store-mem-prev")
                    .max_height(140.0)
                    .show(ui, |ui| {
                        for r in &mut p.rows {
                            let t = format!(
                                "{} MHz {} {}{}",
                                memory::freq_mhz_text(r.m.freq_hz),
                                r.m.mode,
                                r.m.name,
                                if r.duplicate { " (already there)" } else { "" }
                            );
                            ui.checkbox(&mut r.take, t);
                        }
                    });
                ui.horizontal(|ui| {
                    for (rule, label) in [
                        (MergeRule::KeepExisting, "Keep mine"),
                        (MergeRule::Replace, "Replace"),
                        (MergeRule::FillEmpty, "Fill empty"),
                        (MergeRule::KeepBoth, "Keep both"),
                    ] {
                        ui.selectable_value(&mut self.rule, rule, label);
                    }
                });
                ui.horizontal(|ui| {
                    apply = ui.button("Import").clicked();
                    cancel = ui.button("Cancel").clicked();
                });
            });
        }
        if apply && let Some(p) = self.preview.take() {
            let rule = self.rule;
            let r = listfmt::apply_import(self.bank(), &p, rule);
            self.status = format!(
                "{} added, {} merged, {} left out",
                r.added, r.merged, r.left
            );
            self.dirty = true;
        }
        if cancel {
            self.preview = None;
        }
        ui.label(&self.status);
        if self.dirty {
            self.save();
        }
    }
}
