// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `store` (onair-store); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! History, Sessions, Memories, Band plans, Presets, Backup and Data packs.
//! The data folder is `onair_store::default_root()`. Nothing touches the
//! disk before a panel is used or the engine starts (the store opens then).
//! Long work (queries, exports, backups, file saves) runs on threads; the
//! results come back through channels that `tick` / `ui` read.

use super::{EngineHost, NewMemory, Panel, PanelCtx, PanelGroup, Slot};
use egui::Ui;
use onair_engine::Command;
use onair_store::bandplan::{self, Registry};
use onair_store::export::{self, Format};
use onair_store::listfmt::{self, ImportPreview, ListFormat, MergeRule};
use onair_store::memory::{self, DupPolicy, Memory, MemoryBank, MemoryQuery, MemorySort};
use onair_store::preset::{self, PValue, Preset};
use onair_store::{HistoryStore, Page, Query, Record, Retention, StoreConfig, backup, freqdb, packs, util};
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};
use std::time::{Duration, Instant};

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    let sh: Rc<RefCell<Shared>> = Rc::default();
    vec![
        Box::new(HistoryPanel::new(sh.clone())),
        Box::new(SessionsPanel::new(sh.clone())),
        Box::new(MemoriesPanel::new(sh.clone())),
        Box::new(BandPlansPanel::new(sh.clone())),
        Box::new(PresetsPanel::new(sh.clone())),
        Box::new(BackupPanel::new(sh.clone())),
        Box::new(PacksPanel::new(sh)),
    ]
}

// ---------------------------------------------------------------- shared

/// The store settings, saved with the History panel.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
struct StoreSettings {
    keep_history: bool,
    max_days: u32,
    max_gb: f64,
}

impl Default for StoreSettings {
    fn default() -> Self {
        let r = Retention::default();
        StoreSettings { keep_history: true, max_days: r.max_days, max_gb: r.max_bytes as f64 / (1u64 << 30) as f64 }
    }
}

impl StoreSettings {
    fn retention(&self) -> Retention {
        Retention { max_days: self.max_days, max_bytes: (self.max_gb.clamp(0.0, 1e4) * (1u64 << 30) as f64) as u64 }
    }
}

#[derive(Default)]
struct Shared {
    root: Option<PathBuf>,
    store: Option<Arc<HistoryStore>>,
    open_error: String,
    settings: StoreSettings,
    /// Set by the Sessions panel: the History panel shows this session.
    show_session: Option<u64>,
}

impl Shared {
    fn root(&mut self) -> PathBuf {
        self.root.get_or_insert_with(onair_store::default_root).clone()
    }

    /// Open the store once (on the first use).
    fn store(&mut self) -> Option<Arc<HistoryStore>> {
        if self.store.is_none() && self.open_error.is_empty() {
            let mut cfg = StoreConfig::new(&self.root());
            cfg.retention = self.settings.retention();
            match HistoryStore::open(cfg) {
                Ok(s) => {
                    s.set_logging(self.settings.keep_history);
                    self.store = Some(Arc::new(s));
                }
                Err(e) => self.open_error = format!("cannot open the data folder: {e}"),
            }
        }
        self.store.clone()
    }
}

type Sh = Rc<RefCell<Shared>>;

/// Write a file on a thread; the result comes back on the receiver.
fn write_later(path: PathBuf, data: Vec<u8>) -> Receiver<Result<String, String>> {
    let (tx, rx) = channel();
    std::thread::spawn(move || {
        let r = util::write_atomic(&path, &data)
            .map(|_| format!("saved {}", path.display()))
            .map_err(|e| format!("cannot write {}: {e}", path.display()));
        let _ = tx.send(r);
    });
    rx
}

fn poll<T>(rx: &mut Option<Receiver<T>>) -> Option<T> {
    let r = rx.as_ref()?.try_recv();
    match r {
        Ok(v) => {
            *rx = None;
            Some(v)
        }
        Err(std::sync::mpsc::TryRecvError::Empty) => None,
        Err(_) => {
            *rx = None;
            None
        }
    }
}

fn freq_text(hz: f64) -> String {
    crate::format::format_freq(hz)
}

fn time_text(ms: i64) -> String {
    let s = util::iso_utc(ms);
    s.replace('T', " ").trim_end_matches('Z').to_string()
}

/// Tune to a frequency (centre there, offset 0) and, when known, the mode.
fn tune_to(cx: &mut PanelCtx<'_>, hz: f64, mode: &str) {
    if !hz.is_finite() || hz <= 0.0 {
        return;
    }
    if !mode.is_empty()
        && let Some(def) = onair_modes::registry::lookup(mode)
        && def.info.id != cx.mode
    {
        cx.set_mode(def.info.id);
    }
    cx.tune(Some(hz), Some(0.0));
}

fn mode_known(mode: &str) -> bool {
    mode.is_empty() || onair_modes::registry::lookup(mode).is_some()
}

// ---------------------------------------------------------------- History

/// The engine tap of the store: it forwards the decodes and the state
/// changes to the store's feed (a copy into a bounded queue; never blocks).
struct StoreTap(onair_store::StoreFeed);

impl onair_engine::Tap for StoreTap {
    fn name(&self) -> &str {
        "store"
    }
    fn wants(&self) -> onair_engine::TapMask {
        onair_engine::TapMask::DECODES | onair_engine::TapMask::STATE
    }
    fn event(&mut self, ev: &onair_engine::TapEvent<'_>, _ctx: &mut onair_engine::TapCtx) {
        use onair_engine::TapEvent;
        match ev {
            TapEvent::Decode(d) => self.0.decode(d),
            TapEvent::Tuned(t) => self.0.tuned(t.mode.as_str(), t.center + t.offset),
            TapEvent::Started => self.0.started(),
            TapEvent::Stopped | TapEvent::EndOfInput => self.0.stopped(),
            _ => {}
        }
    }
}

struct HistoryPanel {
    sh: Sh,
    q: Query,
    hours: u32,
    page: Option<Page>,
    pending: Option<Box<dyn FnMut() -> Option<Page>>>,
    last_gen: u64,
    last_query: Option<Instant>,
    selected: Option<usize>,
    export_fmt: Format,
    export_job: Option<Receiver<Result<String, String>>>,
    status: String,
    confirm_clear: bool,
}

impl HistoryPanel {
    fn new(sh: Sh) -> Self {
        HistoryPanel {
            sh,
            q: Query { limit: 1000, ..Default::default() },
            hours: 0,
            page: None,
            pending: None,
            last_gen: u64::MAX,
            last_query: None,
            selected: None,
            export_fmt: Format::Csv,
            export_job: None,
            status: String::new(),
            confirm_clear: false,
        }
    }

    fn query(&self) -> Query {
        let mut q = self.q.clone();
        if self.hours > 0 {
            q.since = util::now_ms() - self.hours as i64 * 3_600_000;
        }
        q
    }

    fn run_query(&mut self, store: &HistoryStore) {
        let rx = store.query_async(self.query());
        self.pending = Some(Box::new(move || rx.try_recv().ok()));
        self.last_gen = store.generation();
        self.last_query = Some(Instant::now());
    }

    fn export(&mut self, store: &HistoryStore, station: onair_core::Station) {
        let f = self.export_fmt;
        let name = export::safe_file_name("onair-history", &util::stamp(util::now_ms()), f);
        let Some(path) =
            rfd::FileDialog::new().set_title("Export the history").set_file_name(&name).add_filter(f.name(), &[f.ext()]).save_file()
        else {
            return;
        };
        let mut q = self.query();
        q.limit = 1_000_000;
        q.offset = 0;
        let dir = store.history_dir();
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let page = onair_store::history::query(&dir, &q);
            let r = export::export_records(&page.records, f, Some(&station), "OnAir history").and_then(|text| {
                util::write_atomic(&path, text.as_bytes())
                    .map(|_| format!("{} decodes written to {}", page.records.len(), path.display()))
                    .map_err(|e| e.to_string())
            });
            let _ = tx.send(r);
        });
        self.export_job = Some(rx);
        self.status = "exporting...".into();
    }
}

impl Panel for HistoryPanel {
    fn id(&self) -> &'static str {
        "store_history"
    }
    fn title(&self) -> &str {
        "History"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        let store = self.sh.borrow_mut().store();
        if let Some(s) = store {
            engine.add_tap(Box::new(StoreTap(s.feed())));
        }
    }

    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(r) = poll(&mut self.export_job) {
            self.status = r.unwrap_or_else(|e| e);
        }
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let store = self.sh.borrow_mut().store();
        let Some(store) = store else {
            ui.label(self.sh.borrow().open_error.clone());
            return;
        };
        if let Some(id) = self.sh.borrow_mut().show_session.take() {
            self.q.session = id;
            self.last_gen = u64::MAX;
        }
        if let Some(f) = self.pending.as_mut()
            && let Some(p) = f()
        {
            self.page = Some(p);
            self.pending = None;
            self.selected = None;
        }
        let mut changed = false;
        ui.horizontal(|ui| {
            changed |= ui.add(egui::TextEdit::singleline(&mut self.q.text).hint_text("search words").desired_width(160.0)).changed();
            changed |= ui.add(egui::TextEdit::singleline(&mut self.q.mode).hint_text("mode id").desired_width(70.0)).changed();
            egui::ComboBox::from_id_salt("store-hist-hours")
                .selected_text(match self.hours {
                    0 => "all time".to_string(),
                    h => format!("last {h} h"),
                })
                .show_ui(ui, |ui| {
                    for h in [0u32, 1, 6, 24, 168] {
                        let label = if h == 0 { "all time".to_string() } else { format!("last {h} h") };
                        changed |= ui.selectable_value(&mut self.hours, h, label).changed();
                    }
                });
            changed |= ui.checkbox(&mut self.q.pos_only, "with position").changed();
            if self.q.session != 0 {
                ui.label(format!("session {}", self.q.session));
                if ui.small_button("x").clicked() {
                    self.q.session = 0;
                    changed = true;
                }
            }
        });
        // a new query when the filter or the data changed (at most each second)
        let due = self.last_query.is_none_or(|t| t.elapsed() > Duration::from_secs(1));
        if self.pending.is_none() && (changed || (store.generation() != self.last_gen && due)) {
            self.run_query(&store);
        }
        if let Some(p) = &self.page {
            ui.label(format!(
                "{} matches{}{}",
                p.total,
                if p.total > p.records.len() { format!(", newest {} shown", p.records.len()) } else { String::new() },
                if p.damaged > 0 { format!(", {} damaged lines skipped", p.damaged) } else { String::new() }
            ));
        }
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt("store-hist-fmt").selected_text(self.export_fmt.name()).show_ui(ui, |ui| {
                for f in Format::ALL {
                    ui.selectable_value(&mut self.export_fmt, f, f.name());
                }
            });
            if ui.button("Export...").clicked() && self.export_job.is_none() {
                self.export(&store, cx.station.clone());
            }
            ui.label(&self.status);
        });
        ui.separator();
        let rows: Vec<Record> = self.page.as_ref().map(|p| p.records.clone()).unwrap_or_default();
        let h = ui.text_style_height(&egui::TextStyle::Body) + 4.0;
        egui::ScrollArea::vertical().id_salt("store-hist-rows").max_height(320.0).show_rows(ui, h, rows.len(), |ui, range| {
            for i in range {
                let r = &rows[i];
                let text = format!("{}  {:<8} {:>14}  {}", time_text(r.t), r.mode, r.hz.map(freq_text).unwrap_or_default(), r.s);
                ui.selectable_value(&mut self.selected, Some(i), egui::RichText::new(text).monospace());
            }
        });
        if let Some(r) = self.selected.and_then(|i| rows.get(i)) {
            ui.separator();
            ui.label(egui::RichText::new(&r.s).strong());
            egui::Grid::new("store-hist-detail").striped(true).show(ui, |ui| {
                for (k, v) in &r.f {
                    ui.label(k);
                    ui.label(v);
                    ui.end_row();
                }
                if let Some((lat, lon)) = r.pos {
                    ui.label("position");
                    ui.label(format!("{lat:.5}, {lon:.5}"));
                    ui.end_row();
                }
            });
            if let Some(hz) = r.hz
                && ui.button(format!("Tune to {}", freq_text(hz))).clicked()
            {
                tune_to(cx, hz, &r.mode);
            }
        }
        ui.separator();
        ui.collapsing("Storage", |ui| {
            let st = store.stats();
            ui.label(format!("{} decodes, {:.1} MB in {}", st.records, st.bytes as f64 / 1e6, store.history_dir().display()));
            if st.dropped > 0 || st.write_errors > 0 {
                ui.colored_label(
                    egui::Color32::YELLOW,
                    format!("dropped {} (queue full), write errors {} {}", st.dropped, st.write_errors, store.last_error()),
                );
            }
            let mut sh = self.sh.borrow_mut();
            let s = &mut sh.settings;
            if ui.checkbox(&mut s.keep_history, "Keep history (decodes and sessions)").changed() {
                store.set_logging(s.keep_history);
            }
            let mut ret = false;
            ui.horizontal(|ui| {
                ui.label("Keep days (0: no limit)");
                ret |= ui.add(egui::DragValue::new(&mut s.max_days).range(0..=36500)).changed();
                ui.label("Size cap GB (0: none)");
                ret |= ui.add(egui::DragValue::new(&mut s.max_gb).range(0.0..=10000.0).speed(0.1)).changed();
            });
            if ret {
                store.set_retention(s.retention());
            }
            if !self.confirm_clear {
                if ui.button("Delete all history...").clicked() {
                    self.confirm_clear = true;
                }
            } else {
                ui.horizontal(|ui| {
                    ui.label("Delete every decode and session?");
                    if ui.button("Delete").clicked() {
                        store.clear_all();
                        self.confirm_clear = false;
                    }
                    if ui.button("Cancel").clicked() {
                        self.confirm_clear = false;
                    }
                });
            }
        });
    }

    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.sh.borrow().settings).ok()
    }

    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<StoreSettings>(saved) {
            self.sh.borrow_mut().settings = s;
        }
    }
}

// ---------------------------------------------------------------- Sessions

struct SessionsPanel {
    sh: Sh,
    selected: Option<u64>,
    note: String,
    with_decodes: bool,
}

impl SessionsPanel {
    fn new(sh: Sh) -> Self {
        SessionsPanel { sh, selected: None, note: String::new(), with_decodes: true }
    }
}

impl Panel for SessionsPanel {
    fn id(&self) -> &'static str {
        "store_sessions"
    }
    fn title(&self) -> &str {
        "Sessions"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let store = self.sh.borrow_mut().store();
        let Some(store) = store else {
            ui.label(self.sh.borrow().open_error.clone());
            return;
        };
        let list = store.sessions();
        let now = util::now_ms();
        ui.label(format!("{} sessions (one per start or change of mode)", list.len()));
        egui::ScrollArea::vertical().id_salt("store-sess-rows").max_height(300.0).show(ui, |ui| {
            for s in list.iter() {
                let text = format!(
                    "{} {}  {:<8} {:>14}  {:>6} s  {} decodes{}{}",
                    if s.starred { "*" } else { " " },
                    time_text(s.start),
                    s.mode,
                    freq_text(s.hz),
                    s.duration_ms(now) / 1000,
                    s.decodes,
                    if s.active() { "  (running)" } else { "" },
                    if s.note.is_empty() { String::new() } else { format!("  - {}", s.note) }
                );
                if ui.selectable_value(&mut self.selected, Some(s.id), egui::RichText::new(text).monospace()).clicked() {
                    self.note = s.note.clone();
                }
            }
        });
        let Some(s) = self.selected.and_then(|id| list.iter().find(|s| s.id == id)) else {
            return;
        };
        ui.separator();
        ui.horizontal(|ui| {
            ui.label("Note");
            if ui.add(egui::TextEdit::singleline(&mut self.note).desired_width(240.0)).lost_focus() {
                store.edit_session(s.id, Some(self.note.clone()), None);
            }
            if ui.button(if s.starred { "Unstar" } else { "Star" }).clicked() {
                store.edit_session(s.id, None, Some(!s.starred));
            }
        });
        ui.horizontal(|ui| {
            if ui.button("Show its decodes").clicked() {
                self.sh.borrow_mut().show_session = Some(s.id);
            }
            if s.hz > 0.0 && ui.button("Tune there").clicked() {
                tune_to(cx, s.hz, &s.mode);
            }
            ui.checkbox(&mut self.with_decodes, "with its decodes");
            if !s.active() && ui.button("Delete").clicked() {
                store.delete_sessions(vec![s.id], self.with_decodes);
                self.selected = None;
            }
        });
    }
}

// ---------------------------------------------------------------- Memories

struct MemoriesPanel {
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
    status: String,
    job: Option<Receiver<Result<String, String>>>,
    dirty: bool,
}

impl MemoriesPanel {
    fn new(sh: Sh) -> Self {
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
        }
    }

    fn path(&self, name: &str) -> PathBuf {
        self.sh.borrow_mut().root().join(name)
    }

    fn bank(&mut self) -> &mut MemoryBank {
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

    fn save(&mut self) {
        self.dirty = false;
        let Some(b) = &self.bank else { return };
        self.lists.sync(b);
        let json = b.to_json();
        let lists = self.lists.to_json();
        let (p1, p2) = (self.path("memories.json"), self.path("memory-lists.json"));
        self.job = Some(write_later(p1, json.into_bytes()));
        let _ = write_later(p2, lists.into_bytes());
    }

    /// Keep the frequencies that other panels asked for (Save in the Sweep).
    fn take_new(&mut self, list: &[NewMemory]) {
        let (mut added, mut dup) = (0, 0);
        for n in list {
            let m = Memory {
                name: n.name.clone(),
                freq_hz: n.freq_hz.round().max(0.0) as u64,
                mode: n.mode.clone(),
                group: n.group.clone(),
                bandwidth_hz: n.bandwidth_hz,
                family: -1,
                std_mode: -1,
                ..Memory::default()
            };
            match self.bank().add(m, DupPolicy::Skip, 0).0 {
                memory::MemoryAdd::Added => added += 1,
                _ => dup += 1,
            }
        }
        if added > 0 {
            self.save();
        }
        self.status = format!("{added} added to the memories, {dup} already there or the list is full");
    }

    fn import(&mut self) {
        let Some(path) =
            rfd::FileDialog::new().set_title("Import memories").add_filter("Frequency lists", &["json", "csv", "xml", "txt"]).pick_file()
        else {
            return;
        };
        match std::fs::read(&path) {
            Ok(b) => {
                let text = String::from_utf8_lossy(&b).into_owned();
                let group = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
                let p = listfmt::preview_import(self.bank(), &text, ListFormat::Unknown, &group);
                self.status = match &p.rep.error {
                    Some(e) => e.clone(),
                    None => format!("{}: {} new, {} already there", p.format.name(), p.fresh, p.duplicates),
                };
                self.preview = Some(p);
            }
            Err(e) => self.status = format!("cannot read {}: {e}", path.display()),
        }
    }

    fn export(&mut self) {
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
        "Memories"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if !cx.new_memories.is_empty() {
            self.take_new(cx.new_memories);
        }
        if let Some(r) = poll(&mut self.job) {
            match r {
                Ok(m) if m.contains("memories.json") => {}
                Ok(m) => self.status = m,
                Err(e) => self.status = e,
            }
        }
        if self.undo.as_ref().is_some_and(|u| u.2.elapsed() > Duration::from_secs(20)) {
            self.undo = None;
        }
    }

    fn slot_ui(&mut self, slot: Slot, ui: &mut Ui, cx: &mut PanelCtx<'_>) -> bool {
        if slot != Slot::KnownFrequencies {
            return false;
        }
        // the built-in table and the user's memories of this mode
        let mode = cx.mode.as_str();
        let mut known: Vec<(u64, String)> = freqdb::builtin()
            .iter()
            .filter(|e| e.mode == mode)
            .map(|e| (e.hz, format!("{} MHz  {}", memory::freq_mhz_text(e.hz), e.name)))
            .collect();
        known.extend(
            self.bank()
                .all()
                .iter()
                .filter(|m| m.mode == mode)
                .map(|m| (m.freq_hz, format!("{} MHz  {} *", memory::freq_mhz_text(m.freq_hz), m.name))),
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
        let here = cx.center + cx.offset;
        ui.horizontal(|ui| {
            ui.add(egui::TextEdit::singleline(&mut self.name).hint_text("name").desired_width(140.0));
            if ui.button(format!("Store {} {}", cx.mode, freq_text(here))).clicked() && here > 0.0 {
                let name = if self.name.trim().is_empty() {
                    format!("{} {}", cx.mode, memory::freq_mhz_text(here.round() as u64))
                } else {
                    self.name.trim().to_string()
                };
                let m = Memory::new(&name, here.round() as u64, cx.mode.as_str());
                let (what, _) = self.bank().add(m, DupPolicy::Update, 0);
                self.status = match what {
                    memory::MemoryAdd::Added => format!("stored {name}"),
                    memory::MemoryAdd::Duplicate => "updated the memory of this frequency and mode".into(),
                    memory::MemoryAdd::Full => "the bank is full".into(),
                };
                self.name.clear();
                self.dirty = true;
            }
        });
        ui.horizontal(|ui| {
            ui.add(egui::TextEdit::singleline(&mut self.q.text).hint_text("find (name, tag, MHz)").desired_width(160.0));
            ui.checkbox(&mut self.q.favourites_only, "favourites");
            egui::ComboBox::from_id_salt("store-mem-sort").selected_text(format!("{:?}", self.sort)).show_ui(ui, |ui| {
                for s in
                    [MemorySort::Manual, MemorySort::Name, MemorySort::Frequency, MemorySort::LastUsed, MemorySort::Group, MemorySort::Mode]
                {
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
        egui::ScrollArea::vertical().id_salt("store-mem-rows").max_height(280.0).show(ui, |ui| {
            for m in &rows {
                let text = format!(
                    "{} {:>13}  {:<8} {}{}",
                    if m.favourite { "*" } else { " " },
                    memory::freq_mhz_text(m.freq_hz) + " MHz",
                    m.mode,
                    m.name,
                    if m.group.is_empty() { String::new() } else { format!("  [{}]", m.group) }
                );
                let r = ui.selectable_value(&mut self.selected, Some(m.id), egui::RichText::new(text).monospace());
                if r.double_clicked() {
                    tune_to(cx, m.freq_hz as f64, &m.mode);
                    self.bank().touch(m.id, 0);
                    self.dirty = true;
                }
            }
        });
        if let Some(m) = self.selected.and_then(|id| self.bank.as_ref().and_then(|b| b.find(id)).cloned()) {
            ui.horizontal(|ui| {
                if ui.button("Recall").clicked() {
                    if mode_known(&m.mode) {
                        tune_to(cx, m.freq_hz as f64, &m.mode);
                    } else {
                        self.status = format!("this mode is not in this build of OnAir: {}", m.mode);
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
                if ui.button(if m.favourite { "Unfavourite" } else { "Favourite" }).clicked() {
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
                egui::ComboBox::from_id_salt("store-mem-builtin").selected_text(names[self.builtin_list.min(names.len() - 1)]).show_ui(
                    ui,
                    |ui| {
                        for (i, n) in names.iter().enumerate() {
                            ui.selectable_value(&mut self.builtin_list, i, *n);
                        }
                    },
                );
                ui.add(egui::TextEdit::singleline(&mut self.region).hint_text("region (EU, US...)").desired_width(80.0));
                if ui.button("Add built-in list").clicked() {
                    let l = &freqdb::BUILTIN_LISTS[self.builtin_list.min(freqdb::BUILTIN_LISTS.len() - 1)];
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
            egui::ComboBox::from_id_salt("store-mem-fmt").selected_text(self.export_fmt.name()).show_ui(ui, |ui| {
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
                ui.label(format!("Import: {} rows ({} new, {} already in the bank)", p.rows.len(), p.fresh, p.duplicates));
                egui::ScrollArea::vertical().id_salt("store-mem-prev").max_height(140.0).show(ui, |ui| {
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
            self.status = format!("{} added, {} merged, {} left out", r.added, r.merged, r.left);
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

// ---------------------------------------------------------------- Band plans

struct BandPlansPanel {
    sh: Sh,
    reg: Option<Registry>,
    plan: String,
    status: String,
}

impl BandPlansPanel {
    fn new(sh: Sh) -> Self {
        BandPlansPanel { sh, reg: None, plan: String::new(), status: String::new() }
    }
}

impl Panel for BandPlansPanel {
    fn id(&self) -> &'static str {
        "store_bandplans"
    }
    fn title(&self) -> &str {
        "Band plans"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        if self.reg.is_none() {
            let dir = self.sh.borrow_mut().root().join("bandplans");
            let r = Registry::with_user_dir(&dir);
            if self.plan.is_empty() {
                let loc = std::env::var("LC_ALL").or_else(|_| std::env::var("LANG")).unwrap_or_default();
                self.plan = r.default_for("", &loc).unwrap_or_else(|| "eu".into());
            }
            if !r.log.is_empty() {
                self.status = r.log.join("; ");
            }
            self.reg = Some(r);
        }
        let reg = self.reg.as_ref().expect("loaded above");
        let here = cx.center + cx.offset;
        let mut tune: Option<f64> = None;
        ui.horizontal(|ui| {
            let cur = reg.find(&self.plan).map(|p| p.name.clone()).unwrap_or_else(|| "(choose)".into());
            egui::ComboBox::from_id_salt("store-bp-plan").selected_text(cur).show_ui(ui, |ui| {
                for p in reg.plans() {
                    ui.selectable_value(&mut self.plan, p.id.clone(), format!("{} {}", p.name, if p.builtin { "" } else { "(yours)" }));
                }
            });
        });
        let Some(plan) = reg.find(&self.plan).cloned() else {
            return;
        };
        if !plan.note.is_empty() {
            ui.label(&plan.note);
        }
        if !plan.verified {
            ui.colored_label(egui::Color32::YELLOW, "Some channel numbers or limits of this plan are not checked.");
        }
        let at: Vec<String> = plan
            .bands_at(here)
            .iter()
            .map(|b| match b.channel_at(here, None) {
                Some(c) => format!("{} channel {}", b.name, if c.label.is_empty() { freq_text(c.centre_hz) } else { c.label }),
                None => b.name.clone(),
            })
            .collect();
        ui.label(format!("{}: {}", freq_text(here), if at.is_empty() { "in no band of this plan".into() } else { at.join(", ") }));
        egui::ScrollArea::vertical().id_salt("store-bp-bands").max_height(360.0).show(ui, |ui| {
            for (i, b) in plan.bands.iter().enumerate() {
                let head = format!("{}  {} - {}  ({})", b.name, freq_text(b.start_hz), freq_text(b.end_hz), b.service);
                egui::CollapsingHeader::new(head).id_salt(("store-bp-band", i)).show(ui, |ui| {
                    if !b.modes.is_empty() {
                        ui.label(format!("Modes: {}", b.modes.join(", ")));
                    }
                    if !b.note.is_empty() {
                        ui.label(&b.note);
                    }
                    let ch = b.list(2000);
                    if ch.is_empty() {
                        if ui.small_button("Tune to the middle").clicked() {
                            tune = Some((b.start_hz + b.end_hz) / 2.0);
                        }
                    } else {
                        ui.horizontal_wrapped(|ui| {
                            for c in &ch {
                                let label = if c.label.is_empty() { freq_text(c.centre_hz) } else { c.label.clone() };
                                if ui.small_button(label).on_hover_text(freq_text(c.centre_hz)).clicked() {
                                    tune = Some(c.centre_hz);
                                }
                            }
                        });
                    }
                });
            }
        });
        if let Some(hz) = tune {
            cx.tune(Some(hz), Some(0.0));
        }
        ui.horizontal(|ui| {
            if ui.button("Import a plan (CSV / JSON)...").clicked()
                && let Some(path) = rfd::FileDialog::new().add_filter("Band plan", &["csv", "json"]).pick_file()
            {
                let text = std::fs::read(&path).map(|b| String::from_utf8_lossy(&b).into_owned());
                let r = self.reg.as_mut().expect("loaded above");
                self.status = match text.map_err(|e| e.to_string()).and_then(|t| r.import_text(&t)) {
                    Ok((id, replaced)) => {
                        self.plan = id.clone();
                        format!("{} {id}", if replaced { "replaced" } else { "imported" })
                    }
                    Err(e) => e,
                };
            }
            if !plan.builtin && ui.button("Delete this plan").clicked() {
                let r = self.reg.as_mut().expect("loaded above");
                self.status = r.remove(&plan.id).map(|_| "deleted".to_string()).unwrap_or_else(|e| e);
            }
            if ui.button("Export...").clicked()
                && let Some(path) = rfd::FileDialog::new()
                    .set_file_name(format!("{}.csv", bandplan::slug(&plan.name)))
                    .add_filter("CSV", &["csv"])
                    .add_filter("JSON", &["json"])
                    .save_file()
            {
                let json = path.extension().is_some_and(|e| e == "json");
                let text = if json { bandplan::to_json(&plan) } else { bandplan::to_csv(&plan) };
                let _ = write_later(path, text.into_bytes());
            }
        });
        ui.label(&self.status);
    }

    fn save(&self) -> Option<String> {
        Some(self.plan.clone())
    }

    fn load(&mut self, saved: &str) {
        self.plan = saved.chars().take(80).collect();
    }
}

// ---------------------------------------------------------------- Presets

struct PresetsPanel {
    sh: Sh,
    store: Option<preset::Store>,
    name: String,
    status: String,
}

impl PresetsPanel {
    fn new(sh: Sh) -> Self {
        PresetsPanel { sh, store: None, name: String::new(), status: String::new() }
    }

    fn path(&self) -> PathBuf {
        self.sh.borrow_mut().root().join("presets.json")
    }

    fn persist(&mut self) {
        if let Some(s) = &self.store {
            let _ = write_later(self.path(), s.to_text().into_bytes());
        }
    }

    /// Apply what this program can: the frequency, the gain.
    fn apply(&mut self, p: &Preset, cx: &mut PanelCtx<'_>) {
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
        let rest = r.apply.len().saturating_sub(done.len());
        self.status = format!(
            "{}: set {}{}{}",
            p.name,
            if done.is_empty() { "nothing".into() } else { done.join(", ") },
            if rest > 0 { format!("; {rest} settings this program does not take yet") } else { String::new() },
            if r.notes.is_empty() { String::new() } else { format!("; {}", r.notes.join("; ")) }
        );
    }
}

impl PresetsPanel {
    fn load_store(&mut self) {
        if self.store.is_none() {
            let (s, notes) = preset::Store::load(&self.path()).unwrap_or_else(|e| (preset::Store::default(), e));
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
        let list: Vec<Preset> = self.store.as_ref().expect("loaded above").for_mode(&mode).into_iter().cloned().collect();
        let mut apply = None;
        ui.horizontal_wrapped(|ui| {
            if ui.button("Presets").on_hover_text("Save, import and manage the presets").clicked() {
                cx.open_panel("store_presets");
            }
            for p in list.iter().take(8) {
                if ui.small_button(&p.name).on_hover_text("Apply this preset").clicked() {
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
        let list: Vec<Preset> = self.store.as_ref().expect("loaded above").for_mode(&mode).into_iter().cloned().collect();
        let mut apply = None;
        let mut remove = None;
        let mut export_p = None;
        egui::Grid::new("store-presets").striped(true).show(ui, |ui| {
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
            ui.add(egui::TextEdit::singleline(&mut self.name).hint_text("name").desired_width(140.0));
            if ui.button("Save the current frequency as a preset").clicked() {
                let mut p = Preset {
                    version: preset::SCHEMA_VERSION,
                    name: if self.name.trim().is_empty() { "Preset".into() } else { self.name.trim().into() },
                    mode: mode.clone(),
                    ..Default::default()
                };
                let mhz = (cx.center + cx.offset) / 1e6;
                if preset::validate("freqMhz", &PValue::Num(mhz)).is_ok() {
                    p.values.insert("freqMhz".into(), PValue::Num(mhz));
                }
                if let Some(s) = self.store.as_mut() {
                    s.add(p);
                }
                self.name.clear();
                self.persist();
            }
            if ui.button("Import...").clicked()
                && let Some(path) = rfd::FileDialog::new().add_filter("OnAir preset", &["onairpreset", "json"]).pick_file()
            {
                let r = std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|t| preset::import_text(&t));
                match r {
                    Ok((p, notes)) => {
                        if let Some(s) = self.store.as_mut() {
                            s.add(p);
                        }
                        self.status = if notes.is_empty() { "imported".into() } else { notes };
                        self.persist();
                    }
                    Err(e) => self.status = e,
                }
            }
        });
        ui.label(&self.status);
    }
}

// ---------------------------------------------------------------- Backup

struct BackupPanel {
    sh: Sh,
    ticked: Vec<bool>,
    job: Option<Receiver<Result<String, String>>>,
    restore: Option<(Vec<backup::Entry>, backup::Manifest)>,
    replace: bool,
    status: String,
}

impl BackupPanel {
    fn new(sh: Sh) -> Self {
        BackupPanel { sh, ticked: vec![true; backup::CATALOG.len()], job: None, restore: None, replace: false, status: String::new() }
    }
}

impl Panel for BackupPanel {
    fn id(&self) -> &'static str {
        "store_backup"
    }
    fn title(&self) -> &str {
        "Backup and restore"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(r) = poll(&mut self.job) {
            self.status = r.unwrap_or_else(|e| e);
        }
    }

    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let root = self.sh.borrow_mut().root();
        ui.label(format!("Data folder: {}", root.display()));
        for (i, item) in backup::CATALOG.iter().enumerate() {
            ui.checkbox(&mut self.ticked[i], item.label);
        }
        let ids: Vec<&'static str> = backup::CATALOG.iter().zip(&self.ticked).filter(|(_, t)| **t).map(|(d, _)| d.id).collect();
        ui.horizontal(|ui| {
            if ui.button("Make a backup...").clicked()
                && self.job.is_none()
                && let Some(path) = rfd::FileDialog::new()
                    .set_file_name(format!("onair-{}{}", util::stamp(util::now_ms()), backup::EXT))
                    .add_filter("OnAir backup", &["onairbackup"])
                    .save_file()
            {
                let (tx, rx) = channel();
                let root = root.clone();
                let ids = ids.clone();
                std::thread::spawn(move || {
                    let r = backup::create(&root, &ids, env!("CARGO_PKG_VERSION"), util::now_ms()).and_then(|(bytes, m)| {
                        util::write_atomic(&path, &bytes)
                            .map(|_| format!("{} files saved in {}", m.files.len(), path.display()))
                            .map_err(|e| e.to_string())
                    });
                    let _ = tx.send(r);
                });
                self.job = Some(rx);
                self.status = "making the backup...".into();
            }
            if ui.button("Open a backup...").clicked()
                && let Some(path) = rfd::FileDialog::new().add_filter("OnAir backup", &["onairbackup", "zip"]).pick_file()
            {
                match std::fs::read(&path).map_err(|e| e.to_string()).and_then(|b| backup::open(&b, env!("CARGO_PKG_VERSION"))) {
                    Ok((entries, man, warn)) => {
                        self.status = warn.unwrap_or_else(|| format!("backup of {} with {} files", man.created, man.files.len()));
                        self.restore = Some((entries, man));
                    }
                    Err(e) => self.status = e,
                }
            }
        });
        let mut done = false;
        if let Some((entries, man)) = &self.restore {
            ui.group(|ui| {
                for (id, files, bytes) in &man.items {
                    ui.label(format!("{id}: {files} files, {bytes} bytes"));
                }
                ui.checkbox(&mut self.replace, "Replace my files (else only add the missing ones)");
                if ui.button("Restore the ticked items").clicked() {
                    let ids: std::collections::BTreeSet<String> = ids.iter().map(|s| s.to_string()).collect();
                    let existing = backup::list_data(&root).into_iter().collect();
                    let mode = if self.replace { backup::Mode::Replace } else { backup::Mode::Merge };
                    let plan = backup::plan_restore(man, &ids, mode, &existing);
                    let rep = backup::extract_to(&root, entries, &plan, false);
                    self.status = format!(
                        "{} files written, {} kept{}. Restart OnAir to read them.",
                        rep.written,
                        rep.skipped,
                        if rep.errors.is_empty() { String::new() } else { format!("; errors: {}", rep.errors.join("; ")) }
                    );
                    done = true;
                }
            });
        }
        if done {
            self.restore = None;
        }
        ui.label(&self.status);
    }
}

// ---------------------------------------------------------------- Data packs

struct PacksPanel {
    sh: Sh,
    mgr: Option<packs::PackManager>,
    allow_network: bool,
    status: String,
}

impl PacksPanel {
    fn new(sh: Sh) -> Self {
        PacksPanel { sh, mgr: None, allow_network: false, status: String::new() }
    }
}

impl Panel for PacksPanel {
    fn id(&self) -> &'static str {
        "store_packs"
    }
    fn title(&self) -> &str {
        "Data packs"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Data
    }

    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let root = self.sh.borrow_mut().root();
        let mgr = self.mgr.get_or_insert_with(|| packs::PackManager::new(&root, &onair_store::default_cache(&root)));
        ui.label("Packs are files for use without the internet. Nothing is fetched until you press Get.");
        if ui
            .checkbox(&mut self.allow_network, "Allow data pack downloads (this build has no HTTPS fetcher yet: only file:// packs work)")
            .changed()
        {
            mgr.set_allow_network(self.allow_network);
        }
        let state = mgr.state();
        if state == packs::State::Fetching {
            let (b, t, f, nf) = mgr.progress();
            ui.label(format!("{}: {f}/{nf} files, {} of {} kB", mgr.active(), b / 1024, t / 1024));
            if ui.button("Cancel").clicked() {
                mgr.cancel();
            }
            ui.ctx().request_repaint_after(Duration::from_millis(250));
        } else if state == packs::State::Failed {
            ui.colored_label(egui::Color32::YELLOW, mgr.error());
        }
        let cat: Vec<packs::Pack> = mgr.catalog().to_vec();
        let mut start = None;
        egui::ScrollArea::vertical().id_salt("store-packs").max_height(320.0).show(ui, |ui| {
            egui::Grid::new("store-packs-grid").striped(true).show(ui, |ui| {
                for p in &cat {
                    ui.label(&p.title).on_hover_text(format!("{}\nLicence: {}\nCredit: {}", p.source, p.licence, p.attribution));
                    ui.label(format!("{} kB", p.est_bytes / 1024));
                    match mgr.installed(&p.id) {
                        Some(i) => {
                            ui.label(format!("installed, {} files", i.files));
                            if ui.small_button("Check").clicked() {
                                let v = mgr.verify(&p.id);
                                self.status = format!("{}: {} checked, {} changed, {} missing", p.id, v.checked, v.bad, v.missing);
                            }
                            if ui.small_button("Delete").clicked() {
                                mgr.remove(&p.id);
                            }
                        }
                        None => {
                            ui.label("");
                            if ui.small_button("Get").clicked() {
                                start = Some(p.id.clone());
                            }
                            ui.label("");
                        }
                    }
                    ui.end_row();
                }
            });
        });
        if let Some(id) = start {
            self.status = match mgr.start(&id) {
                Ok(()) => format!("getting {id}"),
                Err(e) => e,
            };
        }
        if ui.button("Add packs from a catalog file (TSV)...").clicked()
            && let Some(path) = rfd::FileDialog::new().add_filter("Pack catalog", &["tsv", "txt"]).pick_file()
        {
            let text = std::fs::read_to_string(&path).unwrap_or_default();
            let (extra, errs) = packs::parse_catalog_tsv(&text);
            let mut c = mgr.catalog().to_vec();
            c.extend(extra);
            mgr.set_catalog(c);
            self.status = if errs.is_empty() { "catalog added".into() } else { errs.join("; ") };
        }
        ui.label(&self.status);
    }

    fn save(&self) -> Option<String> {
        Some(self.allow_network.to_string())
    }

    fn load(&mut self, saved: &str) {
        self.allow_network = saved.trim() == "true";
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panels_are_cheap_and_well_named() {
        let p = panels();
        assert_eq!(p.len(), 7);
        for x in &p {
            assert!(x.id().starts_with("store_"));
            assert_eq!(x.group(), PanelGroup::Data);
        }
        // nothing opened the data folder
        let h = HistoryPanel::new(Rc::default());
        assert!(h.sh.borrow().store.is_none() && h.sh.borrow().root.is_none());
    }

    #[test]
    fn settings_round_trip() {
        let h = HistoryPanel::new(Rc::default());
        h.sh.borrow_mut().settings.max_days = 7;
        let s = h.save().unwrap();
        let mut h2 = HistoryPanel::new(Rc::default());
        h2.load(&s);
        assert_eq!(h2.sh.borrow().settings.max_days, 7);
        h2.load("garbage");
        assert_eq!(h2.sh.borrow().settings.retention().max_days, 7);
    }
}
