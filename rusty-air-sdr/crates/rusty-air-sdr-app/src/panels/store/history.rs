// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `store_history` and `store_sessions`: the decode history and the sessions.

use super::*;

/// The engine tap of the store: it forwards the decodes and the state
/// changes to the store's feed (a copy into a bounded queue; never blocks).
pub(super) struct StoreTap(rusty_air_sdr_store::StoreFeed);

impl rusty_air_sdr_engine::Tap for StoreTap {
    fn name(&self) -> &str {
        "store"
    }
    fn wants(&self) -> rusty_air_sdr_engine::TapMask {
        rusty_air_sdr_engine::TapMask::DECODES | rusty_air_sdr_engine::TapMask::STATE
    }
    fn event(&mut self, ev: &rusty_air_sdr_engine::TapEvent<'_>, _ctx: &mut rusty_air_sdr_engine::TapCtx) {
        use rusty_air_sdr_engine::TapEvent;
        match ev {
            TapEvent::Decode(d) => self.0.decode(d),
            TapEvent::Tuned(t) => self.0.tuned(t.mode.as_str(), t.center + t.offset),
            TapEvent::Started => self.0.started(),
            TapEvent::Stopped | TapEvent::EndOfInput => self.0.stopped(),
            _ => {}
        }
    }
}

pub(super) struct HistoryPanel {
    pub(super) sh: Sh,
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
    pub(super) fn new(sh: Sh) -> Self {
        HistoryPanel {
            sh,
            q: Query {
                limit: 1000,
                ..Default::default()
            },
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

    pub(super) fn query(&self) -> Query {
        let mut q = self.q.clone();
        if self.hours > 0 {
            q.since = util::now_ms() - self.hours as i64 * 3_600_000;
        }
        q
    }

    pub(super) fn run_query(&mut self, store: &HistoryStore) {
        let rx = store.query_async(self.query());
        self.pending = Some(Box::new(move || rx.try_recv().ok()));
        self.last_gen = store.generation();
        self.last_query = Some(Instant::now());
    }

    pub(super) fn export(&mut self, store: &HistoryStore, station: rusty_air_sdr_core::Station) {
        let f = self.export_fmt;
        let name = export::safe_file_name("rusty-air-sdr-history", &util::stamp(util::now_ms()), f);
        let Some(path) = crate::filedlg::FileDialog::new()
            .set_title("Export the history")
            .set_file_name(&name)
            .add_filter(f.name(), &[f.ext()])
            .save_file()
        else {
            return;
        };
        let mut q = self.query();
        q.limit = 1_000_000;
        q.offset = 0;
        let dir = store.history_dir();
        let (tx, rx) = channel();
        crate::panels::spawn_job(move || {
            let page = rusty_air_sdr_store::history::query(&dir, &q);
            let r = export::export_records(&page.records, f, Some(&station), "RustyAirSDR history")
                .and_then(|text| {
                    util::write_atomic(&path, text.as_bytes())
                        .map(|_| {
                            format!(
                                "{} decodes written to {}",
                                page.records.len(),
                                path.display()
                            )
                        })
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
            changed |= ui
                .add(
                    egui::TextEdit::singleline(&mut self.q.text)
                        .hint_text("search words")
                        .desired_width(160.0),
                )
                .changed();
            changed |= ui
                .add(
                    egui::TextEdit::singleline(&mut self.q.mode)
                        .hint_text("mode id")
                        .desired_width(70.0),
                )
                .changed();
            egui::ComboBox::from_id_salt("store-hist-hours")
                .selected_text(match self.hours {
                    0 => "all time".to_string(),
                    h => format!("last {h} h"),
                })
                .show_ui(ui, |ui| {
                    for h in [0u32, 1, 6, 24, 168] {
                        let label = if h == 0 {
                            "all time".to_string()
                        } else {
                            format!("last {h} h")
                        };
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
        let due = self
            .last_query
            .is_none_or(|t| t.elapsed() > Duration::from_secs(1));
        if self.pending.is_none() && (changed || (store.generation() != self.last_gen && due)) {
            self.run_query(&store);
        }
        if let Some(p) = &self.page {
            ui.label(format!(
                "{} matches{}{}",
                p.total,
                if p.total > p.records.len() {
                    format!(", newest {} shown", p.records.len())
                } else {
                    String::new()
                },
                if p.damaged > 0 {
                    format!(", {} damaged lines skipped", p.damaged)
                } else {
                    String::new()
                }
            ));
        }
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt("store-hist-fmt")
                .selected_text(self.export_fmt.name())
                .show_ui(ui, |ui| {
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
        let rows: Vec<Record> = self
            .page
            .as_ref()
            .map(|p| p.records.clone())
            .unwrap_or_default();
        let h = ui.text_style_height(&egui::TextStyle::Body) + 4.0;
        egui::ScrollArea::vertical()
            .id_salt("store-hist-rows")
            .max_height(320.0)
            .show_rows(ui, h, rows.len(), |ui, range| {
                for i in range {
                    let r = &rows[i];
                    let text = format!(
                        "{}  {:<8} {:>14}  {}",
                        time_text(r.t),
                        r.mode,
                        r.hz.map(freq_text).unwrap_or_default(),
                        r.s
                    );
                    ui.selectable_value(
                        &mut self.selected,
                        Some(i),
                        egui::RichText::new(text).monospace(),
                    );
                }
            });
        if let Some(r) = self.selected.and_then(|i| rows.get(i)) {
            ui.separator();
            ui.label(egui::RichText::new(&r.s).strong());
            egui::Grid::new("store-hist-detail")
                .striped(true)
                .show(ui, |ui| {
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
            ui.label(format!(
                "{} decodes, {:.1} MB in {}",
                st.records,
                st.bytes as f64 / 1e6,
                store.history_dir().display()
            ));
            if st.dropped > 0 || st.write_errors > 0 {
                ui.colored_label(
                    egui::Color32::YELLOW,
                    format!(
                        "dropped {} (queue full), write errors {} {}",
                        st.dropped,
                        st.write_errors,
                        store.last_error()
                    ),
                );
            }
            let mut sh = self.sh.borrow_mut();
            let s = &mut sh.settings;
            if ui
                .checkbox(&mut s.keep_history, "Keep history (decodes and sessions)")
                .changed()
            {
                store.set_logging(s.keep_history);
            }
            let mut ret = false;
            ui.horizontal(|ui| {
                ui.label("Keep days (0: no limit)");
                ret |= ui
                    .add(egui::DragValue::new(&mut s.max_days).range(0..=36500))
                    .changed();
                ui.label("Size cap GB (0: none)");
                ret |= ui
                    .add(
                        egui::DragValue::new(&mut s.max_gb)
                            .range(0.0..=10000.0)
                            .speed(0.1),
                    )
                    .changed();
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

pub(super) struct SessionsPanel {
    sh: Sh,
    selected: Option<u64>,
    note: String,
    with_decodes: bool,
}

impl SessionsPanel {
    pub(super) fn new(sh: Sh) -> Self {
        SessionsPanel {
            sh,
            selected: None,
            note: String::new(),
            with_decodes: true,
        }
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
        ui.label(format!(
            "{} sessions (one per start or change of mode)",
            list.len()
        ));
        egui::ScrollArea::vertical()
            .id_salt("store-sess-rows")
            .max_height(300.0)
            .show(ui, |ui| {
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
                        if s.note.is_empty() {
                            String::new()
                        } else {
                            format!("  - {}", s.note)
                        }
                    );
                    if ui
                        .selectable_value(
                            &mut self.selected,
                            Some(s.id),
                            egui::RichText::new(text).monospace(),
                        )
                        .clicked()
                    {
                        self.note = s.note.clone();
                    }
                }
            });
        let Some(s) = self
            .selected
            .and_then(|id| list.iter().find(|s| s.id == id))
        else {
            return;
        };
        ui.separator();
        ui.horizontal(|ui| {
            ui.label("Note");
            if ui
                .add(egui::TextEdit::singleline(&mut self.note).desired_width(240.0))
                .lost_focus()
            {
                store.edit_session(s.id, Some(self.note.clone()), None);
            }
            if ui
                .button(if s.starred { "Unstar" } else { "Star" })
                .clicked()
            {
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
