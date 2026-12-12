// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `ham_log`: the logbook, its awards and statistics.

use super::hub::Hub;
use super::*;

mod log_tools;
use log_tools::label_or;

#[derive(Serialize, Deserialize, Default)]
#[serde(default)]
pub(super) struct LogSettings {
    path: String,
    my_grid: String,
    /// A country file (cty.dat) that replaces the built-in table; "" none.
    cty_path: String,
}

#[derive(PartialEq, Eq, Clone, Copy, Default)]
pub(super) enum LogTab {
    #[default]
    Log,
    Awards,
    Stats,
}

pub(super) struct LogPanel {
    s: LogSettings,
    book: Logbook,
    loaded: bool,
    load_job: Job<Result<Logbook, String>>,
    save_job: Job<Result<(), String>>,
    /// An export (ADIF, Cabrillo): its own job, so neither it nor the autosave loses its note.
    export_job: Job<Result<String, String>>,
    dirty: bool,
    status: String,
    tab: LogTab,
    query: String,
    hits: Vec<usize>,
    hits_for: String,
    entry: LogQso,
    award: Award,
    hub: Hub,
    /// The QSOs changed: give the other pages a copy.
    publish: bool,
    /// The country table of the loaded country file.
    cty: Option<Arc<DxccDb>>,
    cty_info: String,
    qsl_src: usize,
}

impl LogPanel {
    pub(super) fn new(hub: Hub) -> Self {
        LogPanel {
            hub,
            publish: true,
            cty: None,
            cty_info: String::new(),
            qsl_src: 0,
            s: LogSettings::default(),
            book: new_logbook(),
            loaded: false,
            load_job: Job::none(),
            save_job: Job::none(),
            export_job: Job::none(),
            dirty: false,
            status: String::new(),
            tab: LogTab::Log,
            query: String::new(),
            hits: Vec::new(),
            hits_for: "\u{0}".into(),
            entry: LogQso {
                rst_sent: "59".into(),
                rst_rcvd: "59".into(),
                ..Default::default()
            },
            award: Award::Dxcc,
        }
    }
}

impl LogPanel {
    pub(super) fn open(&mut self, path: String) {
        self.s.path = path.clone();
        self.load_job = Job::start(move || {
            let mut lb = new_logbook();
            lb.load(std::path::Path::new(&path))
                .map(|_| lb)
                .map_err(|e| e.to_string())
        });
        self.status = "Loading...".into();
    }

    pub(super) fn changed(&mut self) {
        self.dirty = true;
        self.publish = true;
        self.hits_for = "\u{0}".into();
    }

    pub(super) fn save_now(&mut self) {
        if self.s.path.is_empty() || self.save_job.running() {
            return;
        }
        let text = self.book.export_adif();
        let path = PathBuf::from(&self.s.path);
        self.save_job = Job::start(move || write_atomic(path, text));
        self.dirty = false;
    }

    pub(super) fn log_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        // quick entry
        ui.horizontal_wrapped(|ui| {
            ui.label("Call");
            let r = ui.add(egui::TextEdit::singleline(&mut self.entry.call).desired_width(90.0));
            let name_lbl = ui.label("Mode");
            ui.add(egui::TextEdit::singleline(&mut self.entry.mode).desired_width(50.0)).labelled_by(name_lbl.id);
            let name_lbl = ui.label("Sent");
            ui.add(egui::TextEdit::singleline(&mut self.entry.rst_sent).desired_width(40.0)).labelled_by(name_lbl.id);
            let name_lbl = ui.label("Rcvd");
            ui.add(egui::TextEdit::singleline(&mut self.entry.rst_rcvd).desired_width(40.0)).labelled_by(name_lbl.id);
            let name_lbl = ui.label("Grid");
            ui.add(egui::TextEdit::singleline(&mut self.entry.grid).desired_width(60.0)).labelled_by(name_lbl.id);
            let name_lbl = ui.label("Comment");
            ui.add(egui::TextEdit::singleline(&mut self.entry.comment).desired_width(120.0)).labelled_by(name_lbl.id);
            let freq = cx.center + cx.offset;
            let band = band_name_for(freq);
            ui.label(format!("{:.3} MHz {band}", freq / 1e6));
            let call = self.entry.call.trim().to_ascii_uppercase();
            let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            let log = ui.add_enabled(!call.is_empty(), egui::Button::new("Log")).on_disabled_hover_text("Type a callsign first");
            if (log.clicked() || enter) && !call.is_empty() {
                let mut q = self.entry.clone();
                q.call = call;
                q.freq_hz = freq;
                q.band = band.to_string();
                q.start_utc = now_utc();
                q.end_utc = q.start_utc;
                q.my_call = cx.station.callsign.clone();
                q.my_grid = self.s.my_grid.clone();
                if q.mode.is_empty() {
                    q.mode = cx.mode.as_str().to_ascii_uppercase();
                }
                self.book.add(q);
                self.entry.call.clear();
                self.entry.comment.clear();
                self.entry.grid.clear();
                self.changed();
            }
        });
        let call = self.entry.call.trim();
        if !call.is_empty() {
            let hit = DxccDb::builtin().lookup(call);
            let band = band_name_for(cx.center + cx.offset);
            let dupe = self.book.is_dupe(call, band, &self.entry.mode);
            ui.horizontal(|ui| {
                ui.label(format!(
                    "{}  CQ {}  ITU {}  {}",
                    hit.name(),
                    hit.cqz,
                    hit.ituz,
                    hit.cont
                ));
                if let Some(me) = cx.station.position {
                    let (km, br) = great_circle(me.0, me.1, hit.lat, hit.lon);
                    if hit.entity.is_some() {
                        ui.label(format!("{km:.0} km {br:.0}°"));
                    }
                }
                if dupe {
                    ui.colored_label(Color32::LIGHT_RED, "dupe");
                }
            });
        }
        ui.separator();
        ui.horizontal(|ui| {
            ui.label("Search");
            ui.add(
                egui::TextEdit::singleline(&mut self.query)
                    .hint_text("call, band:20m, mode:CW")
                    .desired_width(200.0),
            );
            if ui
                .add_enabled(
                    self.book.can_undo(),
                    egui::Button::new(label_or(self.book.undo_label(), "Undo")),
                )
                .clicked()
            {
                self.book.undo();
                self.changed();
            }
            if ui
                .add_enabled(
                    self.book.can_redo(),
                    egui::Button::new(label_or(self.book.redo_label(), "Redo")),
                )
                .clicked()
            {
                self.book.redo();
                self.changed();
            }
        });
        if self.hits_for != self.query {
            self.hits = if self.query.trim().is_empty() {
                (0..self.book.len()).rev().collect()
            } else {
                let mut h = self.book.search(&self.query);
                h.reverse();
                h
            };
            self.hits_for = self.query.clone();
        }
        let mut remove = None;
        let row_h = ui.text_style_height(&egui::TextStyle::Body) + 4.0;
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_rows(ui, row_h, self.hits.len(), |ui, range| {
                egui::Grid::new("ham_log_grid")
                    .striped(true)
                    .num_columns(8)
                    .show(ui, |ui| {
                        for &i in &self.hits[range] {
                            let Some(q) = self.book.qsos().get(i) else {
                                continue;
                            };
                            let (y, mo, d, h, mi, _) = rusty_air_sdr_ham::adif::civil(q.start_utc);
                            ui.label(format!("{y:04}-{mo:02}-{d:02} {h:02}:{mi:02}"));
                            ui.label(RichText::new(&q.call).strong());
                            ui.label(&q.band);
                            ui.label(&q.mode);
                            ui.label(format!("{} / {}", q.rst_sent, q.rst_rcvd));
                            ui.label(&q.country);
                            ui.label(&q.comment);
                            if ui.small_button("Delete").clicked() {
                                remove = Some(q.id);
                            }
                            ui.end_row();
                        }
                    });
            });
        if let Some(id) = remove {
            self.book.remove(id);
            self.changed();
        }
    }

    pub(super) fn awards_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            for a in Award::ALL {
                ui.selectable_value(&mut self.award, a, a.name());
            }
        });
        let t = award_table(self.book.qsos(), self.award, "", "");
        ui.label(format!(
            "Worked {} / confirmed {} of {}",
            t.worked, t.confirmed, t.total
        ));
        egui::ScrollArea::both()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                egui::Grid::new("ham_award_grid")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.label("");
                        ui.label("Any");
                        for b in &t.bands {
                            ui.label(b);
                        }
                        ui.end_row();
                        for r in &t.rows {
                            ui.label(if r.label.is_empty() { &r.key } else { &r.label });
                            ui.label(mark_text(r.any));
                            for b in &t.bands {
                                ui.label(mark_text(r.by_band.get(b).copied().unwrap_or_default()));
                            }
                            ui.end_row();
                        }
                    });
            });
    }

    pub(super) fn stats_ui(&mut self, ui: &mut Ui) {
        let s = log_stats(self.book.qsos(), &self.s.my_grid);
        egui::Grid::new("ham_stats").show(ui, |ui| {
            for (k, v) in [
                ("QSOs", s.qsos.to_string()),
                ("Calls", s.calls.to_string()),
                ("DXCC", s.dxcc.to_string()),
                ("Grids", s.grids.to_string()),
                ("Confirmed", s.confirmed.to_string()),
                (
                    "Best distance",
                    if s.best_km > 0.0 {
                        format!("{:.0} km ({})", s.best_km, s.best_call)
                    } else {
                        "-".into()
                    },
                ),
            ] {
                ui.label(k);
                ui.label(v);
                ui.end_row();
            }
        });
        ui.separator();
        ui.columns(3, |c| {
            for (ui, (title, m)) in c.iter_mut().zip([
                ("Bands", &s.per_band),
                ("Modes", &s.per_mode),
                ("Continents", &s.per_cont),
            ]) {
                ui.label(RichText::new(title).strong());
                for (k, v) in m {
                    ui.label(format!("{k}: {v}"));
                }
            }
        });
    }
}

impl Panel for LogPanel {
    fn id(&self) -> &'static str {
        "ham_log"
    }
    fn title(&self) -> &str {
        "Logbook"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn section_ui(&mut self, section: &str, ui: &mut Ui, _cx: &mut PanelCtx<'_>) -> bool {
        if section != "awards" {
            return false;
        }
        self.awards_ui(ui);
        true
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if !self.loaded && !self.s.path.is_empty() && !self.load_job.running() {
            self.loaded = true;
            let p = self.s.path.clone();
            self.open(p);
        }
        if let Some(r) = self.load_job.poll() {
            match r {
                Ok(mut lb) => {
                    lb.enrich = self.enricher();
                    self.book = lb;
                    self.publish = true;
                    self.status = format!("{} QSOs", self.book.len());
                    self.hits_for = "\u{0}".into();
                }
                Err(e) => self.status = format!("Cannot open the log: {e}"),
            }
        }
        if let Some(Err(e)) = self.save_job.poll() {
            self.status = format!("Cannot save the log: {e}");
            self.dirty = true;
        }
        if let Some(r) = self.export_job.poll() {
            self.status = r.unwrap_or_else(|e| format!("Cannot export: {e}"));
        }
        self.take_inbox();
        if self.dirty && !self.load_job.running() {
            self.save_now();
        }
        if self.publish {
            self.publish = false;
            self.hub.borrow_mut().publish(self.book.qsos(), !self.s.path.is_empty());
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal_wrapped(|ui| {
            ui.label("Log file");
            ui.label(if self.s.path.is_empty() {
                "(none: the log is not saved)"
            } else {
                &self.s.path
            });
            if ui.button("Open...").clicked()
                && let Some(p) = pick_file("Open log", &["adi", "adif"])
            {
                self.loaded = true;
                self.open(p.to_string_lossy().into_owned());
            }
            if ui.button("New...").clicked()
                && let Some(p) = save_file("New log", "rusty-air-sdr-log.adi")
            {
                self.loaded = true;
                self.book = new_logbook();
                self.book.enrich = self.enricher();
                self.s.path = p.to_string_lossy().into_owned();
                self.changed();
            }
            if ui.button("Import ADIF...").clicked()
                && let Some(p) = pick_file("Import ADIF", &["adi", "adif"])
            {
                match std::fs::read(&p) {
                    Ok(b) => {
                        let r = self.book.import_adif(&String::from_utf8_lossy(&b), true);
                        self.status = format!("{r:?}");
                        self.changed();
                    }
                    Err(e) => self.status = e.to_string(),
                }
            }
            if ui.button("Export ADIF...").clicked()
                && let Some(p) = save_file("Export ADIF", "rusty-air-sdr-export.adi")
            {
                let text = self.book.export_some(&self.hits);
                self.export_job = Job::start(move || saved(p, text));
            }
            let name_lbl = ui.label("My grid");
            ui.add(egui::TextEdit::singleline(&mut self.s.my_grid).desired_width(60.0)).labelled_by(name_lbl.id);
        });
        self.tools_ui(ui);
        if !self.status.is_empty() {
            ui.label(&self.status);
        }
        ui.horizontal(|ui| {
            ui.selectable_value(
                &mut self.tab,
                LogTab::Log,
                format!("Log ({})", self.book.len()),
            );
            ui.selectable_value(&mut self.tab, LogTab::Awards, "Awards");
            ui.selectable_value(&mut self.tab, LogTab::Stats, "Statistics");
        });
        ui.separator();
        match self.tab {
            LogTab::Log => self.log_ui(ui, cx),
            LogTab::Awards => self.awards_ui(ui),
            LogTab::Stats => self.stats_ui(ui),
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
        self.loaded = false;
        self.load_cty();
    }
}
