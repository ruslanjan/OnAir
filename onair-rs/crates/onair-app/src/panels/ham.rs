// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `ham` (onair-ham); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! Logbook, spots, APRS board, antenna designer, repeaters, Winlink and
//! EchoLink. File and network work runs on worker threads; the panels only
//! poll for results. Network use is off until the user turns it on.

use super::{Panel, PanelCtx, PanelGroup};
use egui::{Color32, RichText, Ui};
use onair_ham::adif::LogQso;
use onair_ham::antd::templates::{TEMPLATES, build_template, template_params};
use onair_ham::antd::{Ground, GroundType, figures, pattern, solve, sweep, vswr};
use onair_ham::aprs_board::AprsBoard;
use onair_ham::band::{band_name_for, from_maidenhead, great_circle};
use onair_ham::cluster::{ClusterClient, ClusterEvent};
use onair_ham::dxcc::DxccDb;
use onair_ham::echolink::client::{Client, ClientConfig, directory_list};
use onair_ham::echolink::proto::{DIRECTORY_PORT, Station as ElStation, search_stations};
use onair_ham::echolink::session::QsoState;
use onair_ham::keyer::{KeyerCfg, KeyerMode, keyer_audio, keyer_decode, keyer_text};
use onair_ham::log::{Award, Logbook, Mark, award_table, log_stats};
use onair_ham::repeaters::{Repeater, nearest, parse_csv};
use onair_ham::spots::{SpotBook, hhmm};
use onair_ham::winlink::b2msg::make_message;
use onair_ham::winlink::mailbox::{Folder, Mailbox};
use onair_ham::winlink::telnet::{WinlinkSettings, run_telnet_session};
use serde::{Deserialize, Serialize};
use std::net::{IpAddr, SocketAddr};
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    vec![
        Box::new(LogPanel::default()),
        Box::new(SpotsPanel::default()),
        Box::new(AprsPanel::default()),
        Box::new(KeyerPanel::default()),
        Box::new(AntennaPanel::default()),
        Box::new(RepeaterPanel::default()),
        Box::new(WinlinkPanel::default()),
        Box::new(EchoLinkPanel::default()),
    ]
}

fn now_utc() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0)
}

/// One result from a worker thread.
struct Job<T>(Option<Receiver<T>>);

impl<T: Send + 'static> Job<T> {
    fn none() -> Self {
        Job(None)
    }
    fn start(f: impl FnOnce() -> T + Send + 'static) -> Self {
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let _ = tx.send(f());
        });
        Job(Some(rx))
    }
    fn running(&self) -> bool {
        self.0.is_some()
    }
    fn poll(&mut self) -> Option<T> {
        let r = self.0.as_ref()?.try_recv();
        match r {
            Ok(v) => {
                self.0 = None;
                Some(v)
            }
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                self.0 = None;
                None
            }
        }
    }
}

impl<T> Default for Job<T> {
    fn default() -> Self {
        Job(None)
    }
}

fn load_json<T: for<'de> Deserialize<'de> + Default>(s: &str) -> T {
    serde_json::from_str(s).unwrap_or_default()
}

fn pick_file(title: &str, ext: &[&str]) -> Option<PathBuf> {
    rfd::FileDialog::new().set_title(title).add_filter("Files", ext).add_filter("All files", &["*"]).pick_file()
}

fn save_file(title: &str, name: &str) -> Option<PathBuf> {
    rfd::FileDialog::new().set_title(title).set_file_name(name).save_file()
}

fn write_atomic(path: PathBuf, text: String) -> Result<(), String> {
    let mut tmp = path.as_os_str().to_owned();
    tmp.push(".tmp");
    std::fs::write(&tmp, text).map_err(|e| e.to_string())?;
    std::fs::rename(&tmp, &path).map_err(|e| e.to_string())
}

fn new_logbook() -> Logbook {
    let mut lb = Logbook::new();
    lb.enrich = Some(Box::new(|q: &mut LogQso| DxccDb::builtin().enrich(q)));
    lb
}

fn mark_text(m: Mark) -> RichText {
    match m {
        Mark::None => RichText::new("·"),
        Mark::Worked => RichText::new("W").color(Color32::YELLOW),
        Mark::Confirmed => RichText::new("C").color(Color32::GREEN),
    }
}

// ---------------------------------------------------------------- logbook

#[derive(Serialize, Deserialize, Default)]
#[serde(default)]
struct LogSettings {
    path: String,
    my_grid: String,
}

#[derive(PartialEq, Eq, Clone, Copy, Default)]
enum LogTab {
    #[default]
    Log,
    Awards,
    Stats,
}

struct LogPanel {
    s: LogSettings,
    book: Logbook,
    loaded: bool,
    load_job: Job<Result<Logbook, String>>,
    save_job: Job<Result<(), String>>,
    dirty: bool,
    status: String,
    tab: LogTab,
    query: String,
    hits: Vec<usize>,
    hits_for: String,
    entry: LogQso,
    award: Award,
}

impl Default for LogPanel {
    fn default() -> Self {
        LogPanel {
            s: LogSettings::default(),
            book: new_logbook(),
            loaded: false,
            load_job: Job::none(),
            save_job: Job::none(),
            dirty: false,
            status: String::new(),
            tab: LogTab::Log,
            query: String::new(),
            hits: Vec::new(),
            hits_for: "\u{0}".into(),
            entry: LogQso { rst_sent: "59".into(), rst_rcvd: "59".into(), ..Default::default() },
            award: Award::Dxcc,
        }
    }
}

impl LogPanel {
    fn open(&mut self, path: String) {
        self.s.path = path.clone();
        self.load_job = Job::start(move || {
            let mut lb = new_logbook();
            lb.load(std::path::Path::new(&path)).map(|_| lb).map_err(|e| e.to_string())
        });
        self.status = "Loading...".into();
    }

    fn changed(&mut self) {
        self.dirty = true;
        self.hits_for = "\u{0}".into();
    }

    fn save_now(&mut self) {
        if self.s.path.is_empty() || self.save_job.running() {
            return;
        }
        let text = self.book.export_adif();
        let path = PathBuf::from(&self.s.path);
        self.save_job = Job::start(move || write_atomic(path, text));
        self.dirty = false;
    }

    fn log_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        // quick entry
        ui.horizontal_wrapped(|ui| {
            ui.label("Call");
            let r = ui.add(egui::TextEdit::singleline(&mut self.entry.call).desired_width(90.0));
            ui.label("Mode");
            ui.add(egui::TextEdit::singleline(&mut self.entry.mode).desired_width(50.0));
            ui.label("Sent");
            ui.add(egui::TextEdit::singleline(&mut self.entry.rst_sent).desired_width(40.0));
            ui.label("Rcvd");
            ui.add(egui::TextEdit::singleline(&mut self.entry.rst_rcvd).desired_width(40.0));
            ui.label("Grid");
            ui.add(egui::TextEdit::singleline(&mut self.entry.grid).desired_width(60.0));
            ui.label("Comment");
            ui.add(egui::TextEdit::singleline(&mut self.entry.comment).desired_width(120.0));
            let freq = cx.center + cx.offset;
            let band = band_name_for(freq);
            ui.label(format!("{:.3} MHz {band}", freq / 1e6));
            let call = self.entry.call.trim().to_ascii_uppercase();
            let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if (ui.button("Log").clicked() || enter) && !call.is_empty() {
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
                ui.label(format!("{}  CQ {}  ITU {}  {}", hit.name(), hit.cqz, hit.ituz, hit.cont));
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
            ui.add(egui::TextEdit::singleline(&mut self.query).hint_text("call, band:20m, mode:CW").desired_width(200.0));
            if ui.add_enabled(self.book.can_undo(), egui::Button::new(format!("Undo {}", self.book.undo_label()))).clicked() {
                self.book.undo();
                self.changed();
            }
            if ui.add_enabled(self.book.can_redo(), egui::Button::new(format!("Redo {}", self.book.redo_label()))).clicked() {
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
        egui::ScrollArea::vertical().auto_shrink([false, false]).show_rows(ui, row_h, self.hits.len(), |ui, range| {
            egui::Grid::new("ham_log_grid").striped(true).num_columns(8).show(ui, |ui| {
                for &i in &self.hits[range] {
                    let Some(q) = self.book.qsos().get(i) else {
                        continue;
                    };
                    let (y, mo, d, h, mi, _) = onair_ham::adif::civil(q.start_utc);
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

    fn awards_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            for a in Award::ALL {
                ui.selectable_value(&mut self.award, a, a.name());
            }
        });
        let t = award_table(self.book.qsos(), self.award, "", "");
        ui.label(format!("Worked {} / confirmed {} of {}", t.worked, t.confirmed, t.total));
        egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
            egui::Grid::new("ham_award_grid").striped(true).show(ui, |ui| {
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

    fn stats_ui(&mut self, ui: &mut Ui) {
        let s = log_stats(self.book.qsos(), &self.s.my_grid);
        egui::Grid::new("ham_stats").show(ui, |ui| {
            for (k, v) in [
                ("QSOs", s.qsos.to_string()),
                ("Calls", s.calls.to_string()),
                ("DXCC", s.dxcc.to_string()),
                ("Grids", s.grids.to_string()),
                ("Confirmed", s.confirmed.to_string()),
                ("Best distance", if s.best_km > 0.0 { format!("{:.0} km ({})", s.best_km, s.best_call) } else { "-".into() }),
            ] {
                ui.label(k);
                ui.label(v);
                ui.end_row();
            }
        });
        ui.separator();
        ui.columns(3, |c| {
            for (ui, (title, m)) in c.iter_mut().zip([("Bands", &s.per_band), ("Modes", &s.per_mode), ("Continents", &s.per_cont)]) {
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
                Ok(lb) => {
                    self.book = lb;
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
        if self.dirty && !self.load_job.running() {
            self.save_now();
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal_wrapped(|ui| {
            ui.label("Log file");
            ui.label(if self.s.path.is_empty() { "(none: the log is not saved)" } else { &self.s.path });
            if ui.button("Open...").clicked()
                && let Some(p) = pick_file("Open log", &["adi", "adif"])
            {
                self.loaded = true;
                self.open(p.to_string_lossy().into_owned());
            }
            if ui.button("New...").clicked()
                && let Some(p) = save_file("New log", "onair-log.adi")
            {
                self.loaded = true;
                self.book = new_logbook();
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
                && let Some(p) = save_file("Export ADIF", "onair-export.adi")
            {
                let text = self.book.export_some(&self.hits);
                self.save_job = Job::start(move || write_atomic(p, text));
            }
            ui.label("My grid");
            ui.add(egui::TextEdit::singleline(&mut self.s.my_grid).desired_width(60.0));
        });
        if !self.status.is_empty() {
            ui.label(&self.status);
        }
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.tab, LogTab::Log, format!("Log ({})", self.book.len()));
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
    }
}

// ---------------------------------------------------------------- spots

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct SpotSettings {
    host: String,
    port: u16,
    band: String,
    mode: String,
}

impl Default for SpotSettings {
    fn default() -> Self {
        SpotSettings { host: "dxc.nc7j.com".into(), port: 7373, band: String::new(), mode: String::new() }
    }
}

#[derive(Default)]
struct SpotsPanel {
    s: SpotSettings,
    book: SpotBook,
    client: Option<ClusterClient>,
    status: String,
    last_expire: f64,
}

impl Panel for SpotsPanel {
    fn id(&self) -> &'static str {
        "ham_spots"
    }
    fn title(&self) -> &str {
        "DX spots"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        let mut closed = None;
        if let Some(c) = &self.client {
            for _ in 0..500 {
                match c.events.try_recv() {
                    Ok(ClusterEvent::Spot(s)) => self.book.add(s),
                    Ok(ClusterEvent::Connected) => self.status = "Connected".into(),
                    Ok(ClusterEvent::Closed(why)) => closed = Some(why),
                    Err(_) => break,
                }
            }
        }
        if let Some(why) = closed {
            self.status = format!("Closed: {why}");
            self.client = None;
        }
        let now = now_utc();
        if now - self.last_expire > 30.0 {
            self.book.expire(now);
            self.last_expire = now;
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal_wrapped(|ui| {
            ui.label("Cluster");
            ui.add(egui::TextEdit::singleline(&mut self.s.host).desired_width(140.0));
            ui.add(egui::DragValue::new(&mut self.s.port));
            if self.client.is_none() {
                let call = cx.station.callsign.clone();
                if ui.button("Connect").on_hover_text("Connects to the cluster with your call sign").clicked() {
                    match ClusterClient::start(&self.s.host, self.s.port, &call) {
                        Ok(c) => {
                            self.client = Some(c);
                            self.status = "Connecting...".into();
                        }
                        Err(e) => self.status = e,
                    }
                }
            } else if ui.button("Disconnect").clicked() {
                self.client = None;
                self.status = "Disconnected".into();
            }
            ui.label(&self.status);
            if let Some(c) = &self.client {
                let d = c.dropped.load(std::sync::atomic::Ordering::Relaxed);
                if d > 0 {
                    ui.label(format!("{d} dropped"));
                }
            }
        });
        ui.horizontal(|ui| {
            ui.label("Band");
            ui.add(egui::TextEdit::singleline(&mut self.s.band).desired_width(50.0));
            ui.label("Mode");
            ui.add(egui::TextEdit::singleline(&mut self.s.mode).desired_width(50.0));
            if ui.button("Clear").clicked() {
                self.book.clear();
            }
        });
        let rows = self.book.filter(&self.s.band, &self.s.mode, 0);
        let mut tune = None;
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            egui::Grid::new("ham_spots_grid").striped(true).show(ui, |ui| {
                for r in rows.iter().take(500) {
                    let s = &r.s;
                    ui.label(hhmm(s.utc));
                    if ui.link(format!("{:.1}", s.freq_hz / 1e3)).on_hover_text("Tune").clicked() {
                        tune = Some(s.freq_hz);
                    }
                    ui.label(RichText::new(&s.call).strong());
                    ui.label(&s.mode);
                    ui.label(s.band());
                    ui.label(&s.spotter);
                    ui.label(&s.comment);
                    ui.end_row();
                }
            });
        });
        if let Some(f) = tune {
            cx.tune(Some(f), Some(0.0));
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
    }
}

// ---------------------------------------------------------------- APRS

#[derive(Default, PartialEq, Eq, Clone, Copy)]
enum AprsTab {
    #[default]
    Stations,
    Weather,
    Messages,
}

#[derive(Default)]
struct AprsPanel {
    board: AprsBoard,
    tab: AprsTab,
}

impl Panel for AprsPanel {
    fn id(&self) -> &'static str {
        "ham_aprs"
    }
    fn title(&self) -> &str {
        "APRS board"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.board.messages.my_call() != cx.station.callsign {
            self.board.messages.set_my_call(&cx.station.callsign);
        }
        for d in cx.new_decodes {
            self.board.feed(d);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.tab, AprsTab::Stations, format!("Stations ({})", self.board.stations.len()));
            ui.selectable_value(&mut self.tab, AprsTab::Weather, "Weather");
            ui.selectable_value(&mut self.tab, AprsTab::Messages, format!("Messages ({})", self.board.messages.list().len()));
            ui.label(format!("{} packets", self.board.packets));
            if ui.button("Clear").clicked() {
                self.board.clear();
            }
        });
        ui.separator();
        let me = cx.station.position;
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| match self.tab {
            AprsTab::Stations => {
                let mut v: Vec<_> = self.board.stations.values().collect();
                v.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
                egui::Grid::new("ham_aprs_st").striped(true).show(ui, |ui| {
                    for s in v.iter().take(500) {
                        ui.label(hhmm(s.last_sec));
                        ui.label(RichText::new(&s.call).strong());
                        ui.label(s.packets.to_string());
                        match (s.position, me) {
                            (Some(p), Some(m)) => {
                                let (km, br) = great_circle(m.0, m.1, p.0, p.1);
                                ui.label(format!("{km:.1} km {br:.0}°"));
                            }
                            (Some(p), None) => {
                                ui.label(format!("{:.4} {:.4}", p.0, p.1));
                            }
                            _ => {
                                ui.label("");
                            }
                        }
                        ui.label(&s.comment);
                        ui.end_row();
                    }
                });
            }
            AprsTab::Weather => {
                egui::Grid::new("ham_aprs_wx").striped(true).show(ui, |ui| {
                    for s in self.board.weather_stations() {
                        ui.label(RichText::new(&s.call).strong());
                        ui.label(s.wx.as_ref().map(|w| w.label()).unwrap_or_default());
                        ui.end_row();
                    }
                });
            }
            AprsTab::Messages => {
                egui::Grid::new("ham_aprs_msg").striped(true).show(ui, |ui| {
                    for m in self.board.messages.list().iter().rev().take(500) {
                        ui.label(hhmm(m.time_sec));
                        ui.label(format!("{} > {}", m.from, m.to));
                        let t = RichText::new(&m.text);
                        ui.label(if m.to_me { t.color(Color32::YELLOW) } else { t });
                        ui.label(if m.acked {
                            "ack"
                        } else if m.rejected {
                            "rej"
                        } else {
                            ""
                        });
                        ui.end_row();
                    }
                });
            }
        });
    }
}

// ---------------------------------------------------------------- CW keyer

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct KeyerSettings {
    cfg: KeyerCfg,
    tone_hz: f64,
    memories: Vec<String>,
}

impl Default for KeyerSettings {
    fn default() -> Self {
        KeyerSettings {
            cfg: KeyerCfg::default(),
            tone_hz: 700.0,
            memories: vec!["CQ CQ CQ DE {CALL} {CALL} K".into(), "TU 5NN".into(), "{CALL}".into(), "AGN?".into()],
        }
    }
}

/// 16-bit mono WAV.
fn wav_bytes(a: &[f32], rate: u32) -> Vec<u8> {
    let data = (a.len() * 2) as u32;
    let mut v = Vec::with_capacity(44 + data as usize);
    v.extend_from_slice(b"RIFF");
    v.extend_from_slice(&(36 + data).to_le_bytes());
    v.extend_from_slice(b"WAVEfmt ");
    v.extend_from_slice(&16u32.to_le_bytes());
    v.extend_from_slice(&1u16.to_le_bytes());
    v.extend_from_slice(&1u16.to_le_bytes());
    v.extend_from_slice(&rate.to_le_bytes());
    v.extend_from_slice(&(rate * 2).to_le_bytes());
    v.extend_from_slice(&2u16.to_le_bytes());
    v.extend_from_slice(&16u16.to_le_bytes());
    v.extend_from_slice(b"data");
    v.extend_from_slice(&data.to_le_bytes());
    for x in a {
        v.extend_from_slice(&((x.clamp(-1.0, 1.0) * 32767.0 * 0.8) as i16).to_le_bytes());
    }
    v
}

/// The CW keyer: the memories as key timing and as a keyed tone (saved as WAV). Nothing is transmitted here.
#[derive(Default)]
struct KeyerPanel {
    s: KeyerSettings,
    text: String,
    info: String,
    job: Job<Result<String, String>>,
}

impl KeyerPanel {
    fn expand(&self, t: &str, call: &str) -> String {
        t.replace("{CALL}", if call.is_empty() { "N0CALL" } else { call })
    }
}

impl Panel for KeyerPanel {
    fn id(&self) -> &'static str {
        "ham_keyer"
    }
    fn title(&self) -> &str {
        "CW keyer"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(r) = self.job.poll() {
            self.info = r.unwrap_or_else(|e| e);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let c = &mut self.s.cfg;
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_label("Mode").selected_text(c.mode.name()).show_ui(ui, |ui| {
                for m in KeyerMode::ALL {
                    ui.selectable_value(&mut c.mode, m, m.name());
                }
            });
            ui.add(egui::DragValue::new(&mut c.wpm).range(5.0..=60.0).speed(0.2).suffix(" WPM"));
            ui.label("Weight");
            ui.add(egui::DragValue::new(&mut c.weight).range(25.0..=75.0).speed(0.2).suffix(" %"));
            ui.label("Dash");
            ui.add(egui::DragValue::new(&mut c.dash_ratio).range(2.5..=4.5).speed(0.01));
            ui.checkbox(&mut c.swap, "Swap paddles");
            ui.label("Tone");
            ui.add(egui::DragValue::new(&mut self.s.tone_hz).range(300.0..=1200.0).speed(1.0).suffix(" Hz"));
        });
        ui.separator();
        let call = cx.station.callsign.clone();
        let mut pick = None;
        for (i, m) in self.s.memories.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                ui.label(format!("M{}", i + 1));
                ui.add(egui::TextEdit::singleline(m).desired_width(260.0));
                if ui.button("Use").clicked() {
                    pick = Some(i);
                }
            });
        }
        if let Some(i) = pick {
            self.text = self.expand(&self.s.memories[i], &call);
        }
        ui.horizontal(|ui| {
            ui.label("Text");
            ui.add(egui::TextEdit::singleline(&mut self.text).desired_width(300.0));
        });
        ui.horizontal(|ui| {
            let busy = self.job.running();
            if ui.add_enabled(!self.text.trim().is_empty(), egui::Button::new("Check timing")).clicked() {
                let e = keyer_text(&self.text, &self.s.cfg, 0.0);
                let (back, wpm) = keyer_decode(&e);
                let secs = e.last().map_or(0.0, |x| x.ms / 1000.0);
                self.info = format!("{} key-downs, {secs:.1} s; read back at {wpm:.0} WPM: {back}", e.len() / 2);
            }
            if ui.add_enabled(!busy && !self.text.trim().is_empty(), egui::Button::new("Save tone as WAV")).clicked()
                && let Some(path) = save_file("Save the keyed tone", "cw.wav")
            {
                let (text, cfg, hz) = (self.text.clone(), self.s.cfg, self.s.tone_hz);
                self.job = Job::start(move || {
                    let a = keyer_audio(&keyer_text(&text, &cfg, 0.0), hz, 48000.0, 5.0);
                    std::fs::write(&path, wav_bytes(&a, 48000)).map_err(|e| e.to_string())?;
                    Ok(format!("Saved {} ({:.1} s)", path.display(), a.len() as f64 / 48000.0))
                });
            }
        });
        if !self.info.is_empty() {
            ui.label(&self.info);
        }
        ui.small("Nothing is transmitted here. A transmitter takes the keyer output through its own safety checks.");
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
    }
}

// ---------------------------------------------------------------- antenna designer

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct AntSettings {
    template: String,
    mhz: f64,
    ground: u8,
}

impl Default for AntSettings {
    fn default() -> Self {
        AntSettings { template: "dipole".into(), mhz: 14.15, ground: 0 }
    }
}

struct AntResult {
    note: String,
    lines: Vec<(String, String)>,
    sweep: Vec<(f64, f64)>,
}

#[derive(Default)]
struct AntennaPanel {
    s: AntSettings,
    params: Vec<onair_ham::antd::templates::TParam>,
    params_for: (String, u64),
    params_job: Job<Vec<onair_ham::antd::templates::TParam>>,
    job: Option<Job<AntResult>>,
    cancel: Arc<AtomicBool>,
    result: Option<AntResult>,
}

impl AntennaPanel {
    fn compute(&mut self) {
        let id = self.s.template.clone();
        let f = self.s.mhz * 1e6;
        let prm = self.params.clone();
        let ground = match self.s.ground {
            1 => Some(Ground { kind: GroundType::Perfect, ..Default::default() }),
            2 => Some(Ground { kind: GroundType::Real, ..Default::default() }),
            _ => None,
        };
        let z0 = TEMPLATES.iter().find(|t| t.id == id).map_or(50.0, |t| t.z0);
        self.cancel = Arc::new(AtomicBool::new(false));
        let cancel = self.cancel.clone();
        self.job = Some(Job::start(move || {
            let (m, note) = build_template(&id, f, &prm, ground);
            let s = solve(&m, f);
            let mut lines = Vec::new();
            if !s.ok {
                return AntResult { note, lines: vec![("Error".into(), s.error)], sweep: Vec::new() };
            }
            let p = pattern(&m, &s, 5.0, 5.0);
            let fg = figures(&m, &s, &p);
            lines.push(("Feed impedance".into(), format!("{:.1} {:+.1}j Ω", s.zin.re, s.zin.im)));
            lines.push((format!("SWR ({z0:.0} Ω)"), format!("{:.2}", vswr(s.zin, z0))));
            lines.push(("Gain".into(), format!("{:.2} dBi", fg.max_dbi)));
            lines.push(("Front to back".into(), format!("{:.1} dB", fg.fb_db)));
            lines.push(("Take-off angle".into(), format!("{:.0}°", fg.takeoff_deg)));
            lines.push(("Efficiency".into(), format!("{:.0} %", fg.efficiency * 100.0)));
            let c = cancel.clone();
            let sw = sweep(&m, f * 0.95, f * 1.05, 21, z0, &move || c.load(std::sync::atomic::Ordering::Relaxed));
            let sweep = sw.iter().filter(|p| p.ok).map(|p| (p.f_hz / 1e6, p.swr.min(10.0))).collect();
            AntResult { note, lines, sweep }
        }));
    }
}

impl Panel for AntennaPanel {
    fn id(&self) -> &'static str {
        "ham_antenna"
    }
    fn title(&self) -> &str {
        "Antenna designer"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(j) = &mut self.job
            && let Some(r) = j.poll()
        {
            self.result = Some(r);
            self.job = None;
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            egui::ComboBox::from_label("Antenna")
                .selected_text(TEMPLATES.iter().find(|t| t.id == self.s.template).map_or("?", |t| t.name))
                .show_ui(ui, |ui| {
                    for t in TEMPLATES {
                        ui.selectable_value(&mut self.s.template, t.id.to_string(), t.name);
                    }
                });
            ui.label("MHz");
            ui.add(egui::DragValue::new(&mut self.s.mhz).speed(0.01).range(0.1..=3000.0));
            egui::ComboBox::from_label("Ground").selected_text(["Free space", "Perfect", "Real"][self.s.ground.min(2) as usize]).show_ui(
                ui,
                |ui| {
                    for (i, n) in ["Free space", "Perfect", "Real"].iter().enumerate() {
                        ui.selectable_value(&mut self.s.ground, i as u8, *n);
                    }
                },
            );
        });
        // the defaults of some templates are tuned by the solver: make them on a worker thread
        if let Some(p) = self.params_job.poll() {
            self.params = p;
        }
        let key = (self.s.template.clone(), self.s.mhz.to_bits());
        if self.params_for != key && !self.params_job.running() {
            let (id, f) = (self.s.template.clone(), self.s.mhz * 1e6);
            self.params_job = Job::start(move || template_params(&id, f));
            self.params_for = key;
        }
        if let Some(t) = TEMPLATES.iter().find(|t| t.id == self.s.template) {
            ui.label(t.blurb);
        }
        egui::Grid::new("ham_ant_params").show(ui, |ui| {
            for p in &mut self.params {
                ui.label(p.label);
                ui.add(egui::DragValue::new(&mut p.value).speed((p.hi - p.lo) / 500.0).range(p.lo..=p.hi));
                ui.end_row();
            }
        });
        ui.horizontal(|ui| {
            let busy = self.job.is_some() || self.params_job.running();
            if ui.add_enabled(!busy, egui::Button::new("Compute")).clicked() {
                self.compute();
            }
            if busy {
                ui.spinner();
                if ui.button("Stop").clicked() {
                    self.cancel.store(true, std::sync::atomic::Ordering::Relaxed);
                }
            }
        });
        if let Some(r) = &self.result {
            if !r.note.is_empty() {
                ui.label(&r.note);
            }
            egui::Grid::new("ham_ant_res").show(ui, |ui| {
                for (k, v) in &r.lines {
                    ui.label(k);
                    ui.label(RichText::new(v).strong());
                    ui.end_row();
                }
            });
            if !r.sweep.is_empty() {
                let pts: egui_plot::PlotPoints = r.sweep.iter().map(|&(f, s)| [f, s]).collect();
                egui_plot::Plot::new("ham_ant_swr")
                    .height(160.0)
                    .x_axis_label("MHz")
                    .y_axis_label("SWR")
                    .show(ui, |p| p.line(egui_plot::Line::new("SWR", pts)));
            }
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
    }
}

// ---------------------------------------------------------------- repeaters

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct RepSettings {
    path: String,
    mode: String,
    max_km: f64,
}

impl Default for RepSettings {
    fn default() -> Self {
        RepSettings { path: String::new(), mode: String::new(), max_km: 100.0 }
    }
}

#[derive(Default)]
struct RepeaterPanel {
    s: RepSettings,
    list: Vec<Repeater>,
    loaded: bool,
    job: Job<Result<(Vec<Repeater>, usize), String>>,
    status: String,
    grid: String,
}

impl RepeaterPanel {
    fn open(&mut self, path: String) {
        self.s.path = path.clone();
        self.job = Job::start(move || std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|t| parse_csv(&t)));
    }
}

impl Panel for RepeaterPanel {
    fn id(&self) -> &'static str {
        "ham_repeaters"
    }
    fn title(&self) -> &str {
        "Repeaters"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if !self.loaded && !self.s.path.is_empty() {
            self.loaded = true;
            let p = self.s.path.clone();
            self.open(p);
        }
        if let Some(r) = self.job.poll() {
            match r {
                Ok((l, skipped)) => {
                    self.status = format!("{} repeaters, {skipped} lines skipped", l.len());
                    self.list = l;
                }
                Err(e) => self.status = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal_wrapped(|ui| {
            if ui.button("Open CSV...").clicked()
                && let Some(p) = pick_file("Open repeater list", &["csv", "txt"])
            {
                self.loaded = true;
                self.open(p.to_string_lossy().into_owned());
            }
            ui.label(&self.status);
        });
        ui.horizontal(|ui| {
            ui.label("Mode");
            ui.add(egui::TextEdit::singleline(&mut self.s.mode).hint_text("FM, DMR, D-STAR...").desired_width(80.0));
            ui.label("Within km");
            ui.add(egui::DragValue::new(&mut self.s.max_km).range(1.0..=5000.0));
            ui.label("Locator");
            ui.add(egui::TextEdit::singleline(&mut self.grid).hint_text("or the station position").desired_width(70.0));
        });
        let pos = from_maidenhead(self.grid.trim()).or(cx.station.position);
        let Some((lat, lon)) = pos else {
            ui.label("Set the station position or enter a locator.");
            return;
        };
        let near = nearest(&self.list, &self.s.mode, lat, lon, 200, self.s.max_km);
        let mut tune = None;
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            egui::Grid::new("ham_rep_grid").striped(true).show(ui, |ui| {
                for (r, km, br) in near {
                    if ui.link(format!("{:.4}", r.mhz)).on_hover_text("Tune").clicked() {
                        tune = Some(r.mhz * 1e6);
                    }
                    ui.label(RichText::new(&r.call).strong());
                    ui.label(&r.mode);
                    ui.label(format!("{km:.1} km {br:.0}°"));
                    ui.label(&r.place);
                    ui.end_row();
                }
            });
        });
        if let Some(f) = tune {
            cx.tune(Some(f), Some(0.0));
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
        self.loaded = false;
    }
}

// ---------------------------------------------------------------- Winlink

#[derive(Serialize, Deserialize, Default)]
#[serde(default)]
struct WlSettings {
    wl: WinlinkSettings,
    mailbox: String,
}

#[derive(Default)]
struct Compose {
    to: String,
    subject: String,
    body: String,
}

struct WinlinkPanel {
    s: WlSettings,
    folder: Folder,
    compose: Compose,
    reading: Option<(String, String)>,
    job: Job<Result<String, String>>,
    log: Arc<Mutex<Vec<String>>>,
    cancel: Arc<AtomicBool>,
    status: String,
}

impl Default for WinlinkPanel {
    fn default() -> Self {
        WinlinkPanel {
            s: WlSettings::default(),
            folder: Folder::Inbox,
            compose: Compose::default(),
            reading: None,
            job: Job::none(),
            log: Arc::new(Mutex::new(Vec::new())),
            cancel: Arc::new(AtomicBool::new(false)),
            status: String::new(),
        }
    }
}

impl Panel for WinlinkPanel {
    fn id(&self) -> &'static str {
        "ham_winlink"
    }
    fn title(&self) -> &str {
        "Winlink"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(r) = self.job.poll() {
            self.status = match r {
                Ok(s) => s,
                Err(e) => format!("Session failed: {e}"),
            };
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        if self.s.wl.mycall.is_empty() && !cx.station.callsign.is_empty() {
            self.s.wl.mycall = cx.station.callsign.clone();
        }
        egui::CollapsingHeader::new("Settings").show(ui, |ui| {
            egui::Grid::new("ham_wl_set").show(ui, |ui| {
                ui.label("Call sign");
                ui.text_edit_singleline(&mut self.s.wl.mycall);
                ui.end_row();
                ui.label("Winlink password");
                ui.add(egui::TextEdit::singleline(&mut self.s.wl.password).password(true));
                ui.end_row();
                ui.label("Locator");
                ui.text_edit_singleline(&mut self.s.wl.locator);
                ui.end_row();
                ui.label("Mailbox folder");
                ui.horizontal(|ui| {
                    ui.label(&self.s.mailbox);
                    if ui.button("Choose...").clicked()
                        && let Some(d) = rfd::FileDialog::new().pick_folder()
                    {
                        self.s.mailbox = d.to_string_lossy().into_owned();
                    }
                });
                ui.end_row();
                ui.label("Telnet to the CMS");
                ui.checkbox(&mut self.s.wl.telnet_enabled, "Allow (uses the internet)");
                ui.end_row();
                ui.label("Host and port");
                ui.horizontal(|ui| {
                    ui.text_edit_singleline(&mut self.s.wl.host);
                    ui.add(egui::DragValue::new(&mut self.s.wl.port));
                });
                ui.end_row();
            });
        });
        if self.s.mailbox.is_empty() {
            ui.label("Choose a mailbox folder in the settings.");
            return;
        }
        let mb = Mailbox::new(&self.s.mailbox);
        ui.horizontal(|ui| {
            for f in Folder::ALL {
                ui.selectable_value(&mut self.folder, f, f.name());
            }
            if self.job.running() {
                ui.spinner();
                if ui.button("Stop").clicked() {
                    self.cancel.store(true, std::sync::atomic::Ordering::Relaxed);
                }
            } else if ui.add_enabled(self.s.wl.telnet_enabled, egui::Button::new("Connect (Telnet)")).clicked() {
                let (s, mb2, log) = (self.s.wl.clone(), mb.clone(), self.log.clone());
                self.cancel = Arc::new(AtomicBool::new(false));
                let cancel = self.cancel.clone();
                log.lock().expect("lock").clear();
                self.job = Job::start(move || {
                    let r = run_telnet_session(&s, &mb2, &cancel, |l| {
                        let mut g = log.lock().expect("lock");
                        if g.len() > 500 {
                            g.remove(0);
                        }
                        g.push(l.to_string());
                    })?;
                    Ok(format!("Session ended: {} received, {} sent", r.received, r.sent))
                });
                self.status = "Connecting...".into();
            }
            ui.label(&self.status);
        });
        ui.columns(2, |c| {
            let ui = &mut c[0];
            egui::ScrollArea::vertical().id_salt("ham_wl_list").max_height(220.0).show(ui, |ui| {
                for e in mb.list(self.folder) {
                    let t = format!("{}  {}  {}", e.date, if self.folder == Folder::Inbox { &e.from } else { &e.mid }, e.subject);
                    if ui.selectable_label(false, t).clicked() {
                        self.reading = mb.load(self.folder, &e.mid).map(|m| (m.subject(), m.body_text()));
                    }
                }
            });
            if let Some((s, b)) = &self.reading {
                ui.separator();
                ui.label(RichText::new(s).strong());
                egui::ScrollArea::vertical().id_salt("ham_wl_read").max_height(200.0).show(ui, |ui| ui.label(b));
            }
            let ui = &mut c[1];
            ui.label(RichText::new("New message").strong());
            ui.add(egui::TextEdit::singleline(&mut self.compose.to).hint_text("To (call or e-mail, comma separated)"));
            ui.add(egui::TextEdit::singleline(&mut self.compose.subject).hint_text("Subject"));
            ui.add(egui::TextEdit::multiline(&mut self.compose.body).desired_rows(6));
            if ui.button("Put in the outbox").clicked() {
                let to: Vec<&str> = self.compose.to.split(',').map(str::trim).filter(|s| !s.is_empty()).collect();
                if to.is_empty() || self.s.wl.mycall.is_empty() {
                    self.status = "Enter your call sign and a recipient.".into();
                } else {
                    let m = make_message(
                        &self.s.wl.mycall.to_ascii_uppercase(),
                        &to,
                        &[],
                        &self.compose.subject,
                        &self.compose.body,
                        Vec::new(),
                        now_utc() as i64,
                    );
                    match mb.save(Folder::Outbox, &m) {
                        Ok(()) => {
                            self.compose = Compose::default();
                            self.status = "In the outbox".into();
                        }
                        Err(e) => self.status = e,
                    }
                }
            }
            egui::ScrollArea::vertical().id_salt("ham_wl_log").max_height(150.0).stick_to_bottom(true).show(ui, |ui| {
                for l in self.log.lock().expect("lock").iter() {
                    ui.monospace(l);
                }
            });
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
    }
}

// ---------------------------------------------------------------- EchoLink

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct ElSettings {
    call: String,
    name: String,
    network_enabled: bool,
    directory: String,
    audio_port: u16,
}

impl Default for ElSettings {
    fn default() -> Self {
        ElSettings {
            call: String::new(),
            name: String::new(),
            network_enabled: false,
            directory: "servers.echolink.org".into(),
            audio_port: onair_ham::echolink::proto::DEFAULT_AUDIO_PORT,
        }
    }
}

#[derive(Default)]
struct EchoLinkPanel {
    s: ElSettings,
    client: Option<Client>,
    list_job: Job<Result<Vec<ElStation>, String>>,
    stations: Vec<ElStation>,
    query: String,
    target: String,
    chat_in: String,
    chat: Vec<String>,
    log: Vec<String>,
    status: String,
    rx_level: f32,
}

impl EchoLinkPanel {
    fn connect_to(&mut self, ip: &str) {
        let addr = ip
            .parse::<SocketAddr>()
            .ok()
            .or_else(|| ip.parse::<IpAddr>().ok().map(|i| SocketAddr::new(i, onair_ham::echolink::proto::DEFAULT_AUDIO_PORT)));
        match (addr, &mut self.client) {
            (Some(a), Some(c)) => {
                c.connect(a);
            }
            (None, _) => self.status = "Enter an IP address (or IP:port).".into(),
            (_, None) => self.status = "Open the ports first.".into(),
        }
    }
}

impl Panel for EchoLinkPanel {
    fn id(&self) -> &'static str {
        "ham_echolink"
    }
    fn title(&self) -> &str {
        "EchoLink"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(c) = &self.client {
            self.chat.extend(c.take_chat());
            self.log.extend(c.take_log());
            // The audio output is not connected yet: take the samples to keep the queue short, and show the level.
            let pcm = c.pull_rx(16000);
            if !pcm.is_empty() {
                let rms = (pcm.iter().map(|&x| (x as f32).powi(2)).sum::<f32>() / pcm.len() as f32).sqrt();
                self.rx_level = rms / 32768.0;
            }
        }
        let n = self.chat.len().saturating_sub(200);
        self.chat.drain(..n);
        let n = self.log.len().saturating_sub(200);
        self.log.drain(..n);
        if let Some(r) = self.list_job.poll() {
            match r {
                Ok(l) => {
                    self.status = format!("{} stations", l.len());
                    self.stations = l;
                }
                Err(e) => self.status = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        if self.s.call.is_empty() && !cx.station.callsign.is_empty() {
            self.s.call = cx.station.callsign.clone();
        }
        egui::CollapsingHeader::new("Settings").show(ui, |ui| {
            egui::Grid::new("ham_el_set").show(ui, |ui| {
                ui.label("Call sign");
                ui.text_edit_singleline(&mut self.s.call);
                ui.end_row();
                ui.label("Name");
                ui.text_edit_singleline(&mut self.s.name);
                ui.end_row();
                ui.label("Network");
                ui.checkbox(&mut self.s.network_enabled, "Allow (opens UDP ports, uses the internet)");
                ui.end_row();
                ui.label("Directory server");
                ui.text_edit_singleline(&mut self.s.directory);
                ui.end_row();
                ui.label("Audio port");
                ui.add(egui::DragValue::new(&mut self.s.audio_port));
                ui.end_row();
            });
        });
        ui.horizontal_wrapped(|ui| {
            if self.client.is_none() {
                if ui.add_enabled(self.s.network_enabled, egui::Button::new("Open ports")).clicked() {
                    let cfg = ClientConfig {
                        call: self.s.call.clone(),
                        name: self.s.name.clone(),
                        audio_port: self.s.audio_port,
                        network_enabled: self.s.network_enabled,
                        ..Default::default()
                    };
                    match Client::open(cfg) {
                        Ok(c) => {
                            self.status = format!("Ports {} / {} open", c.status().local_audio_port, c.status().local_audio_port + 1);
                            self.client = Some(c);
                        }
                        Err(e) => self.status = e,
                    }
                }
            } else if ui.button("Close ports").clicked()
                && let Some(c) = self.client.take()
            {
                c.close();
                self.status = "Closed".into();
            }
            if ui.add_enabled(self.s.network_enabled && !self.list_job.running(), egui::Button::new("Station list")).clicked() {
                let server = self.s.directory.clone();
                self.list_job = Job::start(move || directory_list(&server, DIRECTORY_PORT, std::time::Duration::from_secs(10)));
                self.status = "Asking the directory...".into();
            }
            ui.label(&self.status);
        });
        if let Some(c) = &mut self.client {
            let st = c.status();
            ui.horizontal(|ui| {
                ui.label(RichText::new(st.qso.name()).strong());
                if st.qso != QsoState::Idle {
                    ui.label(format!("{} {}", st.peer_call, st.peer_name));
                    ui.label(format!("in {} out {} lost {} dropped {}", st.packets_in, st.packets_out, st.lost, st.dropped));
                    ui.add(egui::ProgressBar::new(self.rx_level.min(1.0)).desired_width(80.0).text("RX"));
                    if ui.button("Disconnect").clicked() {
                        c.disconnect();
                    }
                }
            });
            if !st.peer_info.is_empty() {
                ui.label(&st.peer_info);
            }
        }
        ui.horizontal(|ui| {
            ui.label("Connect to");
            ui.add(egui::TextEdit::singleline(&mut self.target).hint_text("IP or IP:port").desired_width(140.0));
            if ui.button("Connect").clicked() {
                let t = self.target.trim().to_string();
                self.connect_to(&t);
            }
        });
        ui.columns(2, |c| {
            let ui = &mut c[0];
            ui.add(egui::TextEdit::singleline(&mut self.query).hint_text("Search stations"));
            let mut go = None;
            egui::ScrollArea::vertical().id_salt("ham_el_st").max_height(260.0).show(ui, |ui| {
                for s in search_stations(&self.stations, &self.query, 0).into_iter().take(300) {
                    ui.horizontal(|ui| {
                        if ui.link(&s.call).clicked() {
                            go = Some(s.ip.clone());
                        }
                        ui.label(format!("{} {}", s.kind.name(), s.description));
                    });
                }
            });
            if let Some(ip) = go {
                self.target = ip.clone();
                self.connect_to(&ip);
            }
            let ui = &mut c[1];
            egui::ScrollArea::vertical().id_salt("ham_el_chat").max_height(200.0).stick_to_bottom(true).show(ui, |ui| {
                for l in self.log.iter().chain(self.chat.iter()) {
                    ui.label(l);
                }
            });
            ui.horizontal(|ui| {
                let r = ui.text_edit_singleline(&mut self.chat_in);
                if (ui.button("Send").clicked() || (r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter))))
                    && !self.chat_in.is_empty()
                    && let Some(cl) = &mut self.client
                {
                    cl.send_chat(&self.chat_in);
                    self.chat_in.clear();
                }
            });
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panel_ids_and_settings() {
        let p = panels();
        assert_eq!(p.len(), 8);
        let mut ids: Vec<_> = p.iter().map(|x| x.id()).collect();
        assert!(ids.iter().all(|i| i.starts_with("ham_")));
        ids.sort();
        ids.dedup();
        assert_eq!(ids.len(), 8);
        for mut x in panels() {
            x.load("not json");
            x.load("{}");
            if let Some(s) = x.save() {
                x.load(&s);
            }
            assert_eq!(x.group(), PanelGroup::Ham);
        }
        // network use is off by default
        assert!(!WlSettings::default().wl.telnet_enabled);
        assert!(!ElSettings::default().network_enabled);
    }

    #[test]
    fn wav_header() {
        let w = wav_bytes(&[0.0, 1.0, -1.0], 48000);
        assert_eq!(w.len(), 44 + 6);
        assert_eq!(&w[0..4], b"RIFF");
        assert_eq!(u32::from_le_bytes([w[24], w[25], w[26], w[27]]), 48000);
        assert_eq!(i16::from_le_bytes([w[46], w[47]]), (32767.0 * 0.8) as i16);
    }
}
