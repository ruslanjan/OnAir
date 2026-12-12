// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools > Insights (port of `app/panels/insight_ui.cpp`): what the
//! analysers of `rusty_air_sdr_tools::insight` found in the decodes of this
//! receiver. Who hears me, the antenna pattern, APRS health, talkgroup
//! activity, trunk load, automatic pages and learned broadcast schedules.
//! The aviation, marine and IoT pages are in `insights_field.rs`.
//! All of it stays on this computer.

use super::{now_unix, utc_text};
use crate::panels::{Panel, PanelCtx, PanelGroup};
use egui::{Color32, RichText, Ui};
use rusty_air_sdr_tools::insight::{Hub, Insight, MAX_RECENT, compass8, dur_text, weekday_name};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::path::PathBuf;
use std::time::UNIX_EPOCH;

/// Seconds between the ticks of the analysers (as the C++ program).
const TICK_SEC: f64 = 30.0;
/// Seconds between the saves of the talkgroup heat map.
const SAVE_SEC: f64 = 600.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(super) enum Tab {
    #[default]
    Findings,
    Ham,
    Voice,
    Pagers,
    HfUtility,
    Aviation,
    Marine,
    Iot,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
struct Saved {
    /// "Analyse decodes" (on by default, as in the C++ program).
    on: bool,
    /// The water meters that the user marked as their own.
    my_meters: Vec<String>,
}

impl Default for Saved {
    fn default() -> Self {
        Saved { on: true, my_meters: Vec::new() }
    }
}

pub(crate) struct InsightsPanel {
    s: Saved,
    pub(super) hub: Hub,
    /// The findings, newest last.
    pub(super) rows: VecDeque<Insight>,
    pub(super) tab: Tab,
    dir: PathBuf,
    started: bool,
    next_tick: f64,
    next_save: f64,
}

impl InsightsPanel {
    pub(crate) fn new(dir: PathBuf) -> Self {
        InsightsPanel {
            s: Saved::default(),
            hub: Hub::default(),
            rows: VecDeque::new(),
            tab: Tab::default(),
            dir,
            started: false,
            next_tick: 0.0,
            next_save: 0.0,
        }
    }

    fn heat_path(&self) -> PathBuf {
        self.dir.join("insight_heatmap.txt")
    }

    fn start(&mut self) {
        self.started = true;
        self.hub.set_tz_offset(chrono::Local::now().offset().local_minus_utc());
        if let Ok(t) = std::fs::read_to_string(self.heat_path()) {
            self.hub.heat.load(&t);
        }
        for name in super::insights_field::KEPT_FILES {
            if let Ok(t) = std::fs::read_to_string(self.dir.join(name)) {
                self.hub.field.load(name, &t);
            }
        }
        for m in &self.s.my_meters {
            self.hub.field.set_my_meter(m, true);
        }
    }

    fn save_heatmap(&self) {
        let _ = std::fs::create_dir_all(&self.dir);
        let _ = std::fs::write(self.heat_path(), self.hub.heat.save());
        for (name, text) in self.hub.field.save() {
            let _ = std::fs::write(self.dir.join(name), text);
        }
    }

    /// Give the new decodes to the analysers and take the findings.
    pub(super) fn step(&mut self, cx: &PanelCtx<'_>, now: f64) {
        if !self.started {
            self.start();
        }
        if !self.s.on {
            return;
        }
        let rf = cx.center + cx.offset;
        for d in cx.new_decodes {
            let t = d.time.duration_since(UNIX_EPOCH).map_or(now, |x| x.as_secs_f64());
            self.hub.feed(d, t, rf);
        }
        if now >= self.next_tick {
            self.next_tick = now + TICK_SEC;
            let grid = cx.station.position.map(|(la, lo)| rusty_air_sdr_ham::band::to_maidenhead(la, lo, 6)).unwrap_or_default();
            self.hub.set_station(&cx.station.callsign, &grid, cx.station.position);
            let hfdl = if cx.mode.0 == "hfdl" { vec![(rf / 1e3).round() as u32] } else { Vec::new() };
            self.hub.field.set_hfdl_listening(&hfdl);
            self.hub.tick(now, &[rf]);
            if now >= self.next_save {
                if self.next_save > 0.0 {
                    self.save_heatmap();
                }
                self.next_save = now + SAVE_SEC;
            }
        }
        for i in self.hub.take() {
            self.rows.push_back(i);
            if self.rows.len() > MAX_RECENT {
                self.rows.pop_front();
            }
        }
    }

    fn findings(&self, ui: &mut Ui) {
        if self.rows.is_empty() {
            ui.weak("Nothing yet. Findings appear here as the decoders hear things.");
            return;
        }
        egui::ScrollArea::vertical().id_salt("ins_rows").show(ui, |ui| {
            egui::Grid::new("ins_rows_g").striped(true).num_columns(3).show(ui, |ui| {
                ui.strong("Time (UTC)");
                ui.strong("Area");
                ui.strong("Finding");
                ui.end_row();
                for r in self.rows.iter().rev() {
                    ui.label(utc_text(r.time, true));
                    ui.label(&r.area);
                    let c = match r.severity {
                        2.. => Color32::from_rgb(230, 80, 70),
                        1 => Color32::from_rgb(230, 170, 40),
                        0 => ui.visuals().text_color(),
                    };
                    ui.label(RichText::new(&r.text).color(c));
                    ui.end_row();
                }
            });
        });
    }

    fn ham(&self, ui: &mut Ui, has_call: bool) {
        if !has_call {
            ui.weak("Set your call sign and position (File > Station) to see who hears you.");
        }
        ui.strong("Who hears me (FT8, FT4, JS8)");
        let rows = self.hub.hears.list();
        if rows.is_empty() {
            ui.weak("No station has called or answered you yet.");
        } else {
            egui::ScrollArea::vertical().id_salt("whm").max_height(220.0).show(ui, |ui| {
                egui::Grid::new("whm_g").striped(true).num_columns(7).show(ui, |ui| {
                    for h in ["Call", "Band", "Their report", "Your SNR", "Balance", "Distance", "Last (UTC)"] {
                        ui.strong(h);
                    }
                    ui.end_row();
                    let db = |v: Option<i32>| v.map_or("-".to_string(), |x| format!("{x:+} dB"));
                    for r in &rows {
                        ui.label(&r.call);
                        ui.label(&r.band);
                        ui.label(db(r.their_report));
                        ui.label(format!("{:+.0} dB", r.my_snr));
                        ui.label(db(r.balance()))
                            .on_hover_text("Their report of you minus your SNR of them: above 0 they hear you better than you hear them");
                        ui.label(r.distance_km.map_or("-".to_string(), |k| format!("{k:.0} km {}", compass8(r.bearing))));
                        ui.label(utc_text(r.last_time, false));
                        ui.end_row();
                    }
                });
            });
        }
        ui.separator();
        ui.strong("Antenna pattern from decodes");
        ui.weak(format!("{} located decodes; the distance is taken out, what is left per direction:", self.hub.pattern.len()));
        for s in self.hub.pattern.sectors(10).iter().filter(|s| s.count >= 10) {
            ui.monospace(format!(
                "{:3}-{:3} deg  {:+5.1} dB  +/- {:.1}  ({})",
                s.from_deg,
                s.from_deg + 30,
                s.mean_db,
                s.std_err_db,
                s.count
            ));
        }
        ui.separator();
        ui.strong("APRS network health");
        let st = self.hub.aprs.stations();
        let over = st.iter().filter(|s| s.over_beacon).count();
        let path = st.iter().filter(|s| !s.path_issue.is_empty()).count();
        ui.label(format!("{over} stations beacon too often, {path} use an obsolete or long path"));
        for s in st.iter().filter(|s| s.over_beacon || !s.path_issue.is_empty()) {
            let every = if s.over_beacon { format!("  every {}", dur_text(s.median_sec)) } else { String::new() };
            ui.label(format!("• {}{every}  {}", s.call, s.path_issue));
        }
    }

    fn voice(&self, ui: &mut Ui, now: f64) {
        ui.strong("Talkgroups: busiest hours (local time)");
        let tgs = self.hub.heat.talkgroups();
        if tgs.is_empty() {
            ui.weak("No talkgroup calls yet (DMR, P25, NXDN, TETRA, trunked systems).");
        } else {
            egui::ScrollArea::vertical().id_salt("tgs").max_height(220.0).show(ui, |ui| {
                egui::Grid::new("tgs_g").striped(true).num_columns(3).show(ui, |ui| {
                    ui.strong("Talkgroup");
                    ui.strong("Busiest");
                    ui.strong("Next busy");
                    ui.end_row();
                    for tg in &tgs {
                        ui.label(tg);
                        let b: Vec<String> = self
                            .hub
                            .heat
                            .busiest(tg, 3)
                            .iter()
                            .map(|(slot, sec)| format!("{} {:02}:00 ({sec:.0} s)", weekday_name(slot / 24), slot % 24))
                            .collect();
                        ui.label(b.join(", "));
                        ui.label(self.hub.heat.next_busy(tg, now).map_or("-".to_string(), |nb| format!("in {:.0} h", (nb - now) / 3600.0)));
                        ui.end_row();
                    }
                });
            });
        }
        ui.separator();
        ui.strong("Trunk load (Erlang B)");
        for (sys, t) in &self.hub.trunk {
            match t.hours().back() {
                None => ui.label(format!("• {sys}: {} channels seen, the first hour is not over yet", t.channels())),
                Some(r) => ui.label(format!(
                    "• {sys}, hour from {} UTC: {} calls, {:.2} Erlang carried, {:.2} offered, {} channels, blocking {:.1} %, peak {} at once",
                    utc_text(r.start, false),
                    r.calls,
                    r.carried_erl,
                    r.offered_erl,
                    r.channels,
                    r.blocking * 100.0,
                    r.peak_concurrent
                )),
            };
        }
    }

    fn pagers(&self, ui: &mut Ui) {
        ui.strong("Automatic and test pages");
        let v = self.hub.pager.automatic_list();
        if v.is_empty() {
            ui.weak("None found yet: a capcode needs seven pages of the same text at a steady pace.");
        }
        for (cap, every) in v {
            ui.label(format!("• {cap} every {}", dur_text(every)));
        }
    }

    fn hf(&self, ui: &mut Ui) {
        ui.strong("Learned broadcast schedules (UTC)");
        let v = self.hub.sched.all();
        if v.is_empty() {
            ui.weak("None yet: a slot is learned after decodes at the same time on three days.");
        }
        for l in v {
            let t: Vec<String> = l.minutes.iter().map(|m| format!("{:02}:{:02}", m / 60, m % 60)).collect();
            ui.label(format!("• {} {:.1} kHz: {}", l.station, l.freq_hz / 1e3, t.join(" ")));
        }
    }
}

impl Panel for InsightsPanel {
    fn id(&self) -> &'static str {
        "toolbox_insights"
    }
    fn title(&self) -> &str {
        "Insights"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        self.step(cx, now_unix());
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            for (t, name) in [
                (Tab::Findings, "Findings"),
                (Tab::Ham, "Ham"),
                (Tab::Voice, "Voice"),
                (Tab::Pagers, "Pagers"),
                (Tab::HfUtility, "HF utility"),
                (Tab::Aviation, "Aviation"),
                (Tab::Marine, "Marine"),
                (Tab::Iot, "IoT"),
            ] {
                ui.selectable_value(&mut self.tab, t, name);
            }
        });
        ui.separator();
        match self.tab {
            Tab::Findings => self.findings(ui),
            Tab::Ham => self.ham(ui, !cx.station.callsign.is_empty()),
            Tab::Voice => self.voice(ui, now_unix()),
            Tab::Pagers => self.pagers(ui),
            Tab::HfUtility => self.hf(ui),
            Tab::Aviation => super::insights_field::aviation(ui, &self.hub.field, now_unix()),
            Tab::Marine => super::insights_field::marine(ui, &mut self.hub.field, now_unix()),
            Tab::Iot => {
                super::insights_field::iot(ui, &mut self.hub.field, now_unix());
                self.s.my_meters = self.hub.field.my_meters();
            }
        }
        ui.separator();
        egui::CollapsingHeader::new("Advanced").id_salt("ins_adv").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.s.on, "Analyse decodes").on_hover_text(
                    "Who hears me, antenna pattern, APRS health, talkgroup activity, trunk load, automatic pages, \
                     overdue broadcasts, aircraft manoeuvres, thermals, HFDL propagation, AIS ducting, NAVTEX warnings, \
                     mesh and LoRaWAN health, water meter leaks. All of it stays on this computer.",
                );
                if ui.add_enabled(!self.rows.is_empty(), egui::Button::new("Clear findings")).on_disabled_hover_text("Nothing here yet").clicked() {
                    self.rows.clear();
                    self.hub.clear_recent();
                }
            });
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
