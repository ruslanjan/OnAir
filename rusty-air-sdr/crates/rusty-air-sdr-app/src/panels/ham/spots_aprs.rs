// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `ham_spots` and `ham_aprs`: DX spots with the cluster, and APRS.

use super::*;

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub(super) struct SpotSettings {
    host: String,
    port: u16,
    band: String,
    mode: String,
}

impl Default for SpotSettings {
    fn default() -> Self {
        SpotSettings {
            host: "dxc.nc7j.com".into(),
            port: 7373,
            band: String::new(),
            mode: String::new(),
        }
    }
}

#[derive(Default)]
pub(super) struct SpotsPanel {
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
        "DX cluster"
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
            let name_lbl = ui.label("Cluster");
            ui.add(egui::TextEdit::singleline(&mut self.s.host).desired_width(140.0)).labelled_by(name_lbl.id);
            ui.add(egui::DragValue::new(&mut self.s.port));
            if self.client.is_none() {
                let call = cx.station.callsign.clone();
                if ui
                    .button("Connect")
                    .on_hover_text("Connects to the cluster with your call sign")
                    .clicked()
                {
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
            let name_lbl = ui.label("Band");
            ui.add(egui::TextEdit::singleline(&mut self.s.band).desired_width(50.0)).labelled_by(name_lbl.id);
            let name_lbl = ui.label("Mode");
            ui.add(egui::TextEdit::singleline(&mut self.s.mode).desired_width(50.0)).labelled_by(name_lbl.id);
            if crate::widgets::act_button(ui, "Clear", !self.book.rows().is_empty(), crate::widgets::NOTHING_YET).clicked() {
                self.book.clear();
            }
        });
        let rows = self.book.filter(&self.s.band, &self.s.mode, 0);
        let mut tune = None;
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                egui::Grid::new("ham_spots_grid")
                    .striped(true)
                    .show(ui, |ui| {
                        for r in rows.iter().take(500) {
                            let s = &r.s;
                            ui.label(hhmm(s.utc));
                            if ui
                                .link(format!("{:.1}", s.freq_hz / 1e3))
                                .on_hover_text("Tune")
                                .clicked()
                            {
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
pub(super) enum AprsTab {
    #[default]
    Stations,
    Weather,
    Messages,
}

#[derive(Default)]
pub(super) struct AprsPanel {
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
            ui.selectable_value(
                &mut self.tab,
                AprsTab::Stations,
                format!("Stations ({})", self.board.stations.len()),
            );
            ui.selectable_value(&mut self.tab, AprsTab::Weather, "Weather");
            ui.selectable_value(
                &mut self.tab,
                AprsTab::Messages,
                format!("Messages ({})", self.board.messages.list().len()),
            );
            ui.label(format!("{} packets", self.board.packets));
            if crate::widgets::act_button(ui, "Clear", self.board.packets > 0 || !self.board.stations.is_empty(), crate::widgets::NOTHING_YET).clicked() {
                self.board.clear();
            }
        });
        ui.separator();
        let me = cx.station.position;
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| match self.tab {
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
                    egui::Grid::new("ham_aprs_msg")
                        .striped(true)
                        .show(ui, |ui| {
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
