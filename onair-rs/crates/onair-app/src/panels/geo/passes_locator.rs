// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Satellite passes with Doppler, and the locator.

use super::*;

#[derive(Serialize, Deserialize, Clone)]
#[serde(default)]
pub(super) struct PassSettings {
    /// The elements the user loaded (TLE text), kept with the settings.
    tle_text: String,
    min_peak_deg: f64,
    hours: f64,
    /// Downlink frequency per NORAD number, Hz.
    downlinks: Vec<(u64, f64)>,
    on_map: Vec<u64>,
    selected: Option<u64>,
}

impl Default for PassSettings {
    fn default() -> Self {
        PassSettings {
            tle_text: String::new(),
            min_peak_deg: 10.0,
            hours: 24.0,
            downlinks: passes::DOWNLINKS.iter().map(|d| (d.1, d.2)).collect(),
            on_map: Vec::new(),
            selected: None,
        }
    }
}

pub(super) struct PassesPanel {
    pub(super) sh: SharedRc,
    s: PassSettings,
    paste: String,
    list: Vec<passes::Pass>,
    list_for: Option<(u64, f64, f64, f64)>,
    follower: Option<DopplerFollower>,
    message: String,
    /// The one-radio plan of the satellites on the map (made on request).
    plan: Option<onair_geo::sched::SchedPlan>,
}

impl PassesPanel {
    pub(super) fn new(sh: SharedRc) -> Self {
        PassesPanel {
            sh,
            s: PassSettings::default(),
            paste: String::new(),
            list: Vec::new(),
            list_for: None,
            follower: None,
            message: String::new(),
            plan: None,
        }
    }

    pub(super) fn load_text(&mut self, text: &str) {
        let v = passes::parse_tle_text(text);
        self.message = format!("{} satellites read.", v.len());
        if !v.is_empty() {
            self.s.tle_text = text.chars().take(4_000_000).collect();
        }
        let mut sh = self.sh.borrow_mut();
        sh.sats = v;
        sh.sats_on_map = self.s.on_map.iter().copied().collect();
        self.list_for = None;
    }

    /// One radio for the satellites ticked for the map: which passes it
    /// can take without overlap (see `onair_geo::sched`).
    pub(super) fn plan_ui(&mut self, ui: &mut Ui, o: &Observer, now: f64) {
        use onair_geo::sched;
        ui.collapsing("Plan for one radio (the satellites on the map)", |ui| {
            if ui.button("Make the plan").clicked() {
                let sh = self.sh.borrow();
                let mut v = Vec::new();
                for (i, s) in sh.sats.iter().enumerate() {
                    if !self.s.on_map.contains(&s.norad) {
                        continue;
                    }
                    let t1 = now + self.s.hours * 3600.0;
                    for pass in passes::find_passes(s, o, now, t1, 0.0) {
                        v.push(sched::SchedPass {
                            sat: i,
                            priority: 0,
                            pass,
                        });
                    }
                }
                let prm = sched::SchedParams {
                    min_el_deg: self.s.min_peak_deg,
                    ..Default::default()
                };
                self.plan = Some(sched::plan_passes(&v, &[], now, &prm));
            }
            let Some(plan) = &self.plan else { return };
            let sh = self.sh.borrow();
            let name = |i: usize| sh.sats.get(i).map(|s| s.name.as_str()).unwrap_or("?");
            egui::Grid::new("geo-plan-grid")
                .striped(true)
                .show(ui, |ui| {
                    for h in ["Satellite", "From (UTC)", "To", "Max el", "Note"] {
                        ui.strong(h);
                    }
                    ui.end_row();
                    for s in &plan.slots {
                        ui.label(name(s.sp.sat));
                        ui.label(utc_hms(s.start));
                        ui.label(utc_hms(s.end));
                        ui.label(format!("{:.0}°", s.sp.pass.max_el_deg));
                        ui.label(if s.trimmed { "part of the pass" } else { "" });
                        ui.end_row();
                    }
                    for d in &plan.dropped {
                        ui.weak(name(d.sp.sat));
                        ui.weak(utc_hms(d.sp.pass.aos));
                        ui.weak(utc_hms(d.sp.pass.los));
                        ui.weak(format!("{:.0}°", d.sp.pass.max_el_deg));
                        ui.weak(format!("not taken: {}", d.why.text()));
                        ui.end_row();
                    }
                });
        });
    }

    pub(super) fn downlink(&self, norad: u64) -> Option<f64> {
        self.s.downlinks.iter().find(|d| d.0 == norad).map(|d| d.1)
    }
}

pub(super) fn observer(cx: &PanelCtx<'_>) -> Option<Observer> {
    cx.station.position.map(|(la, lo)| Observer {
        lat_deg: la,
        lon_deg: lo,
        alt_km: cx.station.altitude_m / 1000.0,
    })
}

impl Panel for PassesPanel {
    fn id(&self) -> &'static str {
        "geo_passes"
    }
    fn title(&self) -> &str {
        "Satellite passes"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Map
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        // Doppler following runs also while the window is closed
        let (Some(f), Some(o), Some(sel)) = (self.follower.as_mut(), observer(cx), self.s.selected)
        else {
            return;
        };
        let sh = self.sh.borrow();
        let Some(s) = sh.sats.iter().find(|s| s.norad == sel) else {
            return;
        };
        let now = now_unix();
        if passes::look_at(s, &o, now).is_some_and(|l| l.el_deg > -1.0)
            && let Some(hz) = f.step(s, &o, now)
        {
            cx.tune(Some(hz - cx.offset), None);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            if ui.button("Open TLE file…").clicked()
                && let Some(p) = rfd::FileDialog::new()
                    .add_filter("Elements", &["txt", "tle", "3le"])
                    .pick_file()
            {
                match std::fs::read(&p) {
                    Ok(b) if b.len() <= 8_000_000 => self.load_text(&String::from_utf8_lossy(&b)),
                    Ok(_) => self.message = "The file is too large.".into(),
                    Err(e) => self.message = e.to_string(),
                }
            }
            ui.label(&self.message);
        });
        ui.collapsing("Paste elements", |ui| {
            ui.add(
                egui::TextEdit::multiline(&mut self.paste)
                    .desired_rows(3)
                    .hint_text("Name\n1 25544U ...\n2 25544 ..."),
            );
            if ui.button("Read").clicked() {
                let t = std::mem::take(&mut self.paste);
                self.load_text(&t);
            }
        });
        let Some(o) = observer(cx) else {
            ui.label("Set the station position (Station… in the top bar) to see passes.");
            return;
        };
        let now = now_unix();
        let sats: Vec<(u64, String, f64, f64)> = {
            let sh = self.sh.borrow();
            sh.sats
                .iter()
                .map(|s| {
                    (
                        s.norad,
                        s.name.clone(),
                        passes::tle_age_days(s, now),
                        s.period_min(),
                    )
                })
                .collect()
        };
        if sats.is_empty() {
            ui.label("No elements loaded. Open a TLE file (for example from celestrak.org) or paste the lines.");
            return;
        }
        ui.horizontal(|ui| {
            ui.label("Peak at least");
            ui.add(
                egui::DragValue::new(&mut self.s.min_peak_deg)
                    .range(0.0..=90.0)
                    .suffix("°"),
            );
            ui.label("Next");
            ui.add(
                egui::DragValue::new(&mut self.s.hours)
                    .range(1.0..=240.0)
                    .suffix(" h"),
            );
        });
        egui::ScrollArea::vertical()
            .id_salt("geo-sats")
            .max_height(140.0)
            .show(ui, |ui| {
                egui::Grid::new("geo-sat-grid")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("Satellite");
                        ui.strong("Az");
                        ui.strong("El");
                        ui.strong("Elements");
                        ui.strong("Map");
                        ui.end_row();
                        let sh = self.sh.borrow();
                        for (norad, name, age, _) in &sats {
                            let s = sh.sats.iter().find(|s| s.norad == *norad);
                            let look = s.and_then(|s| passes::look_at(s, &o, now));
                            if ui
                                .selectable_label(self.s.selected == Some(*norad), name)
                                .clicked()
                            {
                                self.s.selected = Some(*norad);
                                self.follower = None;
                                self.list_for = None;
                            }
                            match look {
                                Some(l) => {
                                    ui.label(format!("{:.0}°", l.az_deg));
                                    ui.label(format!("{:.0}°", l.el_deg));
                                }
                                None => {
                                    ui.label("--");
                                    ui.label("--");
                                }
                            }
                            let fresh = passes::tle_freshness(*age);
                            ui.label(format!("{age:.1} d ({fresh:?})"));
                            let mut on = self.s.on_map.contains(norad);
                            if ui.checkbox(&mut on, "").changed() {
                                self.s.on_map.retain(|n| n != norad);
                                if on {
                                    self.s.on_map.push(*norad);
                                }
                            }
                            ui.end_row();
                        }
                    });
            });
        self.sh.borrow_mut().sats_on_map = self.s.on_map.iter().copied().collect();
        self.plan_ui(ui, &o, now);
        let Some(sel) = self.s.selected else { return };
        let key = (sel, self.s.min_peak_deg, self.s.hours, (now / 60.0).floor());
        if self.list_for != Some(key) {
            let sh = self.sh.borrow();
            self.list = sh
                .sats
                .iter()
                .find(|s| s.norad == sel)
                .map(|s| {
                    passes::find_passes_peak(
                        s,
                        &o,
                        now,
                        now + self.s.hours * 3600.0,
                        0.0,
                        self.s.min_peak_deg,
                    )
                })
                .unwrap_or_default();
            self.list_for = Some(key);
        }
        ui.separator();
        let mut f = self.downlink(sel).unwrap_or(0.0) / 1e6;
        ui.horizontal(|ui| {
            ui.label("Downlink");
            if ui
                .add(
                    egui::DragValue::new(&mut f)
                        .range(0.0..=100_000.0)
                        .speed(0.001)
                        .max_decimals(6)
                        .suffix(" MHz"),
                )
                .changed()
            {
                self.s.downlinks.retain(|d| d.0 != sel);
                if f > 0.0 {
                    self.s.downlinks.push((sel, f * 1e6));
                }
                self.follower = None;
            }
        });
        if f > 0.0 {
            let sh = self.sh.borrow();
            if let Some(l) = sh
                .sats
                .iter()
                .find(|s| s.norad == sel)
                .and_then(|s| passes::look_at(s, &o, now))
            {
                let d = passes::doppler_hz(f * 1e6, l.range_rate_kms);
                ui.label(format!(
                    "Now: azimuth {:.1}°, elevation {:.1}°, range {:.0} km, Doppler {:+.0} Hz",
                    l.az_deg, l.el_deg, l.range_km, d
                ));
            }
            drop(sh);
            let mut on = self.follower.is_some();
            if ui
                .checkbox(
                    &mut on,
                    "Follow the Doppler shift (retunes the radio while the satellite is up)",
                )
                .changed()
            {
                self.follower = on.then(|| DopplerFollower::new(f * 1e6, 150.0));
            }
            if ui.button("Tune to the downlink").clicked() {
                cx.tune(Some(f * 1e6), Some(0.0));
            }
        }
        ui.label("Passes (UTC):");
        egui::ScrollArea::vertical()
            .id_salt("geo-passes")
            .show(ui, |ui| {
                egui::Grid::new("geo-pass-grid")
                    .striped(true)
                    .show(ui, |ui| {
                        for h in [
                            "Rise", "Peak", "Set", "Max el", "Rise az", "Set az", "Length",
                        ] {
                            ui.strong(h);
                        }
                        ui.end_row();
                        for p in &self.list {
                            let day = ((p.aos - now) / 86400.0).floor();
                            let tag = if day >= 1.0 {
                                format!(" +{day:.0}d")
                            } else {
                                String::new()
                            };
                            ui.label(format!("{}{tag}", utc_hms(p.aos)));
                            ui.label(utc_hms(p.tca));
                            ui.label(utc_hms(p.los));
                            ui.label(format!("{:.0}°", p.max_el_deg));
                            ui.label(format!("{:.0}°", p.aos_az_deg));
                            ui.label(format!("{:.0}°", p.los_az_deg));
                            ui.label(format!("{:.0} min", p.duration() / 60.0));
                            ui.end_row();
                        }
                    });
            });
        ui.ctx()
            .request_repaint_after(std::time::Duration::from_secs(1));
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<PassSettings>(saved) {
            self.s = s;
            let t = self.s.tle_text.clone();
            if !t.is_empty() {
                self.load_text(&t);
            }
        }
    }
}

// ------------------------------------------------------------------ locator

#[derive(Default)]
pub(super) struct LocatorPanel {
    text: String,
}

impl Panel for LocatorPanel {
    fn id(&self) -> &'static str {
        "geo_locator"
    }
    fn title(&self) -> &str {
        "Locator and distance"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Map
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.label("A locator (KO24pq) or a position (54.687 25.280, 54°41'13\"N 25°16'48\"E):");
        ui.text_edit_singleline(&mut self.text);
        match onair_geo::parse_position(&self.text) {
            Some((la, lo)) => {
                egui::Grid::new("geo-loc").num_columns(2).show(ui, |ui| {
                    ui.label("Position");
                    ui.monospace(format!("{la:.5}, {lo:.5}"));
                    ui.end_row();
                    ui.label("");
                    ui.monospace(format!("{}  {}", to_dms(la, true), to_dms(lo, false)));
                    ui.end_row();
                    ui.label("Locator");
                    ui.monospace(to_locator(la, lo, 8));
                    ui.end_row();
                    if let Some((sla, slo)) = cx.station.position {
                        let (km, brg) = great_circle(sla, slo, la, lo);
                        let (_, back) = great_circle(la, lo, sla, slo);
                        let g = onair_geo::kin::geodesic_inverse(sla, slo, la, lo);
                        ui.label("From the station");
                        ui.monospace(format!(
                            "{km:.1} km ({:.1} km on WGS-84), bearing {brg:.1}°, back {back:.1}°",
                            g.dist_m / 1000.0
                        ));
                        ui.end_row();
                        ui.label("Long path");
                        ui.monospace(format!(
                            "{:.1} km, bearing {:.1}°",
                            40_030.2 - km,
                            (brg + 180.0) % 360.0
                        ));
                        ui.end_row();
                    }
                });
                if ui.button("Set as the station position").clicked() {
                    cx.set_station(cx.station.clone().at(la, lo));
                }
            }
            None if self.text.trim().is_empty() => {}
            None => {
                ui.colored_label(
                    Color32::from_rgb(180, 60, 0),
                    "Not a locator or a position.",
                );
            }
        }
        if let Some(l) = cx.station.locator() {
            ui.separator();
            ui.label(format!("Station locator: {l}"));
        }
    }
}
