// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Airports and their airband channels.

use super::*;

pub(super) type DbSlot = std::sync::Arc<std::sync::OnceLock<&'static AirportDb>>;
/// The query, radius and home position that gave the current hits.
pub(super) type HitsKey = (String, f64, Option<(f64, f64)>);

pub(super) struct AirportsPanel {
    sh: SharedRc,
    query: String,
    radius_km: f64,
    hits: Vec<rusty_air_sdr_geo::airports::AirportHit>,
    hits_for: Option<HitsKey>,
    selected: Option<usize>,
    db: DbSlot,
    loading: bool,
}

impl AirportsPanel {
    pub(super) fn new(sh: SharedRc) -> Self {
        AirportsPanel {
            sh,
            query: String::new(),
            radius_km: 50.0,
            hits: Vec::new(),
            hits_for: None,
            selected: None,
            db: DbSlot::default(),
            loading: false,
        }
    }

    /// The table, read on a worker thread the first time (never on the UI thread).
    pub(super) fn db(&mut self) -> Option<&'static AirportDb> {
        if let Some(d) = self.db.get() {
            return Some(d);
        }
        if !self.loading {
            self.loading = true;
            let slot = self.db.clone();
            let _ = std::thread::Builder::new()
                .name("rusty-air-sdr-airports".into())
                .spawn(move || {
                    let _ = slot.set(AirportDb::builtin());
                });
        }
        None
    }
}

impl Panel for AirportsPanel {
    fn id(&self) -> &'static str {
        "geo_airports"
    }
    fn title(&self) -> &str {
        "Airports"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Map
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let Some(db) = self.db() else {
            ui.label("Reading the airport table…");
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
            return;
        };
        ui.horizontal(|ui| {
            ui.label("Search");
            ui.text_edit_singleline(&mut self.query).on_hover_text(
                "ICAO or IATA code, name or city. Empty: airports near the station.",
            );
            ui.label("Near");
            ui.add(
                egui::DragValue::new(&mut self.radius_km)
                    .range(1.0..=1000.0)
                    .suffix(" km"),
            );
        });
        let from = cx.station.position;
        let key = (self.query.trim().to_owned(), self.radius_km, from);
        if self.hits_for.as_ref() != Some(&key) {
            self.hits = if key.0.is_empty() {
                from.map(|(la, lo)| db.nearby(la, lo, self.radius_km, 200, true))
                    .unwrap_or_default()
            } else {
                db.search(&key.0, 60, from, false)
            };
            self.hits_for = Some(key);
            self.sh.borrow_mut().airports_on_map = self.hits.iter().map(|h| h.index).collect();
        }
        if self.hits.is_empty() {
            ui.label(if from.is_none() && self.query.trim().is_empty() {
                "Type a code or a name (or set the station position to list the airports near it)."
            } else {
                "No airport found."
            });
        }
        egui::ScrollArea::vertical()
            .id_salt("geo-airports")
            .max_height(200.0)
            .show(ui, |ui| {
                for h in &self.hits {
                    let a = &db.all()[h.index];
                    let km = h.km.map(|k| format!("  {k:.0} km")).unwrap_or_default();
                    let t = format!("{}  {}  {}, {}{km}", a.icao, a.name, a.city, a.country);
                    if ui
                        .selectable_label(self.selected == Some(h.index), t)
                        .clicked()
                    {
                        self.selected = Some(h.index);
                    }
                }
            });
        let Some(a) = self.selected.and_then(|i| db.all().get(i)) else {
            return;
        };
        ui.separator();
        ui.horizontal(|ui| {
            ui.strong(format!("{} {}", a.icao, a.name));
            if ui.button("Show on the map").clicked() {
                self.sh.borrow_mut().goto = Some((a.lat, a.lon));
            }
        });
        ui.label(format!(
            "{}  {}, elevation {} ft",
            to_dms(a.lat, true),
            to_dms(a.lon, false),
            a.elev_ft
        ));
        for ch in airband_channels(a) {
            ui.horizontal(|ui| {
                ui.monospace(format!(
                    "{:.4} MHz{}",
                    ch.hz / 1e6,
                    if ch.is_833 { " (8.33)" } else { "" }
                ));
                ui.label(&ch.label);
                if ui.small_button("Tune").clicked() {
                    cx.set_mode(ModeId("airband"));
                    cx.tune(Some(ch.hz), Some(0.0));
                }
            });
        }
        let other: Vec<String> = a
            .freqs
            .iter()
            .filter(|f| !f.airband())
            .map(|f| format!("{} {:.3} MHz", f.kind, f64::from(f.khz) / 1000.0))
            .collect();
        if !other.is_empty() {
            ui.label(format!("Other: {}", other.join(", ")));
        }
        ui.small("OurAirports data (public domain). Can be out of date: not for navigation.");
    }
}
