// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The locator and distance window.

use super::*;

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
        let name_lbl = ui.label("A locator (KO24pq) or a position (54.687 25.280, 54°41'13\"N 25°16'48\"E):");
        ui.text_edit_singleline(&mut self.text).labelled_by(name_lbl.id);
        match rusty_air_sdr_geo::parse_position(&self.text) {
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
                        let g = rusty_air_sdr_geo::kin::geodesic_inverse(sla, slo, la, lo);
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
