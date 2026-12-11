// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The aviation, marine and IoT pages of Tools > Insights (port of
//! `aviationTab`, `marineTab` and `iotTab` of `app/panels/insight_ui.cpp`):
//! thermals, the HFDL propagation map, AIS ducting, the NAVTEX warnings in
//! force, the mesh census, LoRaWAN health and the user's own water meters.

use super::utc_text;
use egui::{Color32, Sense, Ui, vec2};
use rusty_air_sdr_tools::insight::field::{Field, HfdlPropagation};
use rusty_air_sdr_tools::insight::{bearing_deg, compass8, distance_km};

/// The files of the field analysers in the data folder.
pub(super) const KEPT_FILES: [&str; 3] = ["hfdl_prop.txt", "navtex_force.txt", "water_meters.txt"];

fn range_text(home: Option<(f64, f64)>, lat: f64, lon: f64, digits: usize) -> Option<String> {
    let (hla, hlo) = home?;
    Some(format!("{:.digits$} km {}", distance_km(hla, hlo, lat, lon), compass8(bearing_deg(hla, hlo, lat, lon))))
}

pub(super) fn aviation(ui: &mut Ui, f: &Field, now: f64) {
    ui.strong("Thermals (FLARM, OGN): last 30 minutes");
    let th = f.thermals.active(now, 1800.0);
    if th.is_empty() {
        ui.weak("None yet: a thermal is a glider that circles and climbs.");
    } else {
        egui::ScrollArea::vertical().id_salt("ins_therm").max_height(160.0).show(ui, |ui| {
            egui::Grid::new("ins_therm_g").striped(true).num_columns(5).show(ui, |ui| {
                for h in ["Climb", "Altitude band", "Gliders", "Where", "Last used (UTC)"] {
                    ui.strong(h);
                }
                ui.end_row();
                for t in &th {
                    ui.label(format!("{:.1} m/s", t.climb_ms));
                    ui.label(format!("{:.0} - {:.0} m", t.base_m, t.top_m));
                    ui.label(t.aircraft.len().to_string());
                    ui.label(range_text(f.home(), t.lat, t.lon, 1).unwrap_or_else(|| format!("{:.4} {:.4}", t.lat, t.lon)));
                    ui.label(utc_text(t.last_t, false));
                    ui.end_row();
                }
            });
        });
    }
    ui.separator();
    ui.strong("HFDL propagation: share of squitters heard per UTC hour");
    let ids = f.hfdl.stations();
    if ids.is_empty() {
        ui.weak("No HFDL ground station heard yet. Learned over days; kept between runs.");
    } else {
        let hour = HfdlPropagation::hour_of(now);
        let bf = f.hfdl.best_frequency(hour);
        if bf.khz > 0 {
            ui.label(format!("Best frequency this hour: {} kHz ({:.1} stations' worth of squitters)", bf.khz, bf.rate));
        }
        egui::ScrollArea::vertical().id_salt("ins_hfdl").max_height(220.0).show(ui, |ui| {
            egui::Grid::new("ins_hfdl_g").striped(true).num_columns(4).show(ui, |ui| {
                for h in ["Station", "Distance", "Best now", "00 - 23 UTC"] {
                    ui.strong(h);
                }
                ui.end_row();
                for id in ids {
                    ui.label(f.hfdl_name(id));
                    match f.hfdl_position(id).and_then(|(la, lo)| range_text(f.home(), la, lo, 0)) {
                        Some(t) => ui.label(t),
                        None => ui.weak("-"),
                    };
                    let b = f.hfdl.best(id, hour);
                    if b.khz > 0 {
                        ui.label(format!("{} kHz {:.0} %", b.khz, b.rate * 100.0));
                    } else {
                        ui.weak("-");
                    }
                    hour_cells(ui, &f.hfdl, id, hour);
                    ui.end_row();
                }
            });
        });
    }
    ui.weak("Manoeuvre alerts (emergency squawks, steep descents and climbs, sharp turns, go-arounds) appear under Findings.");
}

/// One cell per hour: the best rate on any frequency. Brighter = more
/// squitters heard. The cell of this hour has a frame.
fn hour_cells(ui: &mut Ui, p: &HfdlPropagation, id: u32, hour: u8) {
    let (w, h) = (9.0, ui.text_style_height(&egui::TextStyle::Body));
    let (rect, _) = ui.allocate_exact_size(vec2(24.0 * w, h), Sense::hover());
    let frame = ui.visuals().strong_text_color();
    for hr in 0..24u8 {
        let rate = p.best(id, hr).rate;
        let min = rect.min + vec2(f32::from(hr) * w, 0.0);
        let cell = egui::Rect::from_min_size(min, vec2(w - 1.0, h));
        let fill = if rate > 0.0 {
            Color32::from_rgba_unmultiplied(60, 200, 120, (60.0 + 195.0 * rate.min(1.0)) as u8)
        } else {
            Color32::from_rgba_unmultiplied(128, 128, 128, 40)
        };
        ui.painter().rect_filled(cell, 0.0, fill);
        if hr == hour {
            ui.painter().rect_stroke(cell, 0.0, egui::Stroke::new(1.0, frame), egui::StrokeKind::Inside);
        }
    }
}

pub(super) fn marine(ui: &mut Ui, f: &mut Field, now: f64) {
    ui.strong("AIS ducting");
    let d = &mut f.ducting;
    if !d.has_home() {
        ui.weak("Set the station position (File > Station) to measure AIS ranges.");
    } else {
        ui.label(format!(
            "Normal range {:.0} km ({} samples), ducting beyond {:.0} km, farthest ever {:.0} km",
            d.normal_km(),
            d.learned(),
            d.threshold_km(),
            d.record_km()
        ));
        if d.active() {
            let text = format!("Ducting now, since {} UTC", utc_text(d.active_since(), false));
            ui.colored_label(Color32::from_rgb(230, 170, 40), text);
            for v in d.far_vessels(now) {
                ui.label(format!("• MMSI {:09}  {:.0} km", v.mmsi, v.km));
            }
        } else {
            ui.weak("No ducting now.");
        }
    }
    ui.separator();
    ui.strong("NAVTEX warnings in force");
    let stations = f.navtex.stations();
    if stations.is_empty() {
        ui.weak("None: warnings are kept from the NAVTEX messages decoded, until cancelled or expired.");
    }
    egui::ScrollArea::vertical().id_salt("ins_navtex").show(ui, |ui| {
        for c in stations {
            egui::CollapsingHeader::new(format!("Station {c}")).id_salt(("ins_navtex_st", c)).default_open(true).show(ui, |ui| {
                for w in f.navtex.in_force(c) {
                    ui.horizontal(|ui| {
                        ui.label(format!("• {}  {}", w.header, w.title)).on_hover_text(&w.text);
                        if let Some(e) = w.expires {
                            ui.weak(format!("until {} UTC", utc_text(e as f64, true)));
                        }
                    });
                }
            });
        }
    });
}

pub(super) fn iot(ui: &mut Ui, f: &mut Field, now: f64) {
    egui::ScrollArea::vertical().id_salt("ins_iot").show(ui, |ui| {
        mesh(ui, f, now);
        ui.separator();
        lorawan(ui, f, now);
        ui.separator();
        meters(ui, f, now);
    });
}

fn mesh(ui: &mut Ui, f: &Field, now: f64) {
    ui.strong("Mesh census (Meshtastic, MeshCore, LoRa APRS, MeshCom)");
    let m = &f.mesh;
    if m.packets() == 0 {
        ui.weak("No mesh packet yet.");
        return;
    }
    let nodes = m.nodes();
    ui.label(format!(
        "{} nodes ({} in the last hour), {} packets, channel use {:.1} % in the last hour",
        nodes.len(),
        m.active_nodes(now, 3600.0),
        m.packets(),
        m.utilisation(now)
    ));
    let roles: Vec<String> = m.roles().iter().map(|(k, v)| format!("{k} {v}")).collect();
    ui.label(format!("Roles: {}", roles.join(", ")));
    let hops: Vec<String> = m.hops().iter().enumerate().filter(|x| *x.1 > 0).map(|(i, n)| format!("{i}: {n}")).collect();
    ui.label(format!("Hops (packets): {}", hops.join(", ")));
    let busy: Vec<String> = m.busiest_hours(3).iter().map(|(h, c)| format!("{h:02}:00 ({c})")).collect();
    ui.label(format!("Busiest hours (UTC): {}", busy.join(", ")));
    egui::ScrollArea::vertical().id_salt("ins_census").max_height(160.0).show(ui, |ui| {
        egui::Grid::new("ins_census_g").striped(true).num_columns(5).show(ui, |ui| {
            for h in ["Node", "Role", "Fewest hops", "Packets", "Airtime"] {
                ui.strong(h);
            }
            ui.end_row();
            for x in nodes.iter().take(500) {
                ui.label(&x.id);
                ui.label(if x.role.is_empty() { "-" } else { &x.role });
                ui.label(x.min_hops.map_or("-".to_string(), |h| h.to_string()));
                ui.label(x.packets.to_string());
                ui.label(format!("{:.1} s", x.airtime_sec));
                ui.end_row();
            }
        });
    });
}

fn lorawan(ui: &mut Ui, f: &Field, now: f64) {
    ui.strong("LoRaWAN health");
    let lw = &f.lorawan;
    let hours = lw.hours();
    let Some(last) = hours.last() else {
        ui.weak("No LoRaWAN frame yet (the LoRaWAN modes).");
        return;
    };
    ui.label(format!(
        "This hour: {} join requests, {} join accepts, {} uplinks, {} downlinks",
        last.join_req, last.join_acc, last.up, last.down
    ));
    let mix = lw.sf_mix(now, 24);
    let sf: Vec<String> = mix
        .iter()
        .enumerate()
        .filter(|x| *x.1 > 0.005)
        .map(|(i, v)| if i == 0 { format!("FSK {:.0} %", v * 100.0) } else { format!("SF{i} {:.0} %", v * 100.0) })
        .collect();
    ui.label(format!("Spreading factors, last 24 h: {}", sf.join(", ")));
    for d in lw.devices().iter().filter(|d| d.frames + d.lost >= 10).take(10) {
        ui.label(format!(
            "• {}: {:.0} % lost ({} of {}), {} repeats, {} restarts",
            d.id,
            d.loss_pct(),
            d.lost,
            d.frames + d.lost,
            d.repeats,
            d.restarts
        ));
    }
}

fn meters(ui: &mut Ui, f: &mut Field, now: f64) {
    ui.strong("My water meters (wireless M-Bus)");
    if f.meters().is_empty() {
        ui.weak("No water meter heard yet (mode Wireless M-Bus meters). Mark your own meter here to check it for leaks.");
        return;
    }
    let seen: Vec<(String, f64, bool)> = f.meters().iter().map(|(k, m)| (k.clone(), m.litres, m.mine)).collect();
    for (key, litres, was_mine) in seen {
        let mut mine = was_mine;
        ui.horizontal(|ui| {
            ui.checkbox(&mut mine, format!("{key}: {litres:.0} L on the register"))
                .on_hover_text("This is my meter: check it for leaks. Only the meters that you mark are followed.");
            let Some(w) = f.leak_checks().get(&key) else { return };
            let day = (now as i64 + w.tz_offset_sec).div_euclid(86400);
            let lph = |x: Option<f64>| x.map_or("-".to_string(), |v| format!("{v:.1} L/h"));
            ui.weak(format!(
                "last night {}, usual {}; {:.0} h since the water last stood still",
                lph(w.nights().values().next_back().copied()),
                lph(w.baseline_lph(day + 1)),
                w.hours_since_quiet(now as i64)
            ));
        });
        if mine != was_mine {
            f.set_my_meter(&key, mine);
        }
    }
}
