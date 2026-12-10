// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Map > SatNOGS transmitters (port of `app/panels/satnogs_ui.cpp`): the
//! public SatNOGS DB list of satellite transmitters, with filters, a Tune
//! button per row (the downlink, and the mode that fits) and the next pass
//! when orbital elements are given. Offline: the user imports the JSON
//! files of the SatNOGS DB API; this window never downloads anything.

use super::now_unix;
use crate::panels::{Panel, PanelCtx, PanelGroup};
use egui::Ui;
use onair_core::ModeId;
use onair_geo::passes::{Observer, Satellite, find_passes, parse_tle_text};
use onair_geo::satnogs::{MAX_FILE, SatnogsFilter, SatnogsTx, mode_for, parse_satellites, parse_transmitters};
use std::collections::HashMap;
use std::path::{Path, PathBuf};

pub(super) const TX_URL: &str = "https://db.satnogs.org/api/transmitters/?format=json";
pub(super) const SAT_URL: &str = "https://db.satnogs.org/api/satellites/?format=json";

/// Seconds that a computed next pass is kept.
const PASS_KEEP_SEC: f64 = 600.0;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(super) struct NextPass {
    pub(super) aos: f64,
    pub(super) max_el: f64,
}

pub(crate) struct SatnogsPanel {
    dir: PathBuf,
    pub(super) all: Vec<SatnogsTx>,
    pub(super) f: SatnogsFilter,
    pub(super) note: String,
    loaded: bool,
    sats: HashMap<u64, Satellite>,
    /// NORAD -> (computed at, position, next pass).
    next: HashMap<u64, NextInfo>,
}

/// When it was computed, the position and the next pass.
type NextInfo = (f64, Option<(f64, f64)>, Option<NextPass>);

fn read_limited(p: &Path) -> Result<String, String> {
    let len = std::fs::metadata(p).map_err(|e| e.to_string())?.len();
    if len > MAX_FILE as u64 {
        return Err("the file is too large".into());
    }
    std::fs::read_to_string(p).map_err(|e| e.to_string())
}

impl SatnogsPanel {
    pub(crate) fn new(data_dir: PathBuf) -> Self {
        SatnogsPanel {
            dir: data_dir.join("satnogs"),
            all: Vec::new(),
            f: SatnogsFilter::default(),
            note: String::new(),
            loaded: false,
            sats: HashMap::new(),
            next: HashMap::new(),
        }
    }

    /// Read the lists and the elements kept in the data folder.
    pub(super) fn load_cache(&mut self) {
        self.loaded = true;
        let names = parse_satellites(&read_limited(&self.dir.join("satellites.json")).unwrap_or_default());
        self.all = parse_transmitters(&read_limited(&self.dir.join("transmitters.json")).unwrap_or_default(), &names).unwrap_or_default();
        let tle = read_limited(&self.dir.join("elements.txt")).unwrap_or_default();
        self.sats = parse_tle_text(&tle).into_iter().map(|s| (s.norad, s)).collect();
        self.next.clear();
    }

    /// Check a list file and keep a copy as `name` in the data folder.
    pub(super) fn import(&mut self, src: &Path, name: &str) {
        let text = match read_limited(src) {
            Ok(t) => t,
            Err(e) => {
                self.note = format!("Cannot read {}: {e}", src.display());
                return;
            }
        };
        let ok = match name {
            "satellites.json" => !parse_satellites(&text).is_empty(),
            "transmitters.json" => parse_transmitters(&text, &Default::default()).is_some_and(|v| !v.is_empty()),
            _ => !parse_tle_text(&text).is_empty(),
        };
        if !ok {
            self.note = format!("{} is not a SatNOGS list of this kind (or holds no entries).", src.display());
            return;
        }
        let _ = std::fs::create_dir_all(&self.dir);
        match std::fs::write(self.dir.join(name), text) {
            Ok(()) => {
                self.load_cache();
                self.note = format!("Imported. {} transmitters, {} satellites with elements.", self.all.len(), self.sats.len());
            }
            Err(e) => self.note = format!("Cannot save the list: {e}"),
        }
    }

    pub(super) fn next_pass(&mut self, norad: u64, pos: Option<(f64, f64)>, alt_m: f64, now: f64) -> Option<NextPass> {
        if let Some((at, p, n)) = self.next.get(&norad)
            && now - at < PASS_KEEP_SEC
            && *p == pos
        {
            return *n;
        }
        let n = match (self.sats.get(&norad), pos) {
            (Some(s), Some((lat, lon))) => {
                let o = Observer { lat_deg: lat, lon_deg: lon, alt_km: alt_m / 1000.0 };
                find_passes(s, &o, now, now + 86400.0, 5.0).first().map(|p| NextPass { aos: p.aos, max_el: p.max_el_deg })
            }
            _ => None,
        };
        self.next.insert(norad, (now, pos, n));
        n
    }

    /// Tune to the downlink, in the mode that fits (when there is one).
    pub(super) fn tune(t: &SatnogsTx, cx: &mut PanelCtx<'_>) {
        if let Some(m) = mode_for(&t.mode) {
            cx.set_mode(ModeId(m));
        }
        cx.tune(Some(t.down_hz), Some(0.0));
    }

    fn pick(&mut self, name: &str, ext: &[&str]) {
        if let Some(p) = rfd::FileDialog::new().add_filter("List", ext).pick_file() {
            self.import(&p, name);
        }
    }
}

impl Panel for SatnogsPanel {
    fn id(&self) -> &'static str {
        "toolbox_satnogs"
    }
    fn title(&self) -> &str {
        "SatNOGS transmitters"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Map
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        if !self.loaded {
            self.load_cache();
        }
        ui.horizontal_wrapped(|ui| {
            if ui.button("Import transmitters...").clicked() {
                self.pick("transmitters.json", &["json"]);
            }
            if ui.button("Import satellite names...").clicked() {
                self.pick("satellites.json", &["json"]);
            }
            if ui.button("Import orbital elements...").on_hover_text("TLE text, for the next pass of each satellite").clicked() {
                self.pick("elements.txt", &["txt", "tle", "3le"]);
            }
        });
        ui.weak(format!(
            "This window does not download anything. Save the SatNOGS DB lists with a web browser and import them:\n{TX_URL}\n{SAT_URL}"
        ));
        if !self.note.is_empty() {
            ui.label(&self.note);
        }
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.f.alive_only, "Alive only");
            ui.add(egui::DragValue::new(&mut self.f.min_mhz).range(0.0..=100_000.0).prefix("from ").suffix(" MHz"));
            ui.add(egui::DragValue::new(&mut self.f.max_mhz).range(0.0..=100_000.0).prefix("to ").suffix(" MHz"));
            ui.label("Mode");
            ui.add(egui::TextEdit::singleline(&mut self.f.mode_text).desired_width(80.0));
            ui.label("Satellite");
            ui.add(egui::TextEdit::singleline(&mut self.f.text).desired_width(120.0));
        });
        let shown: Vec<usize> = (0..self.all.len()).filter(|&i| self.all[i].down_hz > 0.0 && self.f.matches(&self.all[i])).collect();
        ui.weak(format!("{} / {}", shown.len(), self.all.len()));
        if cx.station.position.is_none() {
            ui.weak("Set the station position (File > Station) to see the next passes.");
        }
        let (pos, alt, now) = (cx.station.position, cx.station.altitude_m, now_unix());
        let mut tune = None;
        egui::ScrollArea::vertical().id_salt("satnogs_rows").show_rows(ui, 18.0, shown.len(), |ui, range| {
            egui::Grid::new("satnogs_g").striped(true).num_columns(7).show(ui, |ui| {
                for h in ["Satellite", "NORAD", "Downlink MHz", "Mode", "Baud", "Next pass", ""] {
                    ui.strong(h);
                }
                ui.end_row();
                for &i in &shown[range] {
                    let t = self.all[i].clone();
                    ui.label(&t.sat_name).on_hover_text(format!("{}\n{}", t.description, if t.alive { "alive" } else { &t.status }));
                    ui.label(t.norad.to_string());
                    ui.label(format!("{:.4}", t.down_hz / 1e6));
                    ui.label(&t.mode);
                    ui.label(if t.baud > 0.0 { format!("{}", t.baud) } else { String::new() });
                    match self.next_pass(t.norad, pos, alt, now) {
                        Some(n) => ui.label(format!("{} UTC  {:.0}°", super::utc_text(n.aos, false), n.max_el)),
                        None => ui.weak("-"),
                    };
                    let hint = if mode_for(&t.mode).is_some() {
                        "Tune, and open the mode that fits"
                    } else {
                        "Tune (there is no decoder for this mode)"
                    };
                    if ui.small_button("Tune").on_hover_text(hint).clicked() {
                        tune = Some(t);
                    }
                    ui.end_row();
                }
            });
        });
        if let Some(t) = tune {
            Self::tune(&t, cx);
        }
    }
}
