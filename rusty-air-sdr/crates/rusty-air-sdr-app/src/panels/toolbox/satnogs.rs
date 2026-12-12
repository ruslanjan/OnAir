// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Map > SatNOGS transmitters (port of `app/panels/satnogs_ui.cpp`): the
//! public SatNOGS DB list of satellite transmitters, with filters, a Tune
//! button per row (the downlink, and the mode that fits) and the next pass
//! when orbital elements are given. "Refresh" downloads the two public
//! lists from db.satnogs.org (read only, on the user's click only; no RustyAirSDR
//! server is used). The lists can also be imported from files.

use super::now_unix;
use crate::panels::{Panel, PanelCtx, PanelGroup};
use egui::Ui;
use rusty_air_sdr_core::ModeId;
use rusty_air_sdr_geo::passes::{Observer, Satellite, find_passes, parse_tle_text};
use rusty_air_sdr_geo::satnogs::{MAX_FILE, SatnogsFilter, SatnogsTx, mode_for, parse_satellites, parse_transmitters};
use rusty_air_sdr_geo::satnogs_fetch::{self, cache_stale};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, TryRecvError, channel};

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
    /// When the kept transmitter list was written, Unix seconds (0 = no list).
    pub(super) fetched_at: f64,
    /// The answer of a running refresh.
    job: Option<Receiver<Result<usize, String>>>,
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
            fetched_at: 0.0,
            job: None,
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
        let written = std::fs::metadata(self.dir.join("transmitters.json")).and_then(|m| m.modified()).ok();
        self.fetched_at = match written.and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok()) {
            Some(d) if !self.all.is_empty() => d.as_secs_f64(),
            _ => 0.0,
        };
    }

    /// Start the download of the two lists on a thread (one at a time).
    pub(super) fn start_refresh(&mut self, get: fn(&str) -> Result<Vec<u8>, String>) {
        if self.job.is_some() {
            return;
        }
        let (tx, rx) = channel();
        let dir = self.dir.clone();
        let run = move || {
            let _ = tx.send(satnogs_fetch::refresh(&dir, &get));
        };
        if std::thread::Builder::new().name("satnogs-refresh".into()).spawn(run).is_ok() {
            self.job = Some(rx);
            self.note = "Downloading...".into();
        } else {
            self.note = "Download failed: could not start the download".into();
        }
    }

    /// Take the answer of the refresh when it is ready. True while it runs.
    pub(super) fn poll_refresh(&mut self) -> bool {
        let Some(rx) = &self.job else { return false };
        let r = match rx.try_recv() {
            Ok(r) => r,
            Err(TryRecvError::Empty) => return true,
            Err(TryRecvError::Disconnected) => Err("the download stopped".into()),
        };
        self.job = None;
        match r {
            Ok(n) => {
                self.load_cache();
                self.note = format!("{n} transmitters");
            }
            Err(e) => self.note = format!("Download failed: {e}"),
        }
        false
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
        if let Some(p) = crate::filedlg::FileDialog::new().add_filter("List", ext).pick_file() {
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
        let busy = self.poll_refresh();
        let now = now_unix();
        ui.horizontal_wrapped(|ui| {
            let hint = "Downloads the public SatNOGS DB lists (db.satnogs.org, read only, nothing is sent). Kept for 24 hours.";
            if ui.add_enabled(!busy, egui::Button::new("Refresh")).on_hover_text(hint).clicked() {
                self.start_refresh(satnogs_fetch::get);
            }
            if busy {
                ui.spinner();
                ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
            }
            if self.fetched_at > 0.0 {
                ui.weak(format!("list age {} h", ((now - self.fetched_at).max(0.0) / 3600.0) as u64));
            }
            ui.separator();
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
        if self.all.is_empty() && !busy && self.note.is_empty() {
            ui.weak("Press Refresh to download the lists, or import the files of the SatNOGS DB API.");
        } else if !busy && cache_stale(now, self.fetched_at) && !self.all.is_empty() {
            ui.weak("The lists are more than 24 hours old. Press Refresh for new lists.");
        }
        if !self.note.is_empty() {
            ui.label(&self.note);
        }
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.f.alive_only, "Alive only");
            ui.add(egui::DragValue::new(&mut self.f.min_mhz).range(0.0..=100_000.0).prefix("from ").suffix(" MHz"));
            ui.add(egui::DragValue::new(&mut self.f.max_mhz).range(0.0..=100_000.0).prefix("to ").suffix(" MHz"));
            let name_lbl = ui.label("Mode");
            ui.add(egui::TextEdit::singleline(&mut self.f.mode_text).desired_width(80.0)).labelled_by(name_lbl.id);
            let name_lbl = ui.label("Satellite");
            ui.add(egui::TextEdit::singleline(&mut self.f.text).desired_width(120.0)).labelled_by(name_lbl.id);
        });
        let shown: Vec<usize> = (0..self.all.len()).filter(|&i| self.all[i].down_hz > 0.0 && self.f.matches(&self.all[i])).collect();
        ui.weak(format!("{} / {}", shown.len(), self.all.len()));
        if cx.station.position.is_none() {
            ui.weak("Set the station position (File > Station) to see the next passes.");
        }
        let (pos, alt) = (cx.station.position, cx.station.altitude_m);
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
