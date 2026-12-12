// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools > Passive radar (port of `app/panels/passive_radar_ui.cpp`):
//! aircraft from the echoes of a broadcast transmitter, with the chain of
//! `rusty_air_sdr_tools::radar`. The source is the simulator (known targets), one
//! file of two interleaved channels, or two files (reference and
//! surveillance), cf32. Receive only: nothing is transmitted.

use crate::panels::{Panel, PanelCtx, PanelGroup};
use egui::{Color32, ColorImage, Pos2, Stroke, TextureHandle, TextureOptions, Ui, Vec2};
use rusty_air_sdr_tools::radar::{
    LatLon, PassiveRadar, PassiveSimConfig, PassiveSimSource, RadarConfig, RadarResult, SimTarget, Track, TwoChannel, TwoChannelFile,
    TwoFiles, bistatic_ellipse, distance_m, tracks_csv,
};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, sync_channel};

/// Lines kept in the Doppler waterfall.
const WATERFALL_ROWS: usize = 160;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub(super) enum SourceKind {
    #[default]
    Simulator,
    OneFile,
    TwoFiles,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct Saved {
    pub source: SourceKind,
    pub file_a: String,
    pub file_b: String,
    pub carrier_mhz: f64,
    /// The sample rate of the files, Hz.
    pub rate_hz: f64,
    pub taps: usize,
    pub nlms: bool,
    pub pfa_exp: i32,
    /// The illuminator (the transmitter).
    pub tx_lat: f64,
    pub tx_lon: f64,
}

impl Default for Saved {
    fn default() -> Self {
        Saved {
            source: SourceKind::Simulator,
            file_a: String::new(),
            file_b: String::new(),
            carrier_mhz: 100.0,
            rate_hz: 250e3,
            taps: 12,
            nlms: false,
            pfa_exp: -6,
            tx_lat: 0.0,
            tx_lon: 0.0,
        }
    }
}

/// One processed CPI, from the worker.
pub(super) struct Frame {
    pub res: RadarResult,
    pub tracks: Vec<Track>,
    pub time_s: f64,
}

enum Msg {
    Frame(Box<Frame>),
    End(String),
}

pub(crate) struct RadarPanel {
    pub(super) s: Saved,
    dir: PathBuf,
    rx: Option<Receiver<Msg>>,
    stop: Arc<AtomicBool>,
    pub(super) last: Option<Frame>,
    pub(super) fall: VecDeque<Vec<f32>>,
    pub(super) status: String,
    pub(super) frames: u64,
    map_tex: Option<TextureHandle>,
    fall_tex: Option<TextureHandle>,
}

/// The simulator scene of the window: two aircraft.
pub(super) fn sim_config(rate: f64, carrier: f64) -> PassiveSimConfig {
    PassiveSimConfig {
        sample_rate: rate,
        carrier_hz: carrier,
        targets: vec![
            SimTarget { range_m: 42e3, rate_mps: -150.0, level_db: -78.0 },
            SimTarget { range_m: 18e3, rate_mps: 90.0, level_db: -76.0 },
        ],
        seed: 41,
        ..Default::default()
    }
}

impl RadarPanel {
    pub(crate) fn new(dir: PathBuf) -> Self {
        RadarPanel {
            s: Saved::default(),
            dir,
            rx: None,
            stop: Arc::new(AtomicBool::new(false)),
            last: None,
            fall: VecDeque::new(),
            status: "Stopped".into(),
            frames: 0,
            map_tex: None,
            fall_tex: None,
        }
    }

    pub(super) fn running(&self) -> bool {
        self.rx.is_some()
    }

    pub(super) fn config(&self) -> RadarConfig {
        let rate = if self.s.source == SourceKind::Simulator { 250e3 } else { self.s.rate_hz.max(1e3) };
        RadarConfig::for_rate(
            self.s.carrier_mhz * 1e6,
            rate,
            self.s.taps.clamp(1, 64),
            self.s.nlms,
            10f64.powi(self.s.pfa_exp.clamp(-12, -2)),
        )
    }

    /// Open the source and start the worker. `pace`: the simulator runs at
    /// real time (files run as fast as they can).
    pub(super) fn start(&mut self, pace: bool) {
        self.stop_run();
        let cfg = self.config();
        let src: Box<dyn TwoChannel> = match self.s.source {
            SourceKind::Simulator => Box::new(PassiveSimSource::new(sim_config(cfg.caf.sample_rate, cfg.caf.carrier_hz))),
            SourceKind::OneFile => match TwoChannelFile::open(self.s.file_a.as_ref()) {
                Ok(f) => Box::new(f),
                Err(e) => return self.status = format!("Cannot open the file: {e}"),
            },
            SourceKind::TwoFiles => match TwoFiles::open(self.s.file_a.as_ref(), self.s.file_b.as_ref()) {
                Ok(f) => Box::new(f),
                Err(e) => return self.status = format!("Cannot open the files: {e}"),
            },
        };
        let (tx, rx) = sync_channel(2);
        let stop = Arc::new(AtomicBool::new(false));
        self.stop = stop.clone();
        self.rx = Some(rx);
        self.fall.clear();
        self.last = None;
        self.frames = 0;
        self.status = "Running".into();
        std::thread::Builder::new()
            .name("passive-radar".into())
            .spawn(move || {
                let mut src = src;
                let mut rad = PassiveRadar::new(cfg);
                let n = cfg.caf.cpi_samples();
                let cpi = n as f64 / cfg.caf.sample_rate;
                let t0 = std::time::Instant::now();
                let mut time_s = 0.0;
                while !stop.load(Ordering::Relaxed) {
                    let Some((r, s)) = src.read(n) else {
                        let _ = tx.send(Msg::End("End of the input".into()));
                        return;
                    };
                    if r.len() < n {
                        let _ = tx.send(Msg::End("End of the input".into()));
                        return;
                    }
                    let res = rad.process(&r, s, cpi);
                    time_s += cpi;
                    let f = Frame { res, tracks: rad.tracker().tracks().to_vec(), time_s };
                    if tx.send(Msg::Frame(Box::new(f))).is_err() {
                        return;
                    }
                    if pace {
                        let ahead = time_s - t0.elapsed().as_secs_f64();
                        if ahead > 0.0 {
                            std::thread::sleep(std::time::Duration::from_secs_f64(ahead));
                        }
                    }
                }
            })
            .expect("thread");
    }

    pub(super) fn stop_run(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if self.rx.take().is_some() {
            self.status = "Stopped".into();
        }
    }

    /// Take the frames of the worker.
    pub(super) fn poll(&mut self) {
        let Some(rx) = &self.rx else { return };
        let mut end = None;
        while let Ok(m) = rx.try_recv() {
            match m {
                Msg::Frame(f) => {
                    self.fall.push_front(f.res.doppler_row.clone());
                    self.fall.truncate(WATERFALL_ROWS);
                    self.frames += 1;
                    self.last = Some(*f);
                    self.map_tex = None;
                    self.fall_tex = None;
                }
                Msg::End(t) => end = Some(t),
            }
        }
        if let Some(t) = end {
            self.rx = None;
            self.status = t;
        }
    }

    pub(super) fn confirmed(&self) -> Vec<&Track> {
        self.last.as_ref().map(|f| f.tracks.iter().filter(|k| k.confirmed).collect()).unwrap_or_default()
    }

    fn export(&mut self) {
        let Some(f) = &self.last else { return };
        let p = self.dir.join("passive_radar_tracks.csv");
        let lambda = self.config().caf.lambda();
        let _ = std::fs::create_dir_all(&self.dir);
        self.status = match std::fs::write(&p, tracks_csv(&f.tracks, lambda)) {
            Ok(()) => format!("Saved {}", p.display()),
            Err(e) => format!("Cannot save: {e}"),
        };
    }
}

/// dB values to a colour image, scaled to the top 40 dB.
fn heat_image(w: usize, h: usize, v: impl Fn(usize, usize) -> f32) -> ColorImage {
    let mut top = f32::MIN;
    for y in 0..h {
        for x in 0..w {
            top = top.max(v(x, y));
        }
    }
    let (iw, ih) = (w.max(1), h.max(1));
    let mut px = vec![Color32::BLACK; iw * ih];
    for y in 0..h {
        for x in 0..w {
            let t = ((v(x, y) - (top - 40.0)) / 40.0).clamp(0.0, 1.0);
            px[y * w + x] = Color32::from_rgb((255.0 * t) as u8, (255.0 * t * t) as u8, (255.0 * (1.0 - t) * t * 2.0).min(255.0) as u8);
        }
    }
    ColorImage::new([iw, ih], px)
}

impl Panel for RadarPanel {
    fn id(&self) -> &'static str {
        "toolbox_passive_radar"
    }
    fn title(&self) -> &str {
        "Passive radar"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        self.poll();
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        self.poll();
        if self.running() {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
        }
        self.controls(ui);
        ui.label(format!("{} - {} CPI", self.status, self.frames));
        ui.separator();
        self.pictures(ui);
        ui.separator();
        self.tracks_ui(ui);
        ui.separator();
        self.local_map(ui, cx);
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, s: &str) {
        if let Ok(v) = serde_json::from_str(s) {
            self.s = v;
        }
    }
}

impl RadarPanel {
    fn controls(&mut self, ui: &mut Ui) {
        let idle = !self.running();
        ui.add_enabled_ui(idle, |ui| {
            ui.horizontal(|ui| {
                ui.label("Source");
                ui.selectable_value(&mut self.s.source, SourceKind::Simulator, "Simulator");
                ui.selectable_value(&mut self.s.source, SourceKind::OneFile, "Two-channel file");
                ui.selectable_value(&mut self.s.source, SourceKind::TwoFiles, "Two files");
            });
            let pick = |path: &mut String, what: &str, ui: &mut Ui| {
                ui.horizontal(|ui| {
                    if ui.button(what).clicked()
                        && let Some(p) = crate::filedlg::FileDialog::new().add_filter("cf32", &["cf32", "raw", "bin", "iq"]).pick_file()
                    {
                        *path = p.display().to_string();
                    }
                    ui.label(if path.is_empty() { "-" } else { path.as_str() });
                });
            };
            match self.s.source {
                SourceKind::Simulator => {
                    ui.label("Two simulated aircraft, an FM illuminator at 250 kHz.");
                }
                SourceKind::OneFile => pick(&mut self.s.file_a, "File (I0 Q0 I1 Q1...)", ui),
                SourceKind::TwoFiles => {
                    pick(&mut self.s.file_a, "Reference file", ui);
                    pick(&mut self.s.file_b, "Surveillance file", ui);
                }
            }
            ui.horizontal(|ui| {
                let name_lbl = ui.label("Carrier MHz");
                ui.add(egui::DragValue::new(&mut self.s.carrier_mhz).range(1.0..=6000.0).speed(0.1)).labelled_by(name_lbl.id);
                if self.s.source != SourceKind::Simulator {
                    let name_lbl = ui.label("Sample rate Hz");
                    ui.add(egui::DragValue::new(&mut self.s.rate_hz).range(10e3..=20e6).speed(1000.0)).labelled_by(name_lbl.id);
                }
            });
            ui.horizontal(|ui| {
                let name_lbl = ui.label("Cancel taps");
                ui.add(egui::DragValue::new(&mut self.s.taps).range(1..=64)).labelled_by(name_lbl.id);
                ui.checkbox(&mut self.s.nlms, "NLMS (not ECA)");
                let name_lbl = ui.label("False alarm 1e");
                ui.add(egui::DragValue::new(&mut self.s.pfa_exp).range(-12..=-2)).labelled_by(name_lbl.id);
            });
        });
        ui.horizontal(|ui| {
            if idle {
                if ui.button("Start").clicked() {
                    self.start(true);
                }
            } else if ui.button("Stop").clicked() {
                self.stop_run();
            }
            if ui.add_enabled(self.last.is_some(), egui::Button::new("Save tracks (CSV)")).clicked() {
                self.export();
            }
        });
    }

    fn pictures(&mut self, ui: &mut Ui) {
        let Some(f) = &self.last else {
            ui.weak("No data yet. Press Start.");
            return;
        };
        let c = &f.res.caf;
        ui.label(format!(
            "Cancellation {:.1} dB, {} detections, range step {:.2} km, Doppler step {:.2} Hz, t = {:.1} s",
            f.res.cancel_db,
            f.res.dets.len(),
            c.p.range_step_m() / 1e3,
            c.p.doppler_step_hz(),
            f.time_s
        ));
        if self.map_tex.is_none() && c.nr > 0 && c.nd > 0 {
            let img = heat_image(c.nr, c.nd, |x, y| 10.0 * c.at(y, x).max(1e-20).log10());
            self.map_tex = Some(ui.ctx().load_texture("radar-caf", img, TextureOptions::NEAREST));
        }
        let nd = self.fall.front().map_or(0, Vec::len);
        if self.fall_tex.is_none() && nd > 0 {
            let fall = &self.fall;
            let img = heat_image(nd, fall.len(), |x, y| fall[y].get(x).copied().unwrap_or(-200.0));
            self.fall_tex = Some(ui.ctx().load_texture("radar-fall", img, TextureOptions::LINEAR));
        }
        ui.horizontal(|ui| {
            for (t, name) in [(&self.map_tex, "Range (across) x Doppler (down)"), (&self.fall_tex, "Doppler waterfall")] {
                ui.vertical(|ui| {
                    ui.weak(name);
                    if let Some(t) = t {
                        ui.add(egui::Image::new(t).fit_to_exact_size(Vec2::new(260.0, 200.0)));
                    }
                });
            }
        });
    }

    fn tracks_ui(&mut self, ui: &mut Ui) {
        let lambda = self.config().caf.lambda();
        let rows = self.confirmed();
        ui.label(format!("Tracks ({})", rows.len()));
        egui::Grid::new("radar-tracks").striped(true).show(ui, |ui| {
            for h in ["Track", "Range km", "Rate m/s", "Doppler Hz", "SNR dB", "Hits"] {
                ui.strong(h);
            }
            ui.end_row();
            for k in rows.iter().take(50) {
                ui.label(k.id.to_string());
                ui.label(format!("{:.1}", k.r / 1e3));
                ui.label(format!("{:+.0}", k.rdot));
                ui.label(format!("{:+.1}", -k.rdot / lambda));
                ui.label(format!("{:.0}", k.snr_db));
                ui.label(k.hits.to_string());
                ui.end_row();
            }
        });
    }

    /// The receiver (this station), the illuminator and the range ellipse
    /// of each confirmed track, on a local plane.
    fn local_map(&mut self, ui: &mut Ui, cx: &PanelCtx<'_>) {
        ui.horizontal(|ui| {
            let name_lbl = ui.label("Illuminator lat");
            ui.add(egui::DragValue::new(&mut self.s.tx_lat).range(-90.0..=90.0).speed(0.01)).labelled_by(name_lbl.id);
            let name_lbl = ui.label("lon");
            ui.add(egui::DragValue::new(&mut self.s.tx_lon).range(-180.0..=180.0).speed(0.01)).labelled_by(name_lbl.id);
        });
        let Some((lat, lon)) = cx.station.position else {
            ui.weak("Set the station position (Settings) to see the range ellipses.");
            return;
        };
        let rx = LatLon { lat, lon };
        let tx = LatLon { lat: self.s.tx_lat, lon: self.s.tx_lon };
        let base = distance_m(tx, rx);
        if base.is_nan() || base <= 100.0 || base > 1e6 {
            ui.weak("Set the illuminator position (less than 1000 km from the station).");
            return;
        }
        let ellipses: Vec<Vec<LatLon>> = self.confirmed().iter().map(|k| bistatic_ellipse(tx, rx, k.r, 72)).collect();
        let span_m = ellipses.iter().flatten().map(|p| distance_m(*p, rx)).fold(base * 1.2, f64::max);
        let (resp, painter) = ui.allocate_painter(Vec2::new(ui.available_width().min(360.0), 260.0), egui::Sense::hover());
        let r = resp.rect;
        painter.rect_filled(r, 2.0, Color32::from_gray(18));
        let k = (r.width().min(r.height()) as f64 / 2.0 - 8.0) / span_m;
        let m_n = 111_320.0;
        let to = |p: LatLon| -> Pos2 {
            let x = (p.lon - lon) * m_n * lat.to_radians().cos() * k;
            let y = (p.lat - lat) * m_n * k;
            r.center() + Vec2::new(x as f32, -y as f32)
        };
        for e in &ellipses {
            let pts: Vec<Pos2> = e.iter().map(|p| to(*p)).collect();
            painter.add(egui::Shape::closed_line(pts, Stroke::new(1.0, Color32::LIGHT_GREEN)));
        }
        painter.circle_filled(to(rx), 4.0, Color32::LIGHT_BLUE);
        painter.circle_filled(to(tx), 4.0, Color32::from_rgb(255, 160, 60));
        let font = egui::FontId::proportional(11.0);
        painter.text(to(rx) + Vec2::new(6.0, 0.0), egui::Align2::LEFT_CENTER, "RX", font.clone(), Color32::LIGHT_BLUE);
        painter.text(to(tx) + Vec2::new(6.0, 0.0), egui::Align2::LEFT_CENTER, "TX", font, Color32::from_rgb(255, 160, 60));
    }
}

impl Drop for RadarPanel {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}
