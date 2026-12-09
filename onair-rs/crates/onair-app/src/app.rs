// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The app: settings, the engine slot, and one frame of UI.
//!
//! Each frame the app reads the latest engine snapshot (an `Arc` clone),
//! takes the new decodes, draws, and then sends the engine a command for each
//! setting that differs from what it sent before. It never waits on the engine.

use crate::colormap::ColorMap;
use crate::engine_slot::EngineSlot;
use crate::format::{
    format_rate, mode_band, offset_from_pixel, pixel_from_offset, snap_offset, tuning_step,
};
use crate::panels::{
    EngineHost, Panel as PlatformPanel, PanelCtx, PanelGroup, Requests, storage_key,
};
use crate::settings::{FFT_SIZES, STORAGE_KEY, Settings, SourceType, Theme, default_frequency};
use crate::shot::Shot;
use crate::widgets::about::about_window;
use crate::widgets::decodes::DecodePanel;
use crate::widgets::outputs::{ImagesPanel, ParamsPanel, TablesPanel, TextPanel};
use crate::widgets::spectrum::{Band, SpectrumParams, SpectrumView};
use crate::widgets::toolbar::{ToolbarState, ToolbarText, toolbar};
use crate::widgets::waterfall::{MAX_COLUMNS, Waterfall};
use egui::{Align2, Color32, Panel, RichText, Sense, Stroke, Ui, ViewportCommand, pos2};
use onair_core::{Decode, Hz, ModeId, SourceKind, Station, TextOut};
use onair_engine::{Command, EngineConfig, Snapshot};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Options from the command line.
#[derive(Debug, Default)]
pub struct Options {
    pub screenshot: Option<std::path::PathBuf>,
    pub screenshot_frames: u64,
    pub autostart: bool,
    /// Do not start the engine thread (tests).
    pub no_engine: bool,
}

/// What the engine was last told, so a setting is sent once per change.
/// `None` = not sent yet.
#[derive(Debug, Default, Clone)]
struct Sent {
    source: Option<SourceKind>,
    mode: Option<ModeId>,
    center: Option<Hz>,
    offset: Option<Hz>,
    gain: Option<Option<f32>>,
    volume: Option<f32>,
    muted: Option<bool>,
    fft: Option<usize>,
    station: Option<Station>,
}

/// Most decodes taken from the engine per frame.
const DECODES_PER_FRAME: usize = 1000;
/// Most pieces of running text taken from the engine per frame.
const TEXT_PER_FRAME: usize = 2000;

/// The tabs of the right panel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Tab {
    #[default]
    Decodes,
    Params,
    Text,
    Images,
    Tables,
}
/// Repaint period while the receiver runs (about 30 frames per second).
const FRAME: Duration = Duration::from_millis(33);
/// After a command, poll this long even when stopped (to see the engine react).
const GRACE: Duration = Duration::from_secs(2);

pub struct OnAirApp {
    s: Settings,
    engine: EngineSlot,
    snap: Arc<Snapshot>,
    sent: Sent,
    poll_until: Option<Instant>,
    source_error: Option<String>,
    spectrum: SpectrumView,
    waterfall: Waterfall,
    decodes: DecodePanel,
    tab: Tab,
    params: ParamsPanel,
    text: TextPanel,
    images: ImagesPanel,
    tables: TablesPanel,
    toolbar_text: ToolbarText,
    about_open: bool,
    theme_applied: Option<Theme>,
    shot: Option<Shot>,
    /// The platform panels (`panels::all`).
    panels: Vec<Box<dyn PlatformPanel>>,
    /// The decodes and text of this frame, for the panels.
    frame_decodes: Vec<Decode>,
    frame_text: Vec<TextOut>,
    /// The last `Snapshot::tune_seq` the top bar took.
    tune_seq: u64,
    station_open: bool,
}

impl OnAirApp {
    pub fn new(cc: &eframe::CreationContext<'_>, opts: Options) -> Self {
        let shot = opts
            .screenshot
            .map(|p| Shot::new(p, opts.screenshot_frames));
        // a screenshot uses the defaults, so it looks the same on every machine
        let s = match (&shot, cc.storage) {
            (None, Some(st)) => eframe::get_value::<Settings>(st, STORAGE_KEY).unwrap_or_default(),
            _ => Settings::default(),
        }
        .sanitized();
        let mut app = OnAirApp {
            s,
            engine: EngineSlot::default(),
            snap: Arc::new(Snapshot::default()),
            sent: Sent::default(),
            poll_until: None,
            source_error: None,
            spectrum: SpectrumView::default(),
            waterfall: Waterfall::default(),
            decodes: DecodePanel::default(),
            tab: Tab::default(),
            params: ParamsPanel::default(),
            text: TextPanel::default(),
            images: ImagesPanel::default(),
            tables: TablesPanel::default(),
            toolbar_text: ToolbarText::default(),
            about_open: false,
            theme_applied: None,
            shot,
            panels: crate::panels::all(),
            frame_decodes: Vec::new(),
            frame_text: Vec::new(),
            tune_seq: 0,
            station_open: false,
        };
        if let Some(st) = cc.storage
            && app.shot.is_none()
        {
            for p in &mut app.panels {
                if let Some(text) = st.get_string(&storage_key(p.id())) {
                    p.load(&text);
                }
            }
        }
        if !opts.no_engine {
            app.spawn_engine(opts.autostart);
        }
        app
    }

    fn spawn_engine(&mut self, start_now: bool) {
        self.engine.shutdown();
        let source = match self.s.source.to_kind() {
            Ok(k) => k,
            Err(e) => {
                self.source_error = Some(e);
                SourceKind::TestSignal(self.s.mode)
            }
        };
        let cfg = EngineConfig {
            source: source.clone(),
            mode: self.s.mode,
            offset: self.s.offset,
            fft_size: self.s.fft_size,
            spectrum_fps: 25.0,
            audio: true,
            unpaced: false,
        };
        self.engine = EngineSlot::spawn(cfg, start_now);
        self.tune_seq = 0;
        self.sent = Sent {
            source: Some(source),
            mode: Some(self.s.mode),
            offset: Some(self.s.offset),
            fft: Some(self.s.fft_size),
            ..Sent::default()
        };
        self.waterfall.clear();
        self.spectrum.reset_peak();
        self.send_saved_params();
        self.attach_panels();
        self.poke();
    }

    /// Give each panel the new engine (its taps and the decode injector).
    fn attach_panels(&mut self) {
        if !self.engine.is_ok() {
            return;
        }
        let injector = self.engine.decode_injector();
        let engine = &mut self.engine;
        let mut add = |t| engine.add_tap(t);
        let mut host = EngineHost {
            add: &mut add,
            injector,
        };
        for p in &mut self.panels {
            p.attach(&mut host);
        }
    }

    /// Send the settings the user changed earlier for the current mode.
    fn send_saved_params(&mut self) {
        let saved = self
            .s
            .params
            .get(self.s.mode.0)
            .cloned()
            .unwrap_or_default();
        for (key, value) in saved {
            self.send(Command::SetParam { key, value });
        }
    }

    /// A setting changed in the Settings tab: remember it and send it.
    fn set_param(&mut self, key: String, value: String) {
        self.s
            .params
            .entry(self.s.mode.0.to_owned())
            .or_default()
            .insert(key.clone(), value.clone());
        self.send(Command::SetParam { key, value });
    }

    /// Poll the engine for a short while (after a command).
    fn poke(&mut self) {
        self.poll_until = Some(Instant::now() + GRACE);
    }

    fn send(&mut self, cmd: Command) -> bool {
        self.poke();
        self.engine.send(cmd)
    }

    /// Send the source form to the engine (or show what is wrong with it).
    fn apply_source(&mut self) {
        match self.s.source.to_kind() {
            Ok(k) => {
                self.source_error = None;
                if self.engine.is_ok() && self.send(Command::SetSource(k.clone())) {
                    self.sent.source = Some(k);
                    self.waterfall.clear();
                    self.spectrum.reset_peak();
                }
            }
            Err(e) => self.source_error = Some(e),
        }
    }

    fn start(&mut self) {
        if !self.engine.is_ok() {
            self.spawn_engine(true);
            return;
        }
        self.apply_source();
        if self.source_error.is_none() {
            self.sync();
            self.send(Command::Start);
        }
    }

    fn stop(&mut self) {
        self.send(Command::Stop);
    }

    /// Send every setting that changed since it was last sent.
    fn sync(&mut self) {
        if !self.engine.is_ok() {
            return;
        }
        let s = self.s.clone();
        macro_rules! push {
            ($field:ident, $value:expr, $cmd:expr) => {
                if self.sent.$field != Some($value) {
                    if self.send($cmd) {
                        self.sent.$field = Some($value);
                    }
                }
            };
        }
        if self.sent.mode != Some(s.mode) && self.send(Command::SetMode(s.mode)) {
            self.sent.mode = Some(s.mode);
            self.send_saved_params();
        }
        push!(center, s.center, Command::SetCenter(s.center));
        push!(offset, s.offset, Command::SetOffset(s.offset));
        push!(gain, s.gain(), Command::SetGain(s.gain()));
        push!(volume, s.volume, Command::SetVolume(s.volume));
        push!(muted, s.muted, Command::SetMute(s.muted));
        push!(
            station,
            s.station.clone(),
            Command::SetStation(s.station.clone())
        );
        if self.sent.fft != Some(s.fft_size) && self.send(Command::SetFftSize(s.fft_size)) {
            self.sent.fft = Some(s.fft_size);
            self.waterfall.clear();
            self.spectrum.reset_peak();
        }
    }

    /// Read the latest state of the engine.
    fn poll(&mut self) {
        let had_engine = self.engine.is_ok();
        if let Some(snap) = self.engine.snapshot() {
            if snap.tune_seq != self.tune_seq {
                // the engine tuned by itself (a receiver or a tap): follow it
                self.tune_seq = snap.tune_seq;
                if snap.center.is_finite() && snap.center > 0.0 {
                    self.s.center = snap.center;
                    self.sent.center = Some(snap.center);
                }
                self.s.offset = snap.offset;
                self.sent.offset = Some(snap.offset);
            }
            self.snap = snap;
            let d = self.engine.take_decodes(DECODES_PER_FRAME);
            let t = self.engine.take_text(TEXT_PER_FRAME);
            self.frame_decodes.clear();
            self.frame_text.clear();
            if !self.panels.is_empty() {
                self.frame_decodes.extend_from_slice(&d);
                self.frame_text.extend_from_slice(&t);
            }
            self.decodes.log.extend(d);
            self.text.push(t);
        } else if had_engine {
            // the engine failed just now: show it as stopped
            self.snap = Arc::new(Snapshot::default());
        }
    }

    fn band(&self) -> Band {
        let snap = &self.snap;
        let center = if snap.center > 0.0 && snap.center.is_finite() {
            snap.center
        } else {
            self.s.center
        };
        let rate = if snap.sample_rate > 0.0 && snap.sample_rate.is_finite() {
            snap.sample_rate
        } else {
            onair_modes::registry::info(self.s.mode).map_or(2.4e6, |i| i.source_rate)
        };
        Band { center, rate }
    }

    fn set_offset(&mut self, offset: Hz) {
        let band = self.band();
        let half = band.rate / 2.0;
        self.s.offset = snap_offset(offset, tuning_step(self.s.mode)).clamp(-half, half);
    }

    fn open_file(&mut self) {
        let picked = rfd::FileDialog::new()
            .set_title("Open IQ file")
            .add_filter(
                "IQ recordings",
                &[
                    "cu8",
                    "cs8",
                    "cs16",
                    "ci16",
                    "cf32",
                    "iq",
                    "raw",
                    "bin",
                    "wav",
                    "sigmf-meta",
                    "sigmf-data",
                ],
            )
            .add_filter("All files", &["*"])
            .pick_file();
        if let Some(p) = picked {
            self.s.source.kind = SourceType::File;
            self.s.source.file_path = p.display().to_string();
            self.apply_source();
        }
    }

    fn apply_theme(&mut self, ctx: &egui::Context) {
        if self.theme_applied != Some(self.s.theme) {
            ctx.set_theme(match self.s.theme {
                Theme::Dark => egui::ThemePreference::Dark,
                Theme::Light => egui::ThemePreference::Light,
            });
            self.theme_applied = Some(self.s.theme);
        }
    }

    fn menu(&mut self, ui: &mut Ui) {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("File", |ui| {
                if ui.button("Open IQ file…").clicked() {
                    ui.close();
                    self.open_file();
                }
                if ui.button("Station…").clicked() {
                    ui.close();
                    self.station_open = true;
                }
                ui.separator();
                if ui.button("Quit").clicked() {
                    ui.close();
                    ui.ctx().send_viewport_cmd(ViewportCommand::Close);
                }
            });
            ui.menu_button("View", |ui| {
                ui.label(RichText::new("Theme").weak());
                ui.radio_value(&mut self.s.theme, Theme::Dark, "Dark");
                ui.radio_value(&mut self.s.theme, Theme::Light, "Light");
                ui.separator();
                ui.checkbox(&mut self.s.show_decodes, "Decode table");
                ui.checkbox(&mut self.s.peak_hold, "Peak hold");
                if ui.button("Reset peak hold").clicked() {
                    self.spectrum.reset_peak();
                }
                ui.separator();
                ui.menu_button("FFT size", |ui| {
                    for n in FFT_SIZES {
                        ui.radio_value(&mut self.s.fft_size, n, n.to_string());
                    }
                });
                ui.menu_button("Waterfall colours", |ui| {
                    for m in ColorMap::ALL {
                        ui.radio_value(&mut self.s.colormap, m, m.name());
                    }
                });
                ui.checkbox(&mut self.s.auto_range, "Automatic levels");
                ui.add_enabled_ui(!self.s.auto_range, |ui| {
                    egui::Grid::new("level-grid").num_columns(3).show(ui, |ui| {
                        ui.label("Spectrum");
                        ui.add(
                            egui::DragValue::new(&mut self.s.spec_min_db)
                                .range(-200.0..=0.0)
                                .suffix(" dB"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut self.s.spec_max_db)
                                .range(-200.0..=20.0)
                                .suffix(" dB"),
                        );
                        ui.end_row();
                        ui.label("Waterfall");
                        ui.add(
                            egui::DragValue::new(&mut self.s.wf_min_db)
                                .range(-200.0..=0.0)
                                .suffix(" dB"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut self.s.wf_max_db)
                                .range(-200.0..=20.0)
                                .suffix(" dB"),
                        );
                        ui.end_row();
                    });
                });
            });
            for g in PanelGroup::ALL {
                if !self.panels.iter().any(|p| p.group() == g) {
                    continue;
                }
                ui.menu_button(g.name(), |ui| {
                    for p in self.panels.iter().filter(|p| p.group() == g) {
                        let id = p.id().to_owned();
                        let mut open = self.s.open_panels.contains(&id);
                        if ui.checkbox(&mut open, p.title()).changed() {
                            if open {
                                self.s.open_panels.insert(id);
                            } else {
                                self.s.open_panels.remove(&id);
                            }
                        }
                    }
                });
            }
            ui.menu_button("Help", |ui| {
                if ui.button("About OnAir").clicked() {
                    ui.close();
                    self.about_open = true;
                }
            });
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.weak(onair_core::ATTRIBUTION);
            });
        });
    }

    fn status_bar(&self, ui: &mut Ui) {
        let snap = &self.snap;
        ui.horizontal(|ui| {
            let ok = Color32::from_rgb(110, 200, 120);
            if snap.running {
                ui.colored_label(ok, "Receiving");
            } else {
                ui.weak("Stopped");
            }
            ui.separator();
            ui.label(if snap.source.is_empty() { "no source" } else { &snap.source });
            ui.separator();
            ui.monospace(format_rate(snap.sample_rate));
            ui.separator();
            let st = &snap.status;
            if snap.running {
                ui.monospace(format!("level {:.1} dBFS", st.level_db));
                ui.separator();
                ui.monospace(match st.snr_db {
                    Some(s) => format!("SNR {s:.1} dB"),
                    None => "SNR --".to_owned(),
                });
                ui.separator();
                if st.locked {
                    ui.colored_label(ok, "locked");
                } else {
                    ui.weak("no lock");
                }
                if !st.text.is_empty() {
                    ui.separator();
                    ui.label(&st.text);
                }
            }
            ui.separator();
            ui.label(format!("decodes {}", st.decodes));
            if snap.dropped > 0 || self.decodes.log.dropped > 0 {
                ui.separator();
                ui.colored_label(ui.visuals().warn_fg_color, format!("dropped {}", snap.dropped + self.decodes.log.dropped))
                    .on_hover_text("Blocks or decodes dropped because a consumer was slow, or old rows dropped from the table");
            }
            if snap.finished {
                ui.separator();
                ui.weak("end of file");
            }
            let err = self.engine.error().map(str::to_owned).or_else(|| snap.error.clone());
            if let Some(e) = err {
                ui.separator();
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
        });
    }

    /// The decode table and the other outputs of the receiver, as tabs.
    fn right_panel(&mut self, ui: &mut Ui) {
        let snap = Arc::clone(&self.snap);
        let count = |n: usize| {
            if n > 0 {
                format!(" ({n})")
            } else {
                String::new()
            }
        };
        ui.horizontal_wrapped(|ui| {
            let tabs = [
                (
                    Tab::Decodes,
                    format!("Decodes{}", count(self.decodes.log.len())),
                ),
                (Tab::Params, format!("Settings{}", count(snap.params.len()))),
                (
                    Tab::Text,
                    format!("Text{}", if self.text.is_empty() { "" } else { " *" }),
                ),
                (Tab::Images, format!("Images{}", count(snap.images.len()))),
                (Tab::Tables, format!("Tables{}", count(snap.tables.len()))),
            ];
            for (t, label) in tabs {
                ui.selectable_value(&mut self.tab, t, label);
            }
        });
        ui.separator();
        match self.tab {
            Tab::Decodes => self.decodes.ui(ui),
            Tab::Params => {
                let mode = snap.mode.unwrap_or(self.s.mode);
                for (k, v) in self.params.ui(ui, mode, &snap.params) {
                    self.set_param(k, v);
                }
            }
            Tab::Text => self.text.ui(ui),
            Tab::Images => self.images.ui(ui, &snap.images),
            Tab::Tables => self.tables.ui(ui, &snap.tables),
        }
    }

    /// Run the platform panels: `tick` for all, a window for each open one;
    /// then do what they asked for.
    fn run_panels(&mut self, ctx: &egui::Context) {
        if self.panels.is_empty() {
            return;
        }
        let snap = Arc::clone(&self.snap);
        let mut req = Requests::default();
        let mut panels = std::mem::take(&mut self.panels);
        for p in &mut panels {
            let mut cx = PanelCtx {
                snapshot: &snap,
                new_decodes: &self.frame_decodes,
                new_text: &self.frame_text,
                mode: self.s.mode,
                center: self.s.center,
                offset: self.s.offset,
                station: &self.s.station,
                requests: &mut req,
            };
            p.tick(&mut cx);
            let id = p.id().to_owned();
            let mut open = self.s.open_panels.contains(&id);
            if !open {
                continue;
            }
            egui::Window::new(p.title().to_owned())
                .id(egui::Id::unique(("platform-panel", p.id())))
                .open(&mut open)
                .default_size([420.0, 320.0])
                .resizable(true)
                .show(ctx, |ui| p.ui(ui, &mut cx));
            if !open {
                self.s.open_panels.remove(&id);
            }
        }
        self.panels = panels;
        // the decodes go to the panels once
        self.frame_decodes.clear();
        self.frame_text.clear();
        if let Some(m) = req.mode
            && onair_modes::registry::info(m).is_some()
            && m != self.s.mode
        {
            self.s.mode = m;
            self.mode_changed();
        }
        if let Some(c) = req.center {
            self.s.center = c;
        }
        if let Some(o) = req.offset {
            self.set_offset(o);
        }
        if let Some(st) = req.station {
            self.s.station = st;
        }
        for c in req.commands {
            self.send(c);
        }
    }

    /// The mode changed (picker or panel): reset what belongs to the old mode.
    fn mode_changed(&mut self) {
        self.s.center = default_frequency(self.s.mode);
        self.s.offset = 0.0;
        self.spectrum.reset_peak();
        self.text.clear();
        if self.s.source.kind == SourceType::TestSignal && self.s.source.test_follows_mode {
            self.s.source.test_mode = self.s.mode;
            self.apply_source();
        }
    }

    fn central(&mut self, ui: &mut Ui) {
        let band = self.band();
        let snap = Arc::clone(&self.snap);
        let spec_h = (ui.available_height() * 0.42).max(120.0);
        let out = self.spectrum.ui(
            ui,
            &SpectrumParams {
                spectrum: &snap.spectrum,
                seq: snap.spectrum_seq,
                band,
                mode: self.s.mode,
                offset: self.s.offset,
                peak_hold: self.s.peak_hold,
                auto_range: self.s.auto_range,
                spec_range: (self.s.spec_min_db, self.s.spec_max_db),
                wf_range: (self.s.wf_min_db, self.s.wf_max_db),
                height: spec_h,
            },
        );
        if let Some(o) = out.tune {
            self.set_offset(o);
        }

        // the waterfall, lined up with the plot's frequency axis
        let avail = ui.available_rect_before_wrap();
        let (x0, x1) = out.x_range;
        let rect = egui::Rect::from_min_max(
            pos2(x0.max(avail.left()), avail.top() + 2.0),
            pos2(x1.min(avail.right()), avail.bottom()),
        );
        ui.allocate_rect(avail, Sense::hover());
        let cols = ((rect.width() * ui.ctx().pixels_per_point()) as usize).clamp(64, MAX_COLUMNS);
        self.waterfall.feed(&snap.spectrum, snap.spectrum_seq, cols);
        self.waterfall
            .paint(ui, rect, self.s.colormap, out.wf_range.0, out.wf_range.1);

        let resp = ui.interact(
            rect,
            ui.make_persistent_id("waterfall"),
            Sense::click_and_drag(),
        );
        if (resp.clicked() || resp.dragged())
            && let Some(p) = resp.interact_pointer_pos()
        {
            self.set_offset(offset_from_pixel(p.x, x0, x1 - x0, band.rate));
        }

        // channel marker on the waterfall
        let painter = ui.painter_at(rect);
        let (lo, hi) = mode_band(self.s.mode);
        let marker = Color32::from_rgba_unmultiplied(255, 255, 255, 90);
        for e in [self.s.offset + lo, self.s.offset + hi] {
            let x = pixel_from_offset(e, x0, x1 - x0, band.rate);
            painter.line_segment(
                [pos2(x, rect.top()), pos2(x, rect.bottom())],
                Stroke::new(1.0, marker),
            );
        }
        if !snap.running {
            let msg = match (self.engine.is_ok(), self.engine.error()) {
                (false, Some(_)) => "No engine. Press Start to try again.",
                _ => "Stopped. Press Start.",
            };
            painter.text(
                rect.center(),
                Align2::CENTER_CENTER,
                msg,
                egui::FontId::proportional(16.0),
                Color32::from_gray(170),
            );
        }
    }
}

impl eframe::App for OnAirApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.apply_theme(&ctx);
        self.poll();

        Panel::top("menu-bar").show(ui, |ui| self.menu(ui));

        let st = ToolbarState {
            running: self.snap.running,
            engine_ok: self.engine.is_ok(),
            status: &self.snap.status,
            source_pending: self.engine.is_ok() && self.s.source.to_kind().ok() != self.sent.source,
            source_error: self.source_error.as_deref(),
            band_center: self.band().center,
        };
        let s = &mut self.s;
        let text = &mut self.toolbar_text;
        let tb = Panel::top("toolbar")
            .show(ui, |ui| toolbar(ui, s, &st, text))
            .inner;
        if tb.mode_changed {
            self.mode_changed();
        }
        if tb.browse_file {
            self.open_file();
        }
        if tb.apply_source {
            self.apply_source();
        }
        if tb.start {
            self.start();
        }
        if tb.stop {
            self.stop();
        }

        Panel::bottom("status-bar").show(ui, |ui| self.status_bar(ui));
        if self.s.show_decodes {
            Panel::right("decode-panel")
                .resizable(true)
                .default_size(430.0)
                .min_size(260.0)
                .show(ui, |ui| self.right_panel(ui));
        }
        egui::CentralPanel::default().show(ui, |ui| self.central(ui));
        about_window(&ctx, &mut self.about_open);
        station_window(&ctx, &mut self.station_open, &mut self.s.station);
        self.run_panels(&ctx);

        self.sync();

        let polling = self.poll_until.is_some_and(|t| Instant::now() < t);
        if self.snap.running || polling {
            ctx.request_repaint_after(FRAME);
        }
        if let Some(shot) = &mut self.shot {
            shot.tick(&ctx);
        }
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        if self.shot.is_none() {
            eframe::set_value(storage, STORAGE_KEY, &self.s);
            for p in &self.panels {
                if let Some(text) = p.save() {
                    storage.set_string(&storage_key(p.id()), text);
                }
            }
        }
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        self.engine.shutdown();
    }
}

/// The user's station: call sign, position, height. The engine gives it to
/// the receivers; the platform panels read it.
fn station_window(ctx: &egui::Context, open: &mut bool, st: &mut Station) {
    egui::Window::new("Station")
        .id(egui::Id::unique("station-window"))
        .open(open)
        .resizable(false)
        .show(ctx, |ui| {
            egui::Grid::new("station-grid")
                .num_columns(2)
                .show(ui, |ui| {
                    ui.label("Call sign");
                    let mut call = st.callsign.clone();
                    if ui
                        .add(egui::TextEdit::singleline(&mut call).desired_width(120.0))
                        .changed()
                    {
                        st.callsign = call.trim().to_uppercase();
                    }
                    ui.end_row();
                    let mut known = st.position.is_some();
                    ui.label("Position");
                    ui.checkbox(&mut known, "known");
                    ui.end_row();
                    let (mut lat, mut lon) = st.position.unwrap_or((0.0, 0.0));
                    ui.label("Latitude");
                    ui.add_enabled(
                        known,
                        egui::DragValue::new(&mut lat)
                            .range(-90.0..=90.0)
                            .speed(0.001)
                            .max_decimals(5)
                            .suffix("°"),
                    );
                    ui.end_row();
                    ui.label("Longitude");
                    ui.add_enabled(
                        known,
                        egui::DragValue::new(&mut lon)
                            .range(-180.0..=180.0)
                            .speed(0.001)
                            .max_decimals(5)
                            .suffix("°"),
                    );
                    ui.end_row();
                    *st = if known {
                        st.clone().at(lat, lon)
                    } else {
                        Station {
                            position: None,
                            ..st.clone()
                        }
                    };
                    ui.label("Height");
                    ui.add(
                        egui::DragValue::new(&mut st.altitude_m)
                            .range(-500.0..=10_000.0)
                            .suffix(" m"),
                    );
                    ui.end_row();
                    ui.label("Locator");
                    ui.monospace(st.locator().unwrap_or_else(|| "--".to_owned()));
                    ui.end_row();
                });
        });
}

#[cfg(test)]
impl OnAirApp {
    fn waterfall_width(&self) -> usize {
        self.waterfall.width()
    }

    pub(crate) fn test_add_panel(&mut self, p: Box<dyn PlatformPanel>, open: bool) {
        if open {
            self.s.open_panels.insert(p.id().to_owned());
        }
        self.panels.push(p);
    }

    /// Decodes as if the engine gave them this frame (no engine in tests).
    pub(crate) fn test_push_decodes(&mut self, d: Vec<Decode>) {
        self.frame_decodes = d;
    }

    pub(crate) fn test_panel_state(&self) -> (Hz, Option<String>) {
        (self.s.offset, self.panels.last().and_then(|p| p.save()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::App as _;
    use onair_core::{Decode, ImageOut, Param, RxStatus, TableOut, TextOut};

    fn input() -> egui::RawInput {
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1400.0, 840.0),
            )),
            ..Default::default()
        }
    }

    /// Run whole frames without a window: the layout, the plot, the waterfall
    /// texture and the decode table must work with and without data.
    #[test]
    fn headless_frames() {
        let ctx = egui::Context::default();
        let cc = eframe::CreationContext::_new_kittest(ctx.clone());
        let mut app = OnAirApp::new(
            &cc,
            Options {
                no_engine: true,
                ..Options::default()
            },
        );
        let mut frame = eframe::Frame::_new_kittest();
        for i in 0..40u64 {
            if i == 10 {
                let mut spectrum = vec![-95.0f32; 4096];
                spectrum[2048] = -30.0;
                app.snap = Arc::new(Snapshot {
                    running: true,
                    source: "test".into(),
                    center: 100e6,
                    sample_rate: 2.4e6,
                    mode: Some(ModeId("fm")),
                    spectrum,
                    spectrum_seq: i,
                    status: RxStatus {
                        locked: true,
                        level_db: -20.0,
                        snr_db: Some(30.0),
                        text: "stereo".into(),
                        decodes: 1,
                    },
                    ..Snapshot::default()
                });
                app.decodes.log.extend(
                    (0..50)
                        .map(|k| Decode::new(ModeId("ais"), format!("ship {k}")).field("mmsi", k)),
                );
                app.decodes.selected = Some(3);
                app.s.peak_hold = true;
                let snap = Arc::make_mut(&mut app.snap);
                snap.params = vec![
                    Param::bool("stereo", "Stereo", true),
                    Param::int("bw", "Bandwidth", 200, 50, 300),
                    Param::float("deemph", "De-emphasis", 50.0, 0.0, 100.0),
                    Param::choice("region", "Region", "EU", &["EU", "US"]),
                    Param::text("pi", "PI code", ""),
                ];
                snap.images = Arc::new(vec![Arc::new(ImageOut {
                    key: "pic".into(),
                    title: "Picture".into(),
                    width: 64,
                    height: 32,
                    rgba: vec![128; 64 * 32 * 4],
                    partial: true,
                })]);
                snap.tables = Arc::new(vec![Arc::new(TableOut {
                    key: "stations".into(),
                    title: "Stations".into(),
                    columns: vec!["PI".into(), "Name".into()],
                    rows: (0..300)
                        .map(|k| vec![format!("{k:04X}"), "RADIO".into()])
                        .collect(),
                })]);
                app.text.push(vec![TextOut {
                    channel: "RT".into(),
                    text: "radiotext\n".into(),
                }]);
            }
            match i {
                12 => app.tab = Tab::Params,
                14 => app.tab = Tab::Text,
                16 => app.tab = Tab::Images,
                18 => app.tab = Tab::Tables,
                19 => {
                    // a picture of the same key replaces the old one
                    let mut img = (*app.snap.images[0]).clone();
                    img.partial = false;
                    Arc::make_mut(&mut app.snap).images = Arc::new(vec![Arc::new(img)]);
                }
                22 => app.tab = Tab::Decodes,
                _ => {}
            }
            if i == 20 {
                app.s.theme = Theme::Light;
                app.s.fft_size = 1024;
                Arc::make_mut(&mut app.snap).spectrum = vec![-90.0; 1024];
            }
            let mut out = ctx.run_ui(input(), |ui| app.ui(ui, &mut frame));
            out.textures_delta.clear();
            let prims = ctx.tessellate(out.shapes, out.pixels_per_point);
            assert!(!prims.is_empty());
            if i >= 10 {
                Arc::make_mut(&mut app.snap).spectrum_seq = i + 1;
            }
        }
        assert_eq!(app.decodes.log.len(), 50);
        // one column per pixel of the waterfall, at most one per bin
        let w = app.waterfall_width();
        assert!((600..=1024).contains(&w), "{w}");
    }

    #[test]
    fn offset_is_snapped_and_clamped() {
        let ctx = egui::Context::default();
        let cc = eframe::CreationContext::_new_kittest(ctx);
        let mut app = OnAirApp::new(
            &cc,
            Options {
                no_engine: true,
                ..Options::default()
            },
        );
        app.snap = Arc::new(Snapshot {
            center: 100e6,
            sample_rate: 2.4e6,
            ..Snapshot::default()
        });
        app.set_offset(123_456.0);
        assert_eq!(app.s.offset, 120_000.0);
        app.set_offset(5e6);
        assert_eq!(app.s.offset, 1.2e6);
    }
}
