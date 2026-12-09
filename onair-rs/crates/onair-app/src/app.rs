// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The app: settings, the engine slot, and one frame of UI.
//!
//! Each frame the app reads the latest engine snapshot (an `Arc` clone),
//! takes the new decodes, draws, and then sends the engine a command for each
//! setting that differs from what it sent before. It never waits on the engine.
//!
//! The window follows the C++ app: the menu, the top bar (`widgets::toolbar`),
//! the left panel (`side`), the right panel of the mode (`right`), the
//! spectrum and waterfall in the middle, and the status bar (`status`).

mod right;
mod settings_window;
mod side;
mod status;

use crate::colormap::ColorMap;
use crate::engine_slot::EngineSlot;
use crate::format::{format_rate, mode_band, offset_from_pixel, pixel_from_offset, snap_offset};
use crate::panels::{EngineHost, Panel as PlatformPanel, PanelCtx, PanelGroup, Requests, Slot, storage_key};
use crate::settings::{FFT_SIZES, MAX_ZOOM, STORAGE_KEY, Settings, SourceType, Theme, default_frequency};
use crate::shot::Shot;
use crate::widgets::about::about_window;
use crate::widgets::decodes::DecodePanel;
use crate::widgets::outputs::{ImagesPanel, ParamsPanel, TablesPanel, TextPanel};
use crate::widgets::source::SourceUi;
use crate::widgets::spectrum::{Band, SpectrumParams, SpectrumView, zoom_window};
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
    dc_removal: Option<bool>,
    bias_tee: Option<bool>,
    ppm: Option<f64>,
}

/// Least time between two device commands that a slider sends (gain, ppm):
/// at most 5 per second while the slider moves.
const DEVICE_PERIOD: Duration = Duration::from_millis(200);

/// Most decodes taken from the engine per frame.
const DECODES_PER_FRAME: usize = 1000;
/// Most pieces of running text taken from the engine per frame.
const TEXT_PER_FRAME: usize = 2000;

/// The tabs of the right panel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Tab {
    #[default]
    Params,
    Decodes,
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
    /// The Source section of the left panel.
    source_ui: SourceUi,
    /// Search text of the mode tree of the left panel.
    mode_search: String,
    /// The centre frequency field of the Tuner section while it is edited.
    center_text: Option<String>,
    settings_window: settings_window::SettingsWindow,
    cpu: status::CpuMeter,
    /// When the last device command of a slider (gain, ppm) went out.
    last_device_send: Option<Instant>,
    /// The frequency a zoomed spectrum keeps in view.
    zoom_focus: Option<Hz>,
    /// The visible bins of the spectrum last frame (the waterfall restarts
    /// when they change).
    zoom_bins: Option<std::ops::Range<usize>>,
    /// Last result of "Save results".
    save_message: Option<(String, bool)>,
    /// The user's speech codec plug-ins (installed for the voice modes at start) and Help > Voice codecs.
    codecs: Arc<onair_codecs::Codecs>,
    codecs_window: crate::widgets::codecs::CodecsWindow,
}

impl OnAirApp {
    pub fn new(cc: &eframe::CreationContext<'_>, opts: Options) -> Self {
        let shot = opts.screenshot.map(|p| Shot::new(p, opts.screenshot_frames));
        // a screenshot uses the defaults, so it looks the same on every machine
        let s = match (&shot, cc.storage) {
            (None, Some(st)) => eframe::get_value::<Settings>(st, STORAGE_KEY).unwrap_or_default(),
            _ => Settings::default(),
        }
        .sanitized();
        let extra = (!s.codec_dir.trim().is_empty()).then(|| std::path::PathBuf::from(s.codec_dir.trim()));
        let codecs = onair_codecs::install_system(extra);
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
            source_ui: SourceUi::default(),
            mode_search: String::new(),
            center_text: None,
            settings_window: settings_window::SettingsWindow::default(),
            cpu: status::CpuMeter::default(),
            last_device_send: None,
            zoom_focus: None,
            zoom_bins: None,
            save_message: None,
            codecs,
            codecs_window: Default::default(),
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
            let start = opts.autostart || (app.shot.is_none() && app.s.start_on_launch);
            app.spawn_engine(start);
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
        let mut host = EngineHost { add: &mut add, injector };
        for p in &mut self.panels {
            p.attach(&mut host);
        }
    }

    /// Send the settings the user changed earlier for the current mode.
    fn send_saved_params(&mut self) {
        let saved = self.s.params.get(self.s.mode.0).cloned().unwrap_or_default();
        for (key, value) in saved {
            self.send(Command::SetParam { key, value });
        }
    }

    /// A setting changed in the Settings tab: remember it and send it.
    fn set_param(&mut self, key: String, value: String) {
        self.s.params.entry(self.s.mode.0.to_owned()).or_default().insert(key.clone(), value.clone());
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
        // gain and ppm go to the device: at most 5 per second while a slider moves
        let device_ready = self.last_device_send.is_none_or(|t| t.elapsed() >= DEVICE_PERIOD);
        let device_pending = self.sent.gain != Some(s.gain()) || self.sent.ppm != Some(s.ppm);
        if device_pending && device_ready {
            push!(gain, s.gain(), Command::SetGain(s.gain()));
            push!(ppm, s.ppm, Command::SetPpm(s.ppm));
            self.last_device_send = Some(Instant::now());
        } else if device_pending {
            self.poke();
        }
        push!(dc_removal, s.dc_removal, Command::SetDcRemoval(s.dc_removal));
        if self.sent.bias_tee != Some(s.bias_tee) && (s.bias_tee || self.sent.bias_tee.is_some()) {
            // the bias-tee is sent once the user turned it on (off is the radio's own default)
            if self.send(Command::SetBiasTee(s.bias_tee)) {
                self.sent.bias_tee = Some(s.bias_tee);
            }
        }
        push!(volume, s.volume, Command::SetVolume(s.volume));
        push!(muted, s.muted, Command::SetMute(s.muted));
        push!(station, s.station.clone(), Command::SetStation(s.station.clone()));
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
        let center = if snap.center > 0.0 && snap.center.is_finite() { snap.center } else { self.s.center };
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
        self.s.offset = snap_offset(offset, self.s.step()).clamp(-half, half);
    }

    fn open_file(&mut self) {
        let picked = rfd::FileDialog::new()
            .set_title("Open IQ file")
            .add_filter("IQ recordings", &["cu8", "cs8", "cs16", "ci16", "cf32", "iq", "raw", "bin", "wav", "sigmf-meta", "sigmf-data"])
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
                if ui.button("Settings…").clicked() {
                    ui.close();
                    self.settings_window.open = true;
                }
                ui.separator();
                if ui.button("Quit").clicked() {
                    ui.close();
                    ui.ctx().send_viewport_cmd(ViewportCommand::Close);
                }
            });
            ui.menu_button("Mode", |ui| {
                // every group with its count, and its modes (TETRA is under Two-way Radio)
                let mut picked = None;
                for (group, defs) in crate::widgets::mode_picker::matching("", false) {
                    ui.menu_button(format!("{group}  ({})", defs.len()), |ui| {
                        egui::ScrollArea::vertical().max_height(500.0).show(ui, |ui| {
                            for d in defs {
                                if ui.selectable_label(self.s.mode == d.info.id, d.info.name).on_hover_text(d.info.blurb).clicked() {
                                    picked = Some(d.info.id);
                                    ui.close();
                                }
                            }
                        });
                    });
                }
                if let Some(m) = picked
                    && m != self.s.mode
                {
                    self.s.mode = m;
                    self.mode_changed();
                }
            });
            ui.menu_button("View", |ui| {
                ui.checkbox(&mut self.s.show_left, "Left panel");
                ui.checkbox(&mut self.s.show_decodes, "Right panel (mode)");
                ui.separator();
                ui.label(RichText::new("Theme").weak());
                ui.radio_value(&mut self.s.theme, Theme::Dark, "Dark");
                ui.radio_value(&mut self.s.theme, Theme::Light, "Light");
                ui.separator();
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
                        ui.add(egui::DragValue::new(&mut self.s.spec_min_db).range(-200.0..=0.0).suffix(" dB"));
                        ui.add(egui::DragValue::new(&mut self.s.spec_max_db).range(-200.0..=20.0).suffix(" dB"));
                        ui.end_row();
                        ui.label("Waterfall");
                        ui.add(egui::DragValue::new(&mut self.s.wf_min_db).range(-200.0..=0.0).suffix(" dB"));
                        ui.add(egui::DragValue::new(&mut self.s.wf_max_db).range(-200.0..=20.0).suffix(" dB"));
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
            ui.menu_button("Settings", |ui| {
                if ui.button("All settings…").clicked() {
                    ui.close();
                    self.settings_window.open = true;
                }
                if ui.button("Station…").clicked() {
                    ui.close();
                    self.station_open = true;
                }
            });
            ui.menu_button("Help", |ui| {
                if ui.button("Voice codecs…").clicked() {
                    ui.close();
                    self.codecs_window.open = true;
                }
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
        self.apply_requests(req);
    }

    /// Let each panel draw its compact controls of `slot` (the left panel).
    /// Returns true when a panel drew something.
    fn panel_slot(&mut self, ui: &mut Ui, slot: Slot) -> bool {
        let snap = Arc::clone(&self.snap);
        let mut req = Requests::default();
        let mut panels = std::mem::take(&mut self.panels);
        let mut drew = false;
        for p in &mut panels {
            let mut cx = PanelCtx {
                snapshot: &snap,
                new_decodes: &[],
                new_text: &[],
                mode: self.s.mode,
                center: self.s.center,
                offset: self.s.offset,
                station: &self.s.station,
                requests: &mut req,
            };
            drew |= p.slot_ui(slot, ui, &mut cx);
        }
        self.panels = panels;
        self.apply_requests(req);
        drew
    }

    /// True while a panel records.
    fn recording(&self) -> bool {
        self.panels.iter().any(|p| p.recording())
    }

    /// Open a platform panel's window (by id).
    fn open_panel(&mut self, id: &str) {
        if self.panels.iter().any(|p| p.id() == id) {
            self.s.open_panels.insert(id.to_owned());
        }
    }

    /// Do what the panels asked for.
    fn apply_requests(&mut self, req: Requests) {
        for id in req.open {
            self.open_panel(id);
        }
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
        self.zoom_focus = None;
        self.spectrum.reset_peak();
        self.text.clear();
        if self.s.source.kind == SourceType::TestSignal && self.s.source.test_follows_mode {
            self.s.source.test_mode = self.s.mode;
            self.apply_source();
        }
    }

    /// The line above the spectrum: the state of the receiver.
    fn state_line(&self, ui: &mut Ui) {
        let snap = &self.snap;
        ui.horizontal(|ui| {
            ui.weak("State");
            let st = &snap.status;
            let text = if !st.text.is_empty() {
                st.text.clone()
            } else if snap.running {
                if st.locked { "locked".to_owned() } else { "looking for a signal".to_owned() }
            } else {
                "stopped".to_owned()
            };
            ui.label(text);
        });
    }

    /// The header of the spectrum: title, labels, panorama and resolution.
    fn spectrum_header(&mut self, ui: &mut Ui, band: Band, vis: Band, bins: usize, plot_px: f32) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("SPECTRUM").strong());
            ui.monospace(format!("{:.4} MHz", (band.center + self.s.offset) / 1e6));
            ui.weak(if self.snap.running { "running" } else { "stopped" });
            ui.separator();
            ui.toggle_value(&mut self.s.show_labels, "Labels").on_hover_text("The channel label on the spectrum");
            if ui
                .add_enabled(self.s.zoom > 1.0, egui::Button::new("Panorama"))
                .on_hover_text("Show the whole band (zoom 1)")
                .on_disabled_hover_text("The whole band is shown")
                .clicked()
            {
                self.s.zoom = 1.0;
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let (rbw, per_px) = resolution(band.rate, self.s.fft_size, vis.rate, plot_px);
                ui.weak(format!("RBW {}  {}/px  BW {}", hz_text(rbw), hz_text(per_px), hz_text(vis.rate))).on_hover_text(format!(
                    "Resolution bandwidth: {} per FFT bin ({} bins of {}). The plot shows {} bins.",
                    hz_text(rbw),
                    self.s.fft_size,
                    format_rate(band.rate),
                    bins
                ));
            });
        });
    }

    /// The vertical sliders beside the spectrum: zoom, max and min dB.
    fn level_sliders(&mut self, ui: &mut Ui, height: f32) {
        let h = ((height - 3.0 * 20.0) / 3.0).max(40.0);
        ui.vertical_centered(|ui| {
            ui.weak("Zoom");
            ui.add_sized([24.0, h], egui::Slider::new(&mut self.s.zoom, 1.0..=MAX_ZOOM).vertical().logarithmic(true).show_value(false))
                .on_hover_text(format!("Zoom x{:.1} around the channel", self.s.zoom));
            ui.weak("Max");
            let max_lo = self.s.spec_min_db + 5.0;
            let r1 = ui
                .add_sized([24.0, h], egui::Slider::new(&mut self.s.spec_max_db, max_lo..=20.0).vertical().show_value(false))
                .on_hover_text(format!("Top of the spectrum: {:.0} dB", self.s.spec_max_db));
            ui.weak("Min");
            let min_hi = self.s.spec_max_db - 5.0;
            let r2 = ui
                .add_sized([24.0, h], egui::Slider::new(&mut self.s.spec_min_db, -200.0..=min_hi).vertical().show_value(false))
                .on_hover_text(format!("Bottom of the spectrum: {:.0} dB", self.s.spec_min_db));
            if r1.changed() || r2.changed() {
                // a level slider turns the automatic levels off; the waterfall follows
                self.s.auto_range = false;
                self.s.wf_max_db = self.s.spec_max_db - 10.0;
                self.s.wf_min_db = self.s.spec_min_db + 10.0;
            }
            if ui.selectable_label(self.s.auto_range, "auto").on_hover_text("The levels follow the noise floor").clicked() {
                self.s.auto_range = !self.s.auto_range;
            }
        });
    }

    fn central(&mut self, ui: &mut Ui) {
        let band = self.band();
        let snap = Arc::clone(&self.snap);
        self.state_line(ui);
        ui.separator();
        // the zoomed part of the band, around the channel
        let channel = band.center + self.s.offset;
        let n = snap.spectrum.len();
        let focus = match self.zoom_focus {
            Some(f) if self.s.zoom > 1.0 => f,
            _ => channel,
        };
        let (mut vis, mut bins) = zoom_window(band, n, self.s.zoom, focus);
        if self.s.zoom > 1.0 && !(vis.lo()..=vis.hi()).contains(&channel) {
            // the channel left the view: centre it again
            (vis, bins) = zoom_window(band, n, self.s.zoom, channel);
            self.zoom_focus = Some(channel);
        } else if self.s.zoom > 1.0 {
            self.zoom_focus = Some(focus);
        } else {
            self.zoom_focus = None;
        }
        if self.zoom_bins.as_ref() != Some(&bins) {
            if self.zoom_bins.is_some() {
                self.waterfall.clear();
                self.spectrum.reset_peak();
            }
            self.zoom_bins = Some(bins.clone());
        }
        let shown = snap.spectrum.get(bins.clone()).unwrap_or(&[]);
        // offsets relative to the centre of the visible part
        let shift = vis.center - band.center;
        let vis_offset = self.s.offset - shift;

        let slider_w = 48.0;
        let plot_w = (ui.available_width() - slider_w - 8.0).max(100.0);
        self.spectrum_header(ui, band, vis, bins.len(), plot_w);
        let full_h = ui.available_height();
        let spec_h = (full_h * 0.42).max(120.0);
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(egui::vec2(plot_w, full_h), egui::Layout::top_down(egui::Align::Min), |ui| {
                let out = self.spectrum.ui(
                    ui,
                    &SpectrumParams {
                        spectrum: shown,
                        seq: snap.spectrum_seq,
                        band: vis,
                        mode: self.s.mode,
                        offset: vis_offset,
                        peak_hold: self.s.peak_hold,
                        auto_range: self.s.auto_range,
                        spec_range: (self.s.spec_min_db, self.s.spec_max_db),
                        wf_range: (self.s.wf_min_db, self.s.wf_max_db),
                        height: spec_h,
                        labels: self.s.show_labels,
                    },
                );
                if let Some(o) = out.tune {
                    self.set_offset(o + shift);
                }
                self.waterfall_area(ui, &snap, shown, vis, vis_offset, shift, &out);
            });
            ui.allocate_ui_with_layout(egui::vec2(slider_w, full_h), egui::Layout::top_down(egui::Align::Center), |ui| {
                self.level_sliders(ui, full_h)
            });
        });
    }

    /// The waterfall, lined up with the plot's frequency axis.
    #[allow(clippy::too_many_arguments)]
    fn waterfall_area(
        &mut self,
        ui: &mut Ui,
        snap: &Snapshot,
        shown: &[f32],
        vis: Band,
        vis_offset: Hz,
        shift: Hz,
        out: &crate::widgets::spectrum::SpectrumOut,
    ) {
        let avail = ui.available_rect_before_wrap();
        let (x0, x1) = out.x_range;
        let rect = egui::Rect::from_min_max(pos2(x0.max(avail.left()), avail.top() + 2.0), pos2(x1.min(avail.right()), avail.bottom()));
        ui.allocate_rect(avail, Sense::hover());
        let cols = ((rect.width() * ui.ctx().pixels_per_point()) as usize).clamp(64, MAX_COLUMNS);
        self.waterfall.feed(shown, snap.spectrum_seq, cols);
        self.waterfall.paint(ui, rect, self.s.colormap, out.wf_range.0, out.wf_range.1);

        let resp = ui.interact(rect, ui.make_persistent_id("waterfall"), Sense::click_and_drag());
        if (resp.clicked() || resp.dragged())
            && let Some(p) = resp.interact_pointer_pos()
        {
            self.set_offset(offset_from_pixel(p.x, x0, x1 - x0, vis.rate) + shift);
        }

        // channel marker on the waterfall
        let painter = ui.painter_at(rect);
        let (lo, hi) = mode_band(self.s.mode);
        let marker = Color32::from_rgba_unmultiplied(255, 255, 255, 90);
        for e in [vis_offset + lo, vis_offset + hi] {
            let x = pixel_from_offset(e, x0, x1 - x0, vis.rate);
            painter.line_segment([pos2(x, rect.top()), pos2(x, rect.bottom())], Stroke::new(1.0, marker));
        }
        if !snap.running {
            let msg = match (self.engine.is_ok(), self.engine.error()) {
                (false, Some(_)) => "No engine. Press Start to try again.",
                _ => "Stopped. Press Start.",
            };
            painter.text(rect.center(), Align2::CENTER_CENTER, msg, egui::FontId::proportional(16.0), Color32::from_gray(170));
        }
    }
}

/// Resolution of the spectrum: (Hz per FFT bin, Hz per screen pixel).
pub fn resolution(rate: f64, fft: usize, shown: f64, px: f32) -> (f64, f64) {
    let rbw = if fft > 0 { rate / fft as f64 } else { 0.0 };
    let per_px = if px > 0.0 { shown / f64::from(px) } else { 0.0 };
    (rbw, per_px)
}

/// "281 Hz", "2.87 kHz", "1.8 MHz".
pub fn hz_text(hz: f64) -> String {
    if !hz.is_finite() {
        "--".to_owned()
    } else if hz >= 1e6 {
        format!("{:.3} MHz", hz / 1e6).replace(".000 ", " ")
    } else if hz >= 1e3 {
        format!("{:.2} kHz", hz / 1e3)
    } else {
        format!("{hz:.0} Hz")
    }
}

impl eframe::App for OnAirApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.apply_theme(&ctx);
        if self.shot.is_none() && (ctx.zoom_factor() - self.s.ui_scale).abs() > 1e-3 {
            ctx.set_zoom_factor(self.s.ui_scale);
        }
        self.poll();
        self.cpu.sample();

        Panel::top("menu-bar").show(ui, |ui| self.menu(ui));

        let st = ToolbarState {
            running: self.snap.running,
            engine_ok: self.engine.is_ok(),
            status: &self.snap.status,
            recording: self.recording(),
            adc_peak_db: self.snap.adc_peak_db,
        };
        let s = &mut self.s;
        let text = &mut self.toolbar_text;
        let tb = Panel::top("toolbar").show(ui, |ui| toolbar(ui, s, &st, text)).inner;
        if tb.mode_changed {
            self.mode_changed();
        }
        if tb.workspace_changed {
            for id in self.s.workspace.panels() {
                self.open_panel(id);
            }
        }
        if tb.open_memories {
            self.open_panel("store_memories");
        }
        if tb.open_settings {
            self.settings_window.open = true;
        }
        if tb.start {
            self.start();
        }
        if tb.stop {
            self.stop();
        }

        Panel::bottom("status-bar").show(ui, |ui| self.status_bar(ui));
        if self.s.show_left {
            Panel::left("left-panel").resizable(true).default_size(330.0).min_size(240.0).show(ui, |ui| self.left_panel(ui));
        }
        if self.s.show_decodes {
            Panel::right("decode-panel").resizable(true).default_size(400.0).min_size(260.0).show(ui, |ui| self.right_panel(ui));
        }
        egui::CentralPanel::default().show(ui, |ui| {
            if !self.s.show_left && ui.small_button(">>").on_hover_text("Show the left panel").clicked() {
                self.s.show_left = true;
            }
            self.central(ui)
        });
        about_window(&ctx, &mut self.about_open);
        self.codecs_window.show(&ctx, &self.codecs, &mut self.s.codec_dir);
        station_window(&ctx, &mut self.station_open, &mut self.s.station);
        self.settings_ui(&ctx);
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
    egui::Window::new("Station").id(egui::Id::unique("station-window")).open(open).resizable(false).show(ctx, |ui| {
        egui::Grid::new("station-grid").num_columns(2).show(ui, |ui| {
            ui.label("Call sign");
            let mut call = st.callsign.clone();
            if ui.add(egui::TextEdit::singleline(&mut call).desired_width(120.0)).changed() {
                st.callsign = call.trim().to_uppercase();
            }
            ui.end_row();
            let mut known = st.position.is_some();
            ui.label("Position");
            ui.checkbox(&mut known, "known");
            ui.end_row();
            let (mut lat, mut lon) = st.position.unwrap_or((0.0, 0.0));
            ui.label("Latitude");
            ui.add_enabled(known, egui::DragValue::new(&mut lat).range(-90.0..=90.0).speed(0.001).max_decimals(5).suffix("°"));
            ui.end_row();
            ui.label("Longitude");
            ui.add_enabled(known, egui::DragValue::new(&mut lon).range(-180.0..=180.0).speed(0.001).max_decimals(5).suffix("°"));
            ui.end_row();
            *st = if known { st.clone().at(lat, lon) } else { Station { position: None, ..st.clone() } };
            ui.label("Height");
            ui.add(egui::DragValue::new(&mut st.altitude_m).range(-500.0..=10_000.0).suffix(" m"));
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
        egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 840.0))), ..Default::default() }
    }

    /// Run whole frames without a window: the layout, the plot, the waterfall
    /// texture and the decode table must work with and without data.
    #[test]
    fn headless_frames() {
        let ctx = egui::Context::default();
        let cc = eframe::CreationContext::_new_kittest(ctx.clone());
        let mut app = OnAirApp::new(&cc, Options { no_engine: true, ..Options::default() });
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
                    status: RxStatus { locked: true, level_db: -20.0, snr_db: Some(30.0), text: "stereo".into(), decodes: 1 },
                    ..Snapshot::default()
                });
                app.decodes.log.extend((0..50).map(|k| Decode::new(ModeId("ais"), format!("ship {k}")).field("mmsi", k)));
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
                    rows: (0..300).map(|k| vec![format!("{k:04X}"), "RADIO".into()]).collect(),
                })]);
                app.text.push(vec![TextOut { channel: "RT".into(), text: "radiotext\n".into() }]);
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
                24 => {
                    // the zoomed spectrum, the settings window and the mode reset
                    app.s.zoom = 8.0;
                    app.s.simple = false;
                    app.settings_window.open = true;
                    app.s.params.insert("fm".into(), [("k".to_owned(), "v".to_owned())].into());
                    app.reset_mode();
                    assert!(app.s.params.is_empty() && app.sent.mode.is_none());
                }
                30 => app.settings_window.search = "bias".into(),
                34 => {
                    // zoom 8 of 1024 bins: 128 bins, one column each
                    assert_eq!(app.waterfall_width(), 128);
                    app.s.zoom = 1.0;
                }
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
        // the left and the right panels take part of the 1400 points
        assert!((400..=1024).contains(&w), "{w}");
    }

    #[test]
    fn offset_is_snapped_and_clamped() {
        let ctx = egui::Context::default();
        let cc = eframe::CreationContext::_new_kittest(ctx);
        let mut app = OnAirApp::new(&cc, Options { no_engine: true, ..Options::default() });
        app.snap = Arc::new(Snapshot { center: 100e6, sample_rate: 2.4e6, ..Snapshot::default() });
        app.set_offset(123_456.0);
        assert_eq!(app.s.offset, 120_000.0);
        app.set_offset(5e6);
        assert_eq!(app.s.offset, 1.2e6);
    }
}
