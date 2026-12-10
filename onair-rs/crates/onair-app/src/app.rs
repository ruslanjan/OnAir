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

mod central;
mod link;
mod menu;
mod more;
mod pages;
mod platform;
mod plot_mouse;
mod plot_tools;
mod right;
mod settings_window;
mod side;
mod status;
mod whole_span;

use crate::engine_slot::EngineSlot;
use crate::format::snap_offset;
use crate::panels::{Panel as PlatformPanel, storage_key};
use crate::receivers::rx_key;
use crate::settings::{STORAGE_KEY, Settings, SourceType, Theme, Workspace, default_frequency};
use crate::shot::Shot;
use crate::widgets::about::about_window;
use crate::widgets::decodes::DecodePanel;
use crate::widgets::outputs::{ImagesPanel, ParamsPanel, TablesPanel, TextPanel};
use crate::widgets::source::SourceUi;
use crate::widgets::spectrum::{Band, SpectrumView};
use crate::widgets::toolbar::{ToolbarState, ToolbarText, toolbar, workspace_tabs};
use crate::widgets::waterfall::Waterfall;
use egui::{Panel, Ui};
use onair_core::{Decode, Hz, ModeId, SourceKind, Station, TextOut};
use onair_engine::{CleanupBank, Snapshot};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Options from the command line.
#[derive(Debug, Default, Clone)]
pub struct Options {
    pub screenshot: Option<std::path::PathBuf>,
    pub screenshot_frames: u64,
    pub autostart: bool,
    /// Do not start the engine thread (tests).
    pub no_engine: bool,
    /// The workspace tab and sub-tab to open ("scan/sweep").
    pub tab: Option<String>,
    /// Another radio: "driver" or "driver:args".
    pub device: Option<String>,
    /// Start the sweep of these bands (MHz) once the receiver runs.
    pub sweep: Option<String>,
    /// Open a part for a screenshot: "radio" (Radio settings of the left
    /// panel) or "tuner" (the Tuner section).
    pub show: Option<String>,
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
    iq_correction: Option<bool>,
    bias_tee: Option<bool>,
    ppm: Option<f64>,
    cleanup: Option<CleanupBank>,
    radio: Option<onair_core::RadioSettings>,
    rate: Option<Option<f64>>,
    second: Option<Option<onair_engine::SecondSpec>>,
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
    Calls,
    Receiver,
    Decodes,
    Text,
    Images,
    Tables,
}
/// Repaint period while the receiver runs (about 30 frames per second),
/// when the engine does not wake the window by itself.
const FRAME: Duration = Duration::from_millis(33);
/// Repaint period while the engine wakes the window for each spectrum frame
/// (for the clock, the meters and a stalled source).
const FRAME_WITH_TAP: Duration = Duration::from_millis(250);
/// Spectrum frames per second that the engine makes.
const SPECTRUM_FPS: f32 = 30.0;
/// Least time between two centre frequencies that go to the radio (a drag
/// of the frequency scale or a wheel on the frequency digits makes many).
const CENTER_PERIOD: Duration = Duration::from_millis(80);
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
    calls: crate::widgets::calls::CallsPanel,
    receiver: crate::widgets::receiver::ReceiverPanel,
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
    /// When the last centre frequency went to the radio.
    last_center_send: Option<Instant>,
    /// Pan of the spectrum view: the view centre minus the band centre, Hz.
    view_pan: Hz,
    /// The offset that the view last followed (a new offset that is not on
    /// the screen moves the view).
    followed_offset: Option<Hz>,
    /// Part of a wheel step that a touch pad has made so far.
    wheel_acc: f32,
    /// To wake the window from the engine thread.
    egui_ctx: egui::Context,
    /// The engine wakes the window for each spectrum frame.
    repaint_tap: bool,
    /// The frequency of the last right-click on the spectrum (its menu).
    menu_freq: Option<Hz>,
    /// A region to identify (Hz from the centre), for the identifier panel.
    identify: Option<(Hz, Hz)>,
    /// The user asked to identify all the signals of the span (the search panel takes it).
    identify_all: bool,
    /// The user's speech codec plug-ins (installed for the voice modes at start) and Help > Voice codecs.
    codecs: Arc<onair_codecs::Codecs>,
    codecs_window: crate::widgets::codecs::CodecsWindow,
    /// The band centre that the waterfall history is lined up with.
    waterfall_center: Option<Hz>,
    #[cfg(test)]
    geom: central::Geom,
    /// Last result of "Save results".
    save_message: Option<(String, bool)>,
    /// The panels that the page of the workspace tab drew this frame (they
    /// get no window).
    page_panels: Vec<&'static str>,
    /// Frequencies for the memories: asked for in this frame, and given to
    /// the panels in this frame (see `panels::PanelCtx::new_memories`).
    memories_next: Vec<crate::panels::NewMemory>,
    memories_in: Vec<crate::panels::NewMemory>,
    /// The tuned frequency and mode are in the memories (the star).
    starred: bool,
    /// The Identify tool of the plot is on: a click identifies a signal.
    identify_tool: bool,
    /// The number of this receiver (1..=4), see `crate::receivers`.
    pub(crate) rx_id: u8,
    /// Another receiver plays its sound: this one is silent.
    pub(crate) silenced: bool,
    /// Not the receiver on the screen: the panels work, but draw nothing.
    background: bool,
    /// Radio settings and the Tuner section.
    more: more::MoreUi,
}

impl OnAirApp {
    pub fn new(cc: &eframe::CreationContext<'_>, opts: Options) -> Self {
        Self::with_id(&cc.egui_ctx, cc.storage, opts, 1)
    }

    /// Receiver `rx_id`; the receivers after the first keep their settings
    /// under their own keys (`rx_key`).
    pub fn with_id(ctx: &egui::Context, storage: Option<&dyn eframe::Storage>, opts: Options, rx_id: u8) -> Self {
        let shot = opts.screenshot.clone().map(|p| Shot::new(p, opts.screenshot_frames));
        // a screenshot uses the defaults, so it looks the same on every machine
        let s = match (&shot, storage) {
            (None, Some(st)) => eframe::get_value::<Settings>(st, &rx_key(STORAGE_KEY, rx_id)).unwrap_or_default(),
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
            calls: Default::default(),
            receiver: Default::default(),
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
            last_center_send: None,
            view_pan: 0.0,
            followed_offset: None,
            wheel_acc: 0.0,
            egui_ctx: ctx.clone(),
            repaint_tap: false,
            menu_freq: None,
            identify: None,
            identify_all: false,
            codecs,
            codecs_window: Default::default(),
            waterfall_center: None,
            #[cfg(test)]
            geom: central::Geom::default(),
            save_message: None,
            page_panels: Vec::new(),
            memories_next: Vec::new(),
            memories_in: Vec::new(),
            starred: false,
            identify_tool: false,
            rx_id,
            silenced: false,
            background: false,
            more: more::MoreUi::default(),
        };
        if let Some(st) = storage
            && app.shot.is_none()
        {
            for p in &mut app.panels {
                if let Some(text) = st.get_string(&rx_key(&storage_key(p.id()), rx_id)) {
                    p.load(&text);
                }
            }
        }
        app.apply_options(&opts);
        if !opts.no_engine {
            let start = opts.autostart || (app.shot.is_none() && app.s.start_on_launch);
            app.spawn_engine(start);
        }
        app
    }

    /// The options for screenshots: the tab, the radio and a sweep.
    fn apply_options(&mut self, opts: &Options) {
        if let Some(t) = &opts.tab {
            let (w, sub) = t.split_once('/').unwrap_or((t.as_str(), ""));
            if let Some(w) = Workspace::ALL.into_iter().find(|x| x.name().eq_ignore_ascii_case(w)) {
                self.s.workspace = w;
            }
            let pick = |tabs: &[pages::SubTab]| tabs.iter().find(|x| x.0.eq_ignore_ascii_case(sub)).map(|x| x.0.to_owned());
            if let Some(n) = pick(pages::SCAN_TABS) {
                self.s.scan_tab = n;
            } else if let Some(n) = pick(pages::HAM_TABS) {
                self.s.ham_tab = n;
            }
        }
        if opts.device.as_deref() == Some("rtlusb") {
            // the RTL-SDR on USB (screenshots of its Radio settings)
            self.s.source.kind = SourceType::RtlUsb;
        } else if let Some(d) = &opts.device {
            let (driver, args) = d.split_once(':').unwrap_or((d.as_str(), ""));
            self.s.source.kind = SourceType::Device;
            self.s.source.device_driver = driver.to_owned();
            self.s.source.device_args = args.to_owned();
        }
        self.more.show = opts.show.clone();
        self.show_tab(opts.show.as_deref());
        if let Some(bands) = &opts.sweep
            && let Some(p) = self.panels.iter_mut().find(|p| p.id() == "scan_fastscan")
        {
            let text = serde_json::json!({ "profile": { "name": "Custom", "bands": bands, "min_dur_s": 0.0 }, "start_on_load": true });
            p.load(&text.to_string());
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

    /// The channel marker: the mode's band, or the receiver's own width.
    fn channel_band(&self) -> (Hz, Hz) {
        let own = self.snap.mode == Some(self.s.mode);
        crate::format::channel_band(self.s.mode, if own { &self.snap.params } else { &[] })
    }

    fn set_offset(&mut self, offset: Hz) {
        let band = self.band();
        let half = band.rate / 2.0;
        self.s.offset = snap_offset(offset, self.s.step()).clamp(-half, half);
    }

    /// The RX tab: the top bar, the left panel, the mode's right panel, the
    /// spectrum and the waterfall.
    fn rx_page(&mut self, ui: &mut Ui) {
        let st = ToolbarState {
            running: self.snap.running,
            engine_ok: self.engine.is_ok(),
            status: &self.snap.status,
            recording: self.recording(),
            adc_peak_db: self.snap.adc_peak_db,
            listen: self.band().center + self.s.offset,
            cleanup: &self.snap.cleanup.stats,
            starred: self.starred,
        };
        let s = &mut self.s;
        let text = &mut self.toolbar_text;
        let tb = Panel::top("toolbar").show(ui, |ui| toolbar(ui, s, &st, text)).inner;
        if tb.mode_changed {
            self.mode_changed();
        }
        if tb.star {
            self.toggle_star();
        }
        if tb.open_memories {
            self.open_panel("store_memories");
        }
        if tb.open_settings {
            self.settings_window.open = true;
        }
        if let Some(f) = tb.tune {
            self.tune_to(f, false);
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
    }

    /// The mode changed (picker or panel): reset what belongs to the old mode.
    fn mode_changed(&mut self) {
        self.s.center = default_frequency(self.s.mode);
        self.s.offset = 0.0;
        self.followed_offset = None;
        self.spectrum.reset_peak();
        self.text.clear();
        if self.s.source.kind == SourceType::TestSignal && self.s.source.test_follows_mode {
            self.s.source.test_mode = self.s.mode;
            self.apply_source();
        }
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

        Panel::top("workspace-tabs").show(ui, |ui| workspace_tabs(ui, &mut self.s));
        if self.s.workspace == Workspace::Rx {
            self.rx_page(ui);
        } else {
            Panel::bottom("status-bar").show(ui, |ui| self.status_bar(ui));
            egui::CentralPanel::default().show(ui, |ui| self.workspace_page(ui));
        }
        about_window(&ctx, &mut self.about_open);
        menu::station_window(&ctx, &mut self.station_open, &mut self.s.station);
        self.settings_ui(&ctx);
        self.codecs_window.show(&ctx, &self.codecs, &mut self.s.codec_dir);
        self.run_panels(&ctx);

        self.sync();

        let polling = self.poll_until.is_some_and(|t| Instant::now() < t);
        if self.snap.running || polling {
            let tap = self.repaint_tap && self.snap.running && !polling;
            ctx.request_repaint_after(if tap { FRAME_WITH_TAP } else { FRAME });
        }
        if let Some(shot) = &mut self.shot {
            shot.tick(&ctx);
        }
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        if self.shot.is_none() {
            eframe::set_value(storage, &rx_key(STORAGE_KEY, self.rx_id), &self.s);
            for p in &self.panels {
                if let Some(text) = p.save() {
                    storage.set_string(&rx_key(&storage_key(p.id()), self.rx_id), text);
                }
            }
        }
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        self.engine.shutdown();
    }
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
mod mouse_tests;
#[cfg(test)]
mod page_tests;
#[cfg(test)]
mod tests;
