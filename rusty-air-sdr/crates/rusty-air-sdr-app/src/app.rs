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
mod no_signal;
mod docking;
mod docking_menu;
mod lessons;
mod link;
mod menu;
mod mobile;
mod mode_pick;
mod more;
mod options;
mod palette;
mod pages;
mod platform;
mod plot_mouse;
mod plot_tools;
mod plot_touch;
mod right;
mod rx_page;
mod settings_window;
mod side;
mod status;
mod tour_ui;
mod view_menu;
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
use crate::widgets::toolbar::{ToolbarText, workspace_tabs};
use crate::widgets::waterfall::Waterfall;
use egui::{Panel, Ui};
use rusty_air_sdr_core::{Decode, Hz, ModeId, SourceKind, Station, TextOut};
use rusty_air_sdr_engine::{CleanupBank, Snapshot};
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
    /// The size of the window in points (a screenshot of the phone layout).
    pub size: Option<(f32, f32)>,
    /// The zoom of the spectrum (a screenshot of a zoomed view).
    pub zoom: Option<f32>,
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
    /// The gain stages as the engine has them (`Command::SetGainStage`).
    stages: std::collections::BTreeMap<String, f32>,
    volume: Option<f32>,
    muted: Option<bool>,
    fft: Option<usize>,
    /// The part of the band on the screen (`Command::SetSpectrumView`).
    view: Option<Option<(f64, f64)>>,
    station: Option<Station>,
    dc_mode: Option<rusty_air_sdr_engine::DcMode>,
    station_search: Option<bool>,
    /// The saved settings of the mode, as the engine has them.
    params: Option<std::collections::BTreeMap<String, String>>,
    iq_correction: Option<bool>,
    bias_tee: Option<bool>,
    rf_amp: Option<bool>,
    ppm: Option<f64>,
    cleanup: Option<CleanupBank>,
    radio: Option<rusty_air_sdr_core::RadioSettings>,
    rate: Option<Option<f64>>,
    second: Option<Option<rusty_air_sdr_engine::SecondSpec>>,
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

pub struct RustyAirSdrApp {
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
    /// The "Check for updates" button of the menu bar.
    update_check: crate::update_check::UpdateCheck,
    theme_applied: Option<(Theme, bool, crate::prefs::Accent)>,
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
    /// The user asked to identify all the signals of the span (`Some(true)`) or to stop that
    /// (`Some(false)`, the switch above the spectrum); the search panel takes it.
    identify_all: Option<bool>,
    /// The search panel's last report: it finds, identifies and decodes every carrier of the span.
    search_on: bool,
    /// The user's speech codec plug-ins (installed for the voice modes at start) and Help > Voice codecs.
    codecs: Arc<rusty_air_sdr_codecs::Codecs>,
    codecs_window: crate::widgets::codecs::CodecsWindow,
    /// The band centre that the waterfall history is lined up with.
    waterfall_center: Option<Hz>,
    /// The part of the band that the spectrum shows (fractions), for the engine.
    spectrum_view: Option<(f64, f64)>,
    /// `Options::zoom`, until it is set.
    zoom_option: Option<f32>,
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
    /// The command palette and the other commands of the menus.
    extras: view_menu::Extras,
    /// Decodes that came since the mode was chosen (the status bar).
    decode_count: u64,
    /// The number of this receiver (1..=4), see `crate::receivers`.
    pub(crate) rx_id: u8,
    /// Another receiver plays its sound: this one is silent.
    pub(crate) silenced: bool,
    /// Not the receiver on the screen: the panels work, but draw nothing.
    background: bool,
    /// Radio settings and the Tuner section.
    more: more::MoreUi,
    /// The dock space of View > Docking.
    dock: docking::DockUi,
    /// The tour on the screen.
    tour: tour_ui::TourUi,
    /// The phone layout.
    mobile: mobile::MobileUi,
}

impl RustyAirSdrApp {
    pub fn new(cc: &eframe::CreationContext<'_>, opts: Options) -> Self {
        Self::with_id(&cc.egui_ctx, cc.storage, opts, 1)
    }

    /// Receiver `rx_id`; the receivers after the first keep their settings
    /// under their own keys (`rx_key`).
    pub fn with_id(ctx: &egui::Context, storage: Option<&dyn eframe::Storage>, opts: Options, rx_id: u8) -> Self {
        #[cfg(test)]
        crate::test_dirs::isolate();
        let shot = opts.screenshot.clone().map(|p| Shot::new(p, opts.screenshot_frames));
        // a screenshot uses the defaults, so it looks the same on every machine
        let saved = match (&shot, storage) {
            // also the key from before the rename, and every field that still reads
            (None, Some(st)) => crate::settings_load::load(
                st,
                &rx_key(STORAGE_KEY, rx_id),
                &rx_key(crate::settings_load::OLD_STORAGE_KEY, rx_id),
            ),
            _ => None,
        };
        // the first start of a new install: the tour opens by itself
        let fresh = saved.is_none() && storage.is_some() && shot.is_none() && rx_id == 1;
        let s = saved.unwrap_or_default().sanitized();
        let extra = (!s.codec_dir.trim().is_empty()).then(|| std::path::PathBuf::from(s.codec_dir.trim()));
        let codecs = rusty_air_sdr_codecs::install_system(extra);
        let mut app = RustyAirSdrApp {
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
            update_check: Default::default(),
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
            identify_all: None,
            search_on: false,
            codecs,
            codecs_window: Default::default(),
            waterfall_center: None,
            spectrum_view: None,
            zoom_option: None,
            #[cfg(test)]
            geom: central::Geom::default(),
            save_message: None,
            page_panels: Vec::new(),
            memories_next: Vec::new(),
            memories_in: Vec::new(),
            starred: false,
            identify_tool: false,
            extras: view_menu::Extras::default(),
            decode_count: 0,
            rx_id,
            silenced: false,
            background: false,
            more: more::MoreUi::default(),
            dock: docking::DockUi::default(),
            tour: tour_ui::TourUi::default(),
            mobile: mobile::MobileUi::default(),
        };
        app.dock.load(&app.s.dock.tree);
        app.tour_auto_start(&opts, fresh);
        if let Some(st) = storage
            && app.shot.is_none()
        {
            for p in &mut app.panels {
                if let Some(text) = st.get_string(&rx_key(&storage_key(p.id()), rx_id)) {
                    p.load(&text);
                }
            }
        }
        if app.s.prefs.startup_fixed && app.s.prefs.startup_hz > 0.0 && storage.is_some() {
            (app.s.center, app.s.offset) = (app.s.prefs.startup_hz, 0.0);
        }
        // the first start with saved settings: the lessons open by themselves
        app.extras.lessons.open = storage.is_some() && app.shot.is_none() && !app.s.prefs.first_run_done;
        app.apply_options(&opts);
        if !opts.no_engine {
            let start = opts.autostart || (app.shot.is_none() && app.s.start_on_launch);
            app.spawn_engine(start);
        }
        app
    }

    fn band(&self) -> Band {
        let snap = &self.snap;
        let center = if snap.center > 0.0 && snap.center.is_finite() { snap.center } else { self.s.center };
        let rate = if snap.sample_rate > 0.0 && snap.sample_rate.is_finite() {
            snap.sample_rate
        } else {
            rusty_air_sdr_modes::registry::info(self.s.mode).map_or(2.4e6, |i| i.source_rate)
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

    /// The mode changed (a panel, a scan, a memory): reset what belongs to
    /// the old mode. The tuned frequency stays (the caller tunes when it
    /// wants to; the user's own pick is `mode_picked`). The only exception
    /// is the test signal that follows the mode: that source is made at the
    /// frequency of its mode.
    fn mode_changed(&mut self) {
        self.followed_offset = None;
        self.decode_count = 0;
        self.spectrum.reset_peak();
        self.text.clear();
        if self.s.source.kind == SourceType::TestSignal && self.s.source.test_follows_mode {
            self.s.center = default_frequency(self.s.mode);
            self.s.offset = 0.0;
            self.s.source.test_mode = self.s.mode;
            self.apply_source();
        }
    }
}

impl eframe::App for RustyAirSdrApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.apply_theme(&ctx);
        if self.shot.is_none() && (ctx.zoom_factor() - self.s.ui_scale).abs() > 1e-3 {
            ctx.set_zoom_factor(self.s.ui_scale);
        }
        self.poll();
        self.cpu.sample();
        self.shortcuts(&ctx);

        self.mobile.on = self.phone(&ctx);
        self.apply_touch(&ctx);
        if self.mobile.on {
            self.phone_ui(ui);
        } else {
            crate::widgets::sheet::set_area(&ctx, None);
            Panel::top("menu-bar").show(ui, |ui| self.menu(ui));
            Panel::top("workspace-tabs").show(ui, |ui| workspace_tabs(ui, &mut self.s));
            self.extras.panel_top = ui.available_rect_before_wrap().top();
            if self.s.workspace == Workspace::Rx {
                self.rx_page(ui);
            } else {
                Panel::bottom("status-bar").show(ui, |ui| self.status_bar(ui));
                egui::CentralPanel::default().show(ui, |ui| self.workspace_page(ui));
            }
        }
        about_window(&ctx, &mut self.about_open);
        menu::station_window(&ctx, &mut self.station_open, &mut self.s.station, self.s.prefs.streamer);
        self.settings_ui(&ctx);
        self.picker_poll(&ctx);
        // the "codec missing" badge of a voice mode opens the window that tells how to install the codec
        if crate::widgets::receiver::take_open_codecs(&ctx) {
            self.codecs_window.open = true;
        }
        self.codecs_window.show(&ctx, &self.codecs, &mut self.s.codec_dir);
        self.run_panels(&ctx);
        self.palette_ui(&ctx);
        // one guide at a time: the lessons wait while a tour is open
        if !self.tour.is_open() {
            self.lessons_ui(&ctx);
        }
        self.tour_ui(&ctx);
        // a copy or a save that shows nothing else gets a note above the bottom bars
        crate::notice::ui(&ctx, if self.mobile.on { 84.0 } else { 60.0 });

        self.sync();

        let polling = self.poll_until.is_some_and(|t| Instant::now() < t);
        if self.snap.running || polling {
            let tap = self.repaint_tap && self.snap.running && !polling;
            let hidden = ctx.input(|i| i.viewport().minimized == Some(true) || i.viewport().focused == Some(false));
            ctx.request_repaint_after(self.s.prefs.frame_period(if tap { FRAME_WITH_TAP } else { FRAME }, hidden));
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
mod act_button_tests;
#[cfg(test)]
mod audit_tests;
#[cfg(test)]
mod dock_tests;
#[cfg(test)]
mod flow_tests;
#[cfg(test)]
mod notice_tests;
#[cfg(test)]
mod gain_tests;
#[cfg(test)]
mod mobile_tests;
#[cfg(test)]
mod mouse_tests;
#[cfg(test)]
mod off_state_tests;
#[cfg(test)]
mod page_tests;
#[cfg(test)]
mod right_tests;
#[cfg(test)]
mod tests;
