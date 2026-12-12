// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Platform panels: the windows of the features that are not modes (the
//! history and memories, the scanner, the map, the radio drivers, the tools,
//! the ham log, transmit...). Each platform package owns one file here
//! (`<package>.rs`) with `pub fn panels() -> Vec<Box<dyn Panel>>`, and its
//! crates under `crates/`. The list in [`all`] is complete: a package edits
//! only its own file, never this one or `app.rs`.
//!
//! The app shows each registered panel in the menu of its [`PanelGroup`].
//! An open panel is a window. Each frame the app calls [`Panel::tick`] on every
//! panel (open or not) and [`Panel::ui`] on the open ones. A panel never waits
//! on the engine: it reads the snapshot and the new decodes in [`PanelCtx`],
//! and asks for changes through it.

// The API is for the packages; parts are unused while their files are empty.
#![allow(dead_code)]

mod job;
pub(crate) use job::spawn_job;
pub mod audio;
pub mod geo;
pub mod ham;
pub mod iq_request;
pub mod net;
pub mod scan;
pub mod sdr;
pub mod store;
pub mod swarm;
pub mod toolbox;
pub mod tools;
pub mod tx;
pub mod videogen;
pub mod wide;

use egui::Ui;
use rusty_air_sdr_core::{Decode, Hz, ModeId, SourceKind, Station, TextOut};
use rusty_air_sdr_engine::{Command, DecodeInjector, Snapshot, Tap, TapId};

/// Every panel of every package, in menu order. One line per package.
pub fn all() -> Vec<Box<dyn Panel>> {
    let mut v = Vec::new();
    v.extend(sdr::panels());
    v.extend(audio::panels());
    v.extend(wide::panels());
    v.extend(tx::panels());
    v.extend(scan::panels());
    v.extend(store::panels());
    v.extend(geo::panels());
    v.extend(tools::panels());
    v.extend(toolbox::panels());
    v.extend(videogen::panels());
    v.extend(ham::panels());
    v.extend(net::panels());
    v.extend(swarm::panels());
    v
}

/// The menu that lists a panel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum PanelGroup {
    /// Radios, rig control, recording, wideband receivers, transmit.
    Radio,
    /// Scanner, sweeps, scheduler, watchlists, automations.
    Scan,
    /// History, sessions, memories, band plans, exports.
    Data,
    /// Map, passes, propagation, tracks.
    Map,
    /// Measurement and analysis tools.
    Tools,
    /// Amateur radio: log, spots, Winlink, EchoLink.
    Ham,
    /// Servers, feeds, MQTT, MCP.
    Network,
}

impl PanelGroup {
    pub const ALL: [PanelGroup; 7] =
        [PanelGroup::Radio, PanelGroup::Scan, PanelGroup::Data, PanelGroup::Map, PanelGroup::Tools, PanelGroup::Ham, PanelGroup::Network];

    /// The menu title.
    pub fn name(self) -> &'static str {
        match self {
            PanelGroup::Radio => "Radio",
            PanelGroup::Scan => "Scan",
            PanelGroup::Data => "Data",
            PanelGroup::Map => "Map",
            PanelGroup::Tools => "Tools",
            PanelGroup::Ham => "Ham",
            PanelGroup::Network => "Network",
        }
    }
}

/// Places of the main window where a panel may draw a few compact
/// controls (see [`Panel::slot_ui`]). The full controls stay in its window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Slot {
    /// The Record section of the left panel (record, rewind, clip).
    Record,
    /// The Presets section of the left panel.
    Presets,
    /// The Tuner section of the left panel: the known frequencies of the mode.
    KnownFrequencies,
}

/// A window of a platform package.
pub trait Panel {
    /// Stable unique key, `[a-z0-9_]`, prefixed with the package name
    /// ("store_history", "scan_lists"). The settings file uses it.
    fn id(&self) -> &'static str;
    /// The window title and the menu entry.
    fn title(&self) -> &str;
    fn group(&self) -> PanelGroup;
    /// The engine started (also after a restart): add taps and keep the
    /// decode injector if you need them. Taps of the old engine are gone.
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        let _ = engine;
    }
    /// Called each frame, open or not: take what is new (for example to
    /// raise an alert). Must be quick.
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        let _ = cx;
    }
    /// Draw the window contents.
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>);
    /// Draw compact controls in a place of the main window. Return false
    /// (the default) when the panel has nothing for this slot.
    fn slot_ui(&mut self, slot: Slot, ui: &mut Ui, cx: &mut PanelCtx<'_>) -> bool {
        let _ = (slot, ui, cx);
        false
    }
    /// Draw one named part of the panel on a page of a workspace tab
    /// (for example "awards" of the logbook). Return false (the default)
    /// when the panel has no such part: the page then draws [`Panel::ui`].
    fn section_ui(&mut self, section: &str, ui: &mut Ui, cx: &mut PanelCtx<'_>) -> bool {
        let _ = (section, ui, cx);
        false
    }
    /// True while the panel records something (the "rec" light of the top bar).
    fn recording(&self) -> bool {
        false
    }
    /// The panel's own settings as text (JSON), saved with the app settings.
    fn save(&self) -> Option<String> {
        None
    }
    /// Read the text that `save` gave. Bad text must not panic.
    fn load(&mut self, saved: &str) {
        let _ = saved;
    }
}

/// What a panel may do with a new engine (see [`Panel::attach`]).
pub struct EngineHost<'a> {
    pub(crate) add: &'a mut dyn FnMut(Box<dyn Tap>) -> Option<TapId>,
    pub(crate) injector: Option<DecodeInjector>,
}

impl EngineHost<'_> {
    /// Add a tap to the engine (see `rusty_air_sdr_engine::tap` for the rules).
    pub fn add_tap(&mut self, tap: Box<dyn Tap>) -> Option<TapId> {
        (self.add)(tap)
    }

    /// A handle that puts decodes from other threads into the decode stream.
    pub fn decode_injector(&self) -> Option<DecodeInjector> {
        self.injector.clone()
    }
}

/// What the app asks for after the panels ran (see [`PanelCtx`]).
#[derive(Debug, Default)]
pub struct Requests {
    pub center: Option<Hz>,
    pub offset: Option<Hz>,
    pub mode: Option<ModeId>,
    pub station: Option<Station>,
    pub commands: Vec<Command>,
    /// Panels to open (ids), for example from a button in a slot.
    pub open: Vec<&'static str>,
    /// Start the receiver (as the Start button does).
    pub start: bool,
    /// Frequencies to put in the memories (the Memories panel takes them
    /// in the next frame, see [`PanelCtx::new_memories`]).
    pub memories: Vec<NewMemory>,
    /// The Memories panel says each frame if the tuned frequency and mode
    /// are in the memories (the star of the top bar).
    pub starred: Option<bool>,
    /// Make this IQ file the source (the Recording library).
    pub open_file: Option<String>,
    /// Start (`Some(true)`) or stop (`Some(false)`) the IQ recording of the
    /// recorder (Recorder panel, its format and folder). See `iq_request`.
    pub record_iq: Option<bool>,
    /// The search panel says each frame if it finds, identifies and decodes
    /// the carriers of the span (the switch above the spectrum shows it).
    pub search_on: Option<bool>,
}

/// A frequency that a panel asks to keep in the memories.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct NewMemory {
    pub freq_hz: f64,
    /// Mode id ("fm"); empty: none.
    pub mode: String,
    pub name: String,
    pub group: String,
    pub bandwidth_hz: f64,
    /// The star of the top bar: when this frequency and mode are in the
    /// memories already, remove them (one press stores, the next removes).
    pub toggle: bool,
}

/// Most commands the panels may ask for in one frame.
pub const MAX_PANEL_COMMANDS: usize = 64;

/// What a panel sees and may change in one frame.
pub struct PanelCtx<'a> {
    /// The latest engine snapshot.
    pub snapshot: &'a Snapshot,
    /// The decodes that came since the last frame.
    pub new_decodes: &'a [Decode],
    /// The running text that came since the last frame.
    pub new_text: &'a [TextOut],
    /// The selected mode, the centre and the offset of the top bar.
    pub mode: ModeId,
    pub center: Hz,
    pub offset: Hz,
    pub station: &'a Station,
    /// The user asked on the spectrum to identify the signal in this region
    /// (low and high edge, Hz from the centre). The identifier panel takes it.
    pub identify: Option<(Hz, Hz)>,
    /// The user asked on the spectrum to identify all the signals of the
    /// span (`Some(true)`), or to stop that (`Some(false)`, the switch above
    /// the spectrum). The search panel takes it.
    pub identify_all: Option<bool>,
    /// The "Whole span" and "Follow calls" switches above the spectrum.
    pub whole_span: bool,
    pub follow_calls: bool,
    /// The main audio is muted (the top bar's mute).
    pub muted: bool,
    /// The source the engine was told to open (None: not yet).
    pub source: Option<&'a SourceKind>,
    /// Frequencies that panels asked to keep in the last frame (the
    /// Memories panel stores them).
    pub new_memories: &'a [NewMemory],
    pub(crate) requests: &'a mut Requests,
}

impl PanelCtx<'_> {
    /// Tune: the top bar follows. None keeps the value.
    pub fn tune(&mut self, center: Option<Hz>, offset: Option<Hz>) {
        if let Some(c) = center.filter(|c| c.is_finite() && *c >= 0.0) {
            self.requests.center = Some(c);
        }
        if let Some(o) = offset.filter(|o| o.is_finite()) {
            self.requests.offset = Some(o);
        }
    }

    /// Change the mode, as the mode picker does.
    pub fn set_mode(&mut self, mode: ModeId) {
        self.requests.mode = Some(mode);
    }

    /// Change the user's station (it is saved, and sent to the engine).
    pub fn set_station(&mut self, station: Station) {
        self.requests.station = Some(station);
    }

    /// Start the receiver, as the Start button does.
    pub fn start_receiver(&mut self) {
        self.requests.start = true;
    }

    /// Keep a frequency in the memories.
    pub fn add_memory(&mut self, m: NewMemory) {
        if m.freq_hz.is_finite() && m.freq_hz > 0.0 && self.requests.memories.len() < MAX_PANEL_COMMANDS {
            self.requests.memories.push(m);
        }
    }

    /// Open the window of a panel (by id).
    pub fn open_panel(&mut self, id: &'static str) {
        if !self.requests.open.contains(&id) {
            self.requests.open.push(id);
        }
    }

    /// Send another command to the engine (a receiver setting, the gain).
    /// Use [`PanelCtx::tune`] and [`PanelCtx::set_mode`] for the frequency
    /// and the mode, so the top bar follows. False when too many this frame.
    pub fn send(&mut self, c: Command) -> bool {
        if self.requests.commands.len() >= MAX_PANEL_COMMANDS
            || matches!(c, Command::Shutdown | Command::SetCenter(_) | Command::SetOffset(_) | Command::SetMode(_) | Command::SetStation(_))
        {
            return false;
        }
        self.requests.commands.push(c);
        true
    }
}

/// The settings key of a panel's saved text.
pub fn storage_key(id: &str) -> String {
    format!("panel.{id}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn ids_are_unique_and_well_formed() {
        let mut seen = HashSet::new();
        for p in all() {
            let id = p.id();
            assert!(!id.is_empty() && id.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_'), "bad panel id {id:?}");
            assert!(seen.insert(id), "panel id {id} twice");
            assert!(!p.title().is_empty());
        }
    }

    /// A panel that uses the whole API, as a package would.
    struct Demo {
        tap: Option<TapId>,
        injector: Option<DecodeInjector>,
        seen: usize,
        drawn: bool,
    }

    impl Panel for Demo {
        fn id(&self) -> &'static str {
            "demo_panel"
        }
        fn title(&self) -> &str {
            "Demo"
        }
        fn group(&self) -> PanelGroup {
            PanelGroup::Tools
        }
        fn attach(&mut self, engine: &mut EngineHost<'_>) {
            let (tap, _rx) = rusty_air_sdr_engine::DecodeTap::new("demo", 16);
            self.tap = engine.add_tap(Box::new(tap));
            self.injector = engine.decode_injector();
        }
        fn tick(&mut self, cx: &mut PanelCtx<'_>) {
            self.seen += cx.new_decodes.len();
        }
        fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
            ui.label(format!("{} decodes", self.seen));
            self.drawn = true;
            cx.tune(None, Some(200_000.0));
        }
        fn save(&self) -> Option<String> {
            Some(self.seen.to_string())
        }
        fn load(&mut self, saved: &str) {
            self.seen = saved.parse().unwrap_or(0);
        }
    }

    #[test]
    fn a_panel_in_the_app() {
        use crate::app::{RustyAirSdrApp, Options};
        use eframe::App as _;
        let ctx = egui::Context::default();
        let cc = eframe::CreationContext::_new_kittest(ctx.clone());
        let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
        let demo = Demo { tap: None, injector: None, seen: 0, drawn: false };
        app.test_add_panel(Box::new(demo), true);
        let mut frame = eframe::Frame::_new_kittest();
        let input = || egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 840.0))),
            ..Default::default()
        };
        for i in 0..5 {
            if i == 2 {
                app.test_push_decodes(vec![Decode::new(ModeId("ais"), "x"); 3]);
            }
            let mut out = ctx.run_ui(input(), |ui| app.ui(ui, &mut frame));
            out.textures_delta.clear();
        }
        let (offset, saved) = app.test_panel_state();
        assert_eq!(offset, 200_000.0);
        assert_eq!(saved.as_deref(), Some("3"));
    }

    #[test]
    fn ctx_refuses_tuning_commands_and_bad_values() {
        let snap = Snapshot::default();
        let st = Station::default();
        let mut r = Requests::default();
        let mut cx = PanelCtx {
            snapshot: &snap,
            new_decodes: &[],
            new_text: &[],
            mode: ModeId("fm"),
            center: 100e6,
            offset: 0.0,
            station: &st,
            identify: None,
            identify_all: None,
            whole_span: false,
            follow_calls: false,
            muted: false,
            source: None,
            new_memories: &[],
            requests: &mut r,
        };
        assert!(!cx.send(Command::SetCenter(1.0)));
        assert!(!cx.send(Command::Shutdown));
        assert!(cx.send(Command::SetGain(None)));
        cx.tune(Some(f64::NAN), Some(5.0));
        cx.set_mode(ModeId("ais"));
        assert_eq!(r.center, None);
        assert_eq!(r.offset, Some(5.0));
        assert_eq!(r.mode, Some(ModeId("ais")));
        assert_eq!(r.commands.len(), 1);
    }
}
