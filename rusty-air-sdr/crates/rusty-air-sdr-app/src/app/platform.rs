// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The platform panels in the app: their engine taps, their windows, their
//! places in the main window, and what they ask the app to do.

use super::RustyAirSdrApp;
use crate::panels::{EngineHost, PanelCtx, Requests, Slot};
use egui::Ui;
use std::sync::Arc;

impl RustyAirSdrApp {
    /// Give each panel the new engine (its taps and the decode injector).
    pub(super) fn attach_panels(&mut self) {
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

    /// Run the platform panels: `tick` for all, a window for each open one;
    /// then do what they asked for.
    pub(super) fn run_panels(&mut self, ctx: &egui::Context) {
        if self.panels.is_empty() {
            return;
        }
        let snap = Arc::clone(&self.snap);
        let mut req = Requests::default();
        let mut panels = std::mem::take(&mut self.panels);
        let identify = self.identify.take();
        let identify_all = std::mem::take(&mut self.identify_all);
        for (n, p) in panels.iter_mut().enumerate() {
            let mut cx = PanelCtx {
                snapshot: &snap,
                new_decodes: &self.frame_decodes,
                new_text: &self.frame_text,
                mode: self.s.mode,
                center: self.s.center,
                offset: self.s.offset,
                station: &self.s.station,
                identify,
                identify_all,
                whole_span: self.s.whole_span,
                follow_calls: self.s.follow_calls,
                muted: self.s.muted,
                source: self.sent.source.as_ref(),
                new_memories: &self.memories_in,
                requests: &mut req,
            };
            p.tick(&mut cx);
            let id = p.id().to_owned();
            let mut open = self.s.open_panels.contains(&id);
            // a panel on the page of the workspace tab has no window too
            if !open || self.background || self.page_panels.contains(&p.id()) || self.is_docked(p.id()) {
                continue;
            }
            // with docking on, the window has a handle that docks it
            let handle = self.s.dock.on && self.s.workspace == crate::settings::Workspace::Rx;
            let window = egui::Window::new(p.title().to_owned())
                .id(egui::Id::unique(("platform-panel", p.id())))
                .open(&mut open)
                .default_size([420.0, 320.0])
                // below the top bar, beside the left panel (not over the Start
                // button); each window a step from the last, so none hides another
                .default_pos([380.0 + 28.0 * (n % 10) as f32, 150.0 + 28.0 * (n % 10) as f32])
                .resizable(true)
                // a window cannot go over the menu bar and the tab row
                .constrain_to(below(ctx.content_rect(), self.extras.panel_top));
            crate::widgets::sheet::sheet(ctx, window)
                .show(ctx, |ui| {
                    if handle {
                        super::docking::float_handle(ui, p.id());
                    }
                    p.ui(ui, &mut cx)
                });
            if !open {
                self.s.open_panels.remove(&id);
            }
        }
        self.panels = panels;
        self.page_panels.clear();
        self.memories_in = std::mem::take(&mut self.memories_next);
        // the decodes go to the panels once
        self.frame_decodes.clear();
        self.frame_text.clear();
        self.apply_requests(req);
    }

    /// Let each panel draw its compact controls of `slot` (the left panel).
    /// Returns true when a panel drew something.
    pub(super) fn panel_slot(&mut self, ui: &mut Ui, slot: Slot) -> bool {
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
                identify: None,
                identify_all: None,
                whole_span: self.s.whole_span,
                follow_calls: self.s.follow_calls,
                muted: self.s.muted,
                source: self.sent.source.as_ref(),
                new_memories: &[],
                requests: &mut req,
            };
            drew |= p.slot_ui(slot, ui, &mut cx);
        }
        self.panels = panels;
        self.apply_requests(req);
        drew
    }

    /// Draw a panel (by id) on the page of a workspace tab: its part
    /// `section` when it has one, else its whole window contents. False
    /// when there is no such panel.
    pub(super) fn panel_page(&mut self, ui: &mut Ui, id: &'static str, section: Option<&str>) -> bool {
        let Some(i) = self.panels.iter().position(|p| p.id() == id) else {
            return false;
        };
        let snap = Arc::clone(&self.snap);
        let mut req = Requests::default();
        let mut panels = std::mem::take(&mut self.panels);
        {
            let p = &mut panels[i];
            let mut cx = PanelCtx {
                snapshot: &snap,
                new_decodes: &[],
                new_text: &[],
                mode: self.s.mode,
                center: self.s.center,
                offset: self.s.offset,
                station: &self.s.station,
                identify: None,
                source: self.sent.source.as_ref(),
                new_memories: &[],
                identify_all: None,
                whole_span: self.s.whole_span,
                follow_calls: self.s.follow_calls,
                muted: self.s.muted,
                requests: &mut req,
            };
            ui.push_id(("page-panel", id, section), |ui| {
                if !section.is_some_and(|s| p.section_ui(s, ui, &mut cx)) {
                    p.ui(ui, &mut cx);
                }
            });
        }
        self.panels = panels;
        if !self.page_panels.contains(&id) {
            self.page_panels.push(id);
        }
        self.apply_requests(req);
        true
    }

    /// True while a panel records.
    pub(super) fn recording(&self) -> bool {
        self.panels.iter().any(|p| p.recording())
    }

    /// Open a platform panel's window (by id).
    pub(super) fn open_panel(&mut self, id: &str) {
        if self.panels.iter().any(|p| p.id() == id) {
            self.s.open_panels.insert(id.to_owned());
        }
    }

    /// The star of the top bar: store the tuned frequency and mode in the
    /// memories, or remove them when they are there (the Memory panel does
    /// it in the next frame).
    pub(super) fn toggle_star(&mut self) {
        let (freq, mode) = (self.s.center + self.s.offset, self.s.mode);
        if !freq.is_finite() || freq <= 0.0 {
            return;
        }
        let info = rusty_air_sdr_modes::registry::info(mode);
        self.memories_next.push(crate::panels::NewMemory {
            freq_hz: freq,
            mode: mode.0.to_owned(),
            name: format!("{} {:.4} MHz", info.map_or(mode.0, |i| i.name), freq / 1e6),
            group: String::new(),
            bandwidth_hz: info.map_or(0.0, |i| i.bandwidth),
            toggle: true,
        });
        // lit at once; the panel confirms it in the next frame
        self.starred = !self.starred;
        self.egui_ctx.request_repaint();
    }

    /// Do what the panels asked for.
    pub(super) fn apply_requests(&mut self, req: Requests) {
        crate::panels::iq_request::post(req.record_iq);
        if let Some(on) = req.search_on {
            self.search_on = on;
        }
        for id in req.open {
            self.open_panel(id);
        }
        self.memories_next.extend(req.memories);
        if let Some(b) = req.starred {
            self.starred = b;
        }
        if let Some(p) = req.open_file {
            // rate and centre come from the file (SigMF, WAV header or name)
            let f = &mut self.s.source;
            (f.kind, f.file_path) = (crate::settings::SourceType::File, p);
            f.file_rate.clear();
            f.file_center.clear();
        }
        if req.start && !self.snap.running {
            self.start();
        }
        if let Some(m) = req.mode
            && rusty_air_sdr_modes::registry::info(m).is_some()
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
            if let rusty_air_sdr_engine::Command::SetMute(m) = c {
                // the top bar and the settings follow (sync sends the command)
                self.s.muted = m;
                continue;
            }
            self.send(c);
        }
    }
}

/// `rect` without the part above `top` (when that leaves a usable area).
fn below(rect: egui::Rect, top: f32) -> egui::Rect {
    let mut r = rect;
    if top > r.top() && top < r.bottom() - 200.0 {
        r.min.y = top;
    }
    r
}
