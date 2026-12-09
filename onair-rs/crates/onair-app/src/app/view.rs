// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The view of the spectrum and the waterfall, and the tuning with the
//! mouse, as in the C++ app (app/gfx/plots.cpp, app/ui/toolbar.cpp):
//!
//! * The wheel zooms the frequency around the pointer. Ctrl+wheel zooms the
//!   frequency also over the channel. Shift+wheel zooms the dB range.
//! * The wheel over the channel tunes by the tuning step.
//! * A drag pans the view. A pan past the edge of the band retunes the radio
//!   centre; the channel stays at its frequency.
//! * A drag on the channel marker moves the channel.
//! * A click tunes there: inside the band only the channel moves, near or
//!   past the edge the radio centre goes to the click.
//! * A double click or the Home key shows the whole band.
//!
//! The zoom slider stays in step with the wheel (both change
//! `Settings::zoom`); the slider zooms around the channel.

use super::OnAirApp;
use crate::format::{mode_band, snap_offset};
use crate::settings::{MAX_ZOOM, SourceType};
use crate::widgets::spectrum::{Band, TunePlan, ViewInput, WHEEL_ZOOM, drag_retune, pan, tune_plan, zoom_about, zoom_levels, zoom_window};
use onair_core::Hz;

/// Half-width in points of the grip of the channel marker (as the C++ 7 px).
const MARKER_GRIP: f64 = 7.0;

/// What a drag on the plots does.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Drag {
    /// The view moves (and the radio, past the band).
    Pan,
    /// The channel marker moves: the channel frequency at the start and the
    /// movement so far (fraction of the plot width).
    Marker { start: Hz, moved: f64 },
}

/// The state of the view between frames.
#[derive(Debug, Clone, Default)]
pub(super) struct ViewState {
    /// The centre of the visible part when zoomed (Hz, absolute).
    pub focus: Option<Hz>,
    /// The zoom that `focus` belongs to (a different `Settings::zoom` came
    /// from the slider or a button).
    pub zoom: f32,
    pub drag: Option<Drag>,
    /// Wheel notches over the channel that are not a whole step yet.
    pub wheel_acc: f32,
    /// The band centre of the last frame (a retune moves the view).
    pub last_center: Option<Hz>,
    /// Low edge and width of the view the waterfall rows belong to.
    pub waterfall: Option<(Hz, f64)>,
    /// The input of the spectrum in this frame (the waterfall adds its own).
    pub input: ViewInput,
    /// Where the spectrum plot was last frame (tests).
    pub plot_rect: Option<egui::Rect>,
}

/// Both plots' input of one frame: the plots share the frequency axis.
pub(super) fn merge(a: ViewInput, b: ViewInput) -> ViewInput {
    ViewInput {
        hover: a.hover.or(b.hover),
        click: a.click.or(b.click),
        double_click: a.double_click || b.double_click,
        drag_start: a.drag_start.or(b.drag_start),
        drag_dx: a.drag_dx + b.drag_dx,
        dragging: a.dragging || b.dragging,
        wheel: a.wheel + b.wheel,
        wheel_ctrl: a.wheel_ctrl + b.wheel_ctrl,
        wheel_shift: a.wheel_shift + b.wheel_shift,
        home: a.home || b.home,
    }
}

impl OnAirApp {
    /// False for a recording: its centre is fixed.
    pub(super) fn can_retune(&self) -> bool {
        self.s.source.kind != SourceType::File
    }

    /// The radio centre that a new offset is relative to: the centre asked
    /// for (it can be ahead of the engine), or the file's centre.
    fn tune_center(&self, band: Band) -> Hz {
        if self.can_retune() && self.s.center.is_finite() && self.s.center > 0.0 { self.s.center } else { band.center }
    }

    /// Tune to `target` (Hz, absolute), as a click on the spectrum or the
    /// frequency readout of the C++ app: inside the band only the channel
    /// moves, else the radio centre goes there. `snap`: round to the
    /// tuning step (a click; a typed frequency is kept as it is).
    pub(super) fn tune_to(&mut self, target: Hz, snap: bool) {
        if !target.is_finite() {
            return;
        }
        let band = self.band();
        let center = self.tune_center(band);
        let step = if snap { self.s.step() } else { 0.0 };
        match tune_plan(target, center, band.rate, self.can_retune()) {
            TunePlan::Offset(o) => {
                let half = band.rate / 2.0;
                self.s.offset = snap_offset(o, step).clamp(-half, half);
            }
            TunePlan::Center(c) => {
                self.s.center = snap_offset(c, step).max(1.0);
                self.s.offset = 0.0;
            }
        }
    }

    /// The visible part of the band and its bins. A new zoom from the slider
    /// keeps the channel at its place on the screen; a retune that moves the
    /// channel out of view centres it.
    pub(super) fn visible(&mut self, band: Band, n: usize, channel: Hz) -> (Band, std::ops::Range<usize>) {
        let v = &mut self.view;
        let moved = v.last_center.is_some_and(|c| c != band.center);
        v.last_center = Some(band.center);
        if self.s.zoom <= 1.0 {
            v.focus = None;
            v.zoom = 1.0;
            return zoom_window(band, n, 1.0, band.center);
        }
        let mut focus = match v.focus {
            None => channel,
            Some(f) if (v.zoom - self.s.zoom).abs() > 1e-6 => {
                // the slider (or a button) changed the zoom: zoom around the channel
                let (old, _) = zoom_window(band, n, v.zoom.max(1.0), f);
                if (old.lo()..=old.hi()).contains(&channel) && old.rate > 0.0 {
                    let frac = (channel - old.lo()) / old.rate;
                    zoom_about(band, old, v.zoom.max(1.0), self.s.zoom / v.zoom.max(1.0), frac, MAX_ZOOM).1
                } else {
                    channel
                }
            }
            Some(f) => f,
        };
        let (vis, _) = zoom_window(band, n, self.s.zoom, focus);
        if moved && v.drag.is_none() && !(vis.lo()..=vis.hi()).contains(&channel) {
            focus = channel;
        }
        v.focus = Some(focus);
        v.zoom = self.s.zoom;
        zoom_window(band, n, self.s.zoom, focus)
    }

    /// Act on the mouse and the keys of the plots. `vis` is the visible part
    /// of `band`, `width` the plot width in points.
    pub(super) fn view_input(&mut self, inp: ViewInput, band: Band, vis: Band, width: f32) {
        if !inp.any() {
            if !inp.dragging {
                self.view.drag = None;
            }
            return;
        }
        let at = |f: f64| vis.lo() + f * vis.rate;
        let channel = band.center + self.s.offset;
        let hz_per_pt = vis.rate / f64::from(width.max(1.0));
        let (b_lo, b_hi) = mode_band(self.s.mode);
        let grip = MARKER_GRIP * hz_per_pt;
        let on_marker = |f: Hz| f >= channel + b_lo - grip && f <= channel + b_hi + grip;

        if inp.double_click || inp.home {
            self.s.zoom = 1.0;
            self.view.focus = None;
            self.view.zoom = 1.0;
        }
        // the wheel: zoom around the pointer, or tune over the channel
        let over_marker = inp.hover.is_some_and(|h| on_marker(at(h)));
        let zoom_notches = inp.wheel_ctrl + if over_marker { 0.0 } else { inp.wheel };
        if zoom_notches != 0.0
            && let Some(h) = inp.hover
        {
            let (z, f) = zoom_about(band, vis, self.s.zoom, WHEEL_ZOOM.powf(zoom_notches), h, MAX_ZOOM);
            self.s.zoom = z;
            self.view.zoom = z;
            self.view.focus = (z > 1.0).then_some(f);
        }
        if over_marker && inp.wheel != 0.0 {
            self.view.wheel_acc += inp.wheel;
            let steps = self.view.wheel_acc.trunc();
            self.view.wheel_acc -= steps;
            if steps != 0.0 {
                self.tune_to(channel + f64::from(steps) * self.s.step(), true);
            }
        }
        if inp.wheel_shift != 0.0 {
            let (lo, hi) = zoom_levels((self.s.spec_min_db, self.s.spec_max_db), WHEEL_ZOOM.powf(inp.wheel_shift));
            self.s.spec_min_db = lo.max(-200.0);
            self.s.spec_max_db = hi.min(20.0);
            self.s.auto_range = false;
            self.s.wf_max_db = self.s.spec_max_db - 10.0;
            self.s.wf_min_db = self.s.spec_min_db + 10.0;
        }

        // a drag: on the channel marker it moves the channel, elsewhere it pans
        if let Some(f) = inp.drag_start {
            let f = at(f);
            self.view.drag = Some(if on_marker(f) { Drag::Marker { start: channel, moved: 0.0 } } else { Drag::Pan });
        }
        if inp.dragging && inp.drag_dx != 0.0 {
            match self.view.drag {
                Some(Drag::Marker { start, moved }) => {
                    let moved = moved + inp.drag_dx;
                    self.view.drag = Some(Drag::Marker { start, moved });
                    self.tune_to(start + moved * vis.rate, true);
                }
                Some(Drag::Pan) | None => {
                    self.view.drag = Some(Drag::Pan);
                    self.pan_by(band, vis, -inp.drag_dx * vis.rate);
                }
            }
        } else if !inp.dragging && inp.drag_start.is_none() {
            self.view.drag = None;
        }

        // a click tunes there (not at the end of a drag)
        if let Some(f) = inp.click {
            self.tune_to(at(f), true);
        }
    }

    /// Pan the view by `dhz`; past the band the radio centre follows.
    fn pan_by(&mut self, band: Band, vis: Band, dhz: Hz) {
        let req = Band { center: self.tune_center(band), rate: band.rate };
        // start from the focus, not from the view rounded to whole bins (the
        // rounding would add up over the frames of a drag)
        let vis = match self.view.focus {
            Some(f) if self.s.zoom > 1.0 => {
                Band { center: f.clamp(band.lo() + vis.rate / 2.0, band.hi() - vis.rate / 2.0), rate: vis.rate }
            }
            _ => vis,
        };
        // the view as it lies in the band asked for (the engine can lag)
        let vis = Band { center: vis.center + (req.center - band.center), rate: vis.rate };
        let (mut focus, over) = pan(req, vis, dhz);
        if over != 0.0 && self.can_retune() {
            let (c, o) = drag_retune(req.center, req.center + self.s.offset, over, band.rate);
            focus += c - req.center;
            self.s.center = c.max(1.0);
            self.s.offset = o;
        }
        // the focus is relative to the band the engine shows now
        let focus = focus - (req.center - band.center);
        if self.s.zoom > 1.0 {
            self.view.focus = Some(focus);
            self.view.zoom = self.s.zoom;
        }
    }

    /// Keep the waterfall history at its frequencies when the view moves:
    /// shift it by whole columns; clear it when the width of the view changes.
    pub(super) fn follow_waterfall(&mut self, vis: Band) {
        let cols = self.waterfall.width();
        match self.view.waterfall {
            Some((lo, rate)) if (rate - vis.rate).abs() <= rate * 1e-9 && cols > 1 => {
                let col_hz = vis.rate / cols as f64;
                let k = ((vis.lo() - lo) / col_hz).round();
                if k != 0.0 && k.is_finite() {
                    self.waterfall.shift(-(k as isize));
                    self.view.waterfall = Some((lo + k * col_hz, rate));
                }
            }
            Some(_) => {
                self.waterfall.clear();
                self.view.waterfall = Some((vis.lo(), vis.rate));
            }
            None => self.view.waterfall = Some((vis.lo(), vis.rate)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Options;
    use eframe::App as _;
    use egui::{Event, Modifiers, PointerButton, Pos2, pos2, vec2};
    use onair_engine::Snapshot;
    use std::sync::Arc;

    struct Rig {
        ctx: egui::Context,
        app: OnAirApp,
        frame: eframe::Frame,
    }

    impl Rig {
        fn new() -> Rig {
            let ctx = egui::Context::default();
            let cc = eframe::CreationContext::_new_kittest(ctx.clone());
            let mut app = OnAirApp::new(&cc, Options { no_engine: true, ..Options::default() });
            app.s.source.kind = SourceType::RtlUsb;
            app.s.center = 100e6;
            app.s.offset = 0.0;
            app.s.tune_step = 1000.0;
            app.snap =
                Arc::new(Snapshot { running: true, center: 100e6, sample_rate: 2.4e6, spectrum: vec![-90.0; 4096], ..Snapshot::default() });
            let mut r = Rig { ctx, app, frame: eframe::Frame::_new_kittest() };
            r.run(vec![]);
            r.run(vec![]);
            r
        }

        /// One frame. The engine follows the centre asked for at once.
        fn run(&mut self, events: Vec<Event>) {
            let snap = Arc::make_mut(&mut self.app.snap);
            snap.center = self.app.s.center;
            snap.spectrum_seq += 1;
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, vec2(1400.0, 840.0))),
                events,
                ..Default::default()
            };
            let app = &mut self.app;
            let frame = &mut self.frame;
            let mut out = self.ctx.run_ui(input, |ui| app.ui(ui, frame));
            out.textures_delta.clear();
        }

        /// The screen point at `frac` of the plot width, in the middle of its height.
        fn at(&self, frac: f32) -> Pos2 {
            let r = self.app.view.plot_rect.expect("the plot was drawn");
            pos2(r.left() + frac * r.width(), r.center().y)
        }

        fn wheel(&mut self, frac: f32, notches: f32, modifiers: Modifiers) {
            let p = self.at(frac);
            self.run(vec![Event::PointerMoved(p)]);
            self.run(vec![Event::MouseWheel {
                unit: egui::MouseWheelUnit::Line,
                delta: vec2(0.0, notches),
                phase: egui::TouchPhase::Move,
                source: egui::MouseWheelSource::Wheel,
                modifiers,
            }]);
            self.run(vec![]);
        }

        fn button(p: Pos2, pressed: bool) -> Event {
            Event::PointerButton { pos: p, button: PointerButton::Primary, pressed, modifiers: Modifiers::NONE }
        }

        fn click(&mut self, frac: f32) {
            let p = self.at(frac);
            self.run(vec![Event::PointerMoved(p), Rig::button(p, true)]);
            self.run(vec![Rig::button(p, false)]);
            self.run(vec![]);
        }

        /// A drag from `from` to `to` (fractions of the width) in steps.
        fn drag(&mut self, from: f32, to: f32) {
            let p = self.at(from);
            let q = self.at(to);
            self.run(vec![Event::PointerMoved(p), Rig::button(p, true)]);
            for k in 1..=10 {
                let x = p.x + (q.x - p.x) * k as f32 / 10.0;
                self.run(vec![Event::PointerMoved(pos2(x, p.y))]);
            }
            self.run(vec![Rig::button(q, false)]);
            self.run(vec![]);
        }
    }

    #[test]
    fn wheel_zooms_around_the_pointer_and_home_resets() {
        let mut r = Rig::new();
        let rect = r.app.view.plot_rect.unwrap();
        r.wheel(0.75, 1.0, Modifiers::NONE);
        assert!((r.app.s.zoom - WHEEL_ZOOM).abs() < 1e-4, "{}", r.app.s.zoom);
        let focus = r.app.view.focus.expect("zoomed");
        // 100.6 MHz was at 3/4 of the width and stays there
        let span = 2.4e6 / f64::from(WHEEL_ZOOM);
        assert!((focus + 0.25 * span - 100.6e6).abs() < 1.0, "{focus}");
        assert_eq!(r.app.view.plot_rect, Some(rect));
        // Ctrl+wheel zooms too, the zoom slider value follows
        r.wheel(0.5, 2.0, Modifiers::CTRL);
        assert!((r.app.s.zoom - WHEEL_ZOOM.powi(3)).abs() < 1e-3);
        // Home shows the whole band
        r.run(vec![Event::Key { key: egui::Key::Home, physical_key: None, pressed: true, repeat: false, modifiers: Modifiers::NONE }]);
        r.run(vec![]);
        assert_eq!(r.app.s.zoom, 1.0);
        assert_eq!(r.app.view.focus, None);
        // Shift+wheel zooms the dB range and turns the automatic levels off
        r.wheel(0.75, 1.0, Modifiers::SHIFT);
        assert!(!r.app.s.auto_range);
        assert_eq!(r.app.s.zoom, 1.0);
    }

    #[test]
    fn wheel_over_the_channel_tunes() {
        let mut r = Rig::new();
        r.wheel(0.5, 2.0, Modifiers::NONE);
        assert_eq!(r.app.s.zoom, 1.0);
        assert_eq!(r.app.s.offset, 2000.0);
        assert_eq!(r.app.s.center, 100e6);
    }

    #[test]
    fn click_moves_the_channel_or_retunes() {
        let mut r = Rig::new();
        r.click(0.6);
        assert_eq!(r.app.s.center, 100e6);
        assert!((r.app.s.offset - 240e3).abs() <= 1e3, "{}", r.app.s.offset);
        // a click near the edge of the band retunes the radio there
        r.click(0.99);
        assert!((r.app.s.center - 101.176e6).abs() <= 3e3, "{}", r.app.s.center);
        assert_eq!(r.app.s.offset, 0.0);
        // a recording only moves the channel
        r.app.s.source.kind = SourceType::File;
        let c = r.app.s.center;
        r.click(0.99);
        assert_eq!(r.app.s.center, c);
        assert!(r.app.s.offset > 1.1e6);
    }

    #[test]
    fn drag_pans_and_retunes_past_the_band() {
        let mut r = Rig::new();
        r.app.s.offset = 100e3;
        // the whole band is in view: a drag to the left retunes up by 10 %
        r.drag(0.3, 0.2);
        let c = r.app.s.center;
        assert!((c - 100.24e6).abs() < 3e3, "{c}");
        // the channel stays at its frequency
        assert!((c + r.app.s.offset - 100.1e6).abs() < 1.0);
        // zoomed in: the drag pans inside the band first, the radio stays
        r.app.s.zoom = 4.0;
        r.run(vec![]);
        let f0 = r.app.view.focus.unwrap();
        r.drag(0.5 + 0.2, 0.5);
        let f1 = r.app.view.focus.unwrap();
        assert!((f1 - f0 - 0.2 * 0.6e6).abs() < 2e3, "{f0} {f1}");
        assert_eq!(r.app.s.center, c);
        assert!(r.app.view.drag.is_none());
    }

    #[test]
    fn drag_on_the_marker_moves_the_channel() {
        let mut r = Rig::new();
        r.drag(0.5, 0.55);
        assert_eq!(r.app.s.center, 100e6);
        assert!((r.app.s.offset - 120e3).abs() <= 2e3, "{}", r.app.s.offset);
    }

    #[test]
    fn merge_inputs() {
        let a = ViewInput { hover: Some(0.5), wheel: 1.0, dragging: true, drag_dx: 0.1, ..ViewInput::default() };
        let b = ViewInput { click: Some(0.2), wheel: 2.0, home: true, ..ViewInput::default() };
        let m = merge(a, b);
        assert_eq!(m.hover, Some(0.5));
        assert_eq!(m.click, Some(0.2));
        assert_eq!(m.wheel, 3.0);
        assert!(m.dragging && m.home && m.any());
        assert!(!ViewInput::default().any());
    }
}
