// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the phone layout and of the fingers on the spectrum: whole
//! frames of the window at the size of a phone, no GPU.

use super::*;
use crate::prefs::PhoneLayout;
use crate::widgets::phone_bar::PhoneTab;
use eframe::App as _;
use egui::{Event, PointerButton, Pos2, TouchDeviceId, TouchId, TouchPhase, pos2, vec2};
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;

const PHONE: egui::Vec2 = vec2(390.0, 800.0);

fn new_app() -> RustyAirSdrApp {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() })
}

type State = (RustyAirSdrApp, eframe::Frame);

fn harness(app: RustyAirSdrApp, size: egui::Vec2) -> Harness<'static, State> {
    Harness::builder().with_size(size).with_max_steps(20).with_accessibility_check(false).build_ui_state(
        |ui, (app, frame): &mut State| app.ui(ui, frame),
        (app, eframe::Frame::_new_kittest()),
    )
}

#[test]
fn a_narrow_window_gets_the_tabs_at_the_bottom() {
    let mut h = harness(new_app(), PHONE);
    h.run();
    assert!(h.state().0.mobile.on);
    // the tabs are at the bottom of the screen, over its whole width
    let tab = h.get_by_label("Radio").rect();
    assert!(tab.top() > PHONE.y - 80.0, "{tab:?}");
    assert!(tab.height() >= 44.0, "a finger needs 44 points: {tab:?}");
    assert!(h.query_by_label("File").is_none(), "no menu bar in the phone layout");

    h.get_by_label("Radio").click();
    h.run();
    assert_eq!(h.state().0.mobile.tab, PhoneTab::Radio);
    assert!(h.query_by_label("Source").is_some());

    h.get_by_label("More").click();
    h.run();
    h.get_by_label("Transmit").click();
    h.run();
    assert_eq!(h.state().0.s.workspace, Workspace::Tx);
    // a tab brings the receive page back
    h.get_by_label("Decodes").click();
    h.run();
    assert_eq!((h.state().0.s.workspace, h.state().0.mobile.tab), (Workspace::Rx, PhoneTab::Decodes));

    // the mode name of the top bar opens the mode list
    h.get_by_label("Spectrum").click();
    h.run();
    let mode = rusty_air_sdr_modes::registry::name(h.state().0.s.mode);
    h.get_by_label(mode).click();
    h.run();
    assert_eq!(h.state().0.mobile.tab, PhoneTab::Modes);
}

#[test]
fn a_desktop_window_keeps_the_desktop_layout() {
    let mut h = harness(new_app(), vec2(1400.0, 840.0));
    h.run();
    assert!(!h.state().0.mobile.on);
    assert!(h.query_by_label("File").is_some());
    // View > Phone layout > On
    h.state_mut().0.s.prefs.phone = PhoneLayout::On;
    h.run();
    assert!(h.state().0.mobile.on);
    h.get_by_label("More").click();
    h.run();
    h.get_by_label("Use the desktop layout").click();
    h.run();
    assert!(!h.state().0.mobile.on);
}

#[test]
fn every_phone_tab_draws_at_small_sizes() {
    let mut app = new_app();
    let ctx = egui::Context::default();
    let mut frame = eframe::Frame::_new_kittest();
    for size in [vec2(320.0, 568.0), PHONE, vec2(800.0, 360.0)] {
        for tab in PhoneTab::ALL {
            app.show_phone_tab(tab);
            for _ in 0..2 {
                let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, size)), ..Default::default() };
                let mut out = ctx.run_ui(input, |ui| app.ui(ui, &mut frame));
                out.textures_delta.clear();
                assert!(app.mobile.on, "{size:?}");
                assert!(!ctx.tessellate(out.shapes, out.pixels_per_point).is_empty());
            }
        }
    }
}

/// The phone window with a running receiver on 100 MHz, 2.4 MHz wide.
struct Rig {
    ctx: egui::Context,
    app: RustyAirSdrApp,
    frame: eframe::Frame,
    seq: u64,
}

impl Rig {
    fn new() -> Rig {
        let ctx = egui::Context::default();
        let cc = eframe::CreationContext::_new_kittest(ctx.clone());
        let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
        app.s.center = 100e6;
        app.s.tune_step = 10_000.0;
        app.snap = Arc::new(Snapshot {
            running: true,
            center: 100e6,
            sample_rate: 2.4e6,
            mode: Some(ModeId("fm")),
            spectrum: vec![-95.0; 4096],
            ..Snapshot::default()
        });
        let mut rig = Rig { ctx, app, frame: eframe::Frame::_new_kittest(), seq: 0 };
        rig.run(vec![]);
        rig.run(vec![]);
        assert!(rig.app.mobile.on);
        rig
    }

    fn run(&mut self, events: Vec<Event>) {
        self.seq += 1;
        Arc::make_mut(&mut self.app.snap).spectrum_seq = self.seq;
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, PHONE)),
            time: Some(self.seq as f64 * 0.05),
            events,
            ..Default::default()
        };
        let (app, frame) = (&mut self.app, &mut self.frame);
        let mut out = self.ctx.run_ui(input, |ui| app.ui(ui, frame));
        out.textures_delta.clear();
    }

    fn touch(id: u64, phase: TouchPhase, pos: Pos2) -> Event {
        Event::Touch { device_id: TouchDeviceId(1), id: TouchId(id), phase, pos, force: None }
    }

    /// The first finger: the system sends a touch and a pointer event.
    fn finger(&mut self, phase: TouchPhase, p: Pos2) {
        let mut ev = vec![Self::touch(1, phase, p)];
        match phase {
            TouchPhase::Start => {
                ev.push(Event::PointerMoved(p));
                ev.push(Event::PointerButton { pos: p, button: PointerButton::Primary, pressed: true, modifiers: Default::default() });
            }
            TouchPhase::Move => ev.push(Event::PointerMoved(p)),
            TouchPhase::End | TouchPhase::Cancel => {
                ev.push(Event::PointerButton { pos: p, button: PointerButton::Primary, pressed: false, modifiers: Default::default() });
                ev.push(Event::PointerGone);
            }
        }
        self.run(ev);
    }

    fn tap(&mut self, p: Pos2) {
        self.finger(TouchPhase::Start, p);
        self.finger(TouchPhase::End, p);
        self.run(vec![]);
    }

    fn drag(&mut self, from: Pos2, to: Pos2) {
        self.finger(TouchPhase::Start, from);
        for k in 1..=5 {
            self.finger(TouchPhase::Move, from + (to - from) * (k as f32 / 5.0));
        }
        self.finger(TouchPhase::End, to);
        self.run(vec![]);
    }

    /// Screen x of a frequency.
    fn x(&self, freq: f64) -> f32 {
        let g = &self.app.geom;
        let v = g.view.unwrap();
        g.x.0 + ((freq - v.lo()) / v.rate) as f32 * (g.x.1 - g.x.0)
    }

    fn in_waterfall(&self, freq: f64) -> Pos2 {
        pos2(self.x(freq), self.app.geom.waterfall.unwrap().center().y)
    }

    fn view(&self) -> crate::widgets::spectrum::Band {
        self.app.geom.view.unwrap()
    }
}

#[test]
fn a_tap_tunes() {
    let mut r = Rig::new();
    r.tap(r.in_waterfall(100.5e6));
    assert_eq!(r.app.s.offset, 500_000.0);
    assert_eq!(r.app.s.center, 100e6);
}

#[test]
fn a_drag_with_one_finger_moves_the_view_and_not_the_channel() {
    let mut r = Rig::new();
    r.app.s.zoom = 4.0;
    r.run(vec![]);
    r.run(vec![]);
    let before = r.view().center;
    let (a, b) = (r.in_waterfall(100.05e6), r.in_waterfall(99.95e6));
    r.drag(a, b);
    // the picture went 100 kHz to the left: the view shows 100 kHz more
    assert!((r.view().center - before - 100e3).abs() < 5e3, "{} -> {}", before, r.view().center);
    assert_eq!(r.app.s.offset, 0.0, "a drag does not tune");
    assert_eq!(r.app.s.center, 100e6);
}

#[test]
fn a_drag_at_the_edge_of_the_band_moves_the_radio() {
    let mut r = Rig::new();
    r.app.s.source.kind = SourceType::RtlTcp;
    r.run(vec![]);
    // the whole band is on the screen: the view cannot move
    let (a, b) = (r.in_waterfall(100.2e6), r.in_waterfall(99.8e6));
    r.drag(a, b);
    assert!((r.app.s.center - 100.4e6).abs() < 20e3, "{}", r.app.s.center);
    assert_eq!(r.app.s.offset, 0.0);
}

#[test]
fn a_pinch_zooms_and_does_not_tune() {
    let mut r = Rig::new();
    let y = r.app.geom.waterfall.unwrap().center().y;
    let mid = r.x(100e6);
    let (a, b) = (pos2(mid - 40.0, y), pos2(mid + 40.0, y));
    r.finger(TouchPhase::Start, a);
    r.run(vec![Rig::touch(2, TouchPhase::Start, b)]);
    for k in 1..=6 {
        let d = 10.0 * k as f32;
        r.run(vec![Rig::touch(1, TouchPhase::Move, a - vec2(d, 0.0)), Event::PointerMoved(a - vec2(d, 0.0)), Rig::touch(2, TouchPhase::Move, b + vec2(d, 0.0))]);
    }
    r.run(vec![Rig::touch(2, TouchPhase::End, b + vec2(60.0, 0.0))]);
    r.finger(TouchPhase::End, a - vec2(60.0, 0.0));
    r.run(vec![]);
    // the fingers went from 80 to 200 points apart: about 2.5 times
    assert!(r.app.s.zoom > 1.8 && r.app.s.zoom < 3.2, "zoom {}", r.app.s.zoom);
    assert_eq!(r.app.s.offset, 0.0, "a pinch does not tune");
}
