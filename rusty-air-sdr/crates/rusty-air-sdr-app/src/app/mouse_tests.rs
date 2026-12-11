// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the mouse on the spectrum and the waterfall: whole frames of the
//! window with pointer and wheel events, no GPU.

use super::*;
use eframe::App as _;
use egui::{Event, Modifiers, MouseWheelUnit, PointerButton, Pos2, TouchPhase, pos2, vec2};

struct Rig {
    ctx: egui::Context,
    app: RustyAirSdrApp,
    frame: eframe::Frame,
    seq: u64,
    mods: Modifiers,
}

impl Rig {
    /// The window with a running FM receiver on 100 MHz, 2.4 MHz wide.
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
        let mut rig = Rig { ctx, app, frame: eframe::Frame::_new_kittest(), seq: 0, mods: Modifiers::NONE };
        rig.run(vec![]);
        rig.run(vec![]);
        rig
    }

    fn run(&mut self, events: Vec<Event>) {
        self.seq += 1;
        Arc::make_mut(&mut self.app.snap).spectrum_seq = self.seq;
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, vec2(1400.0, 840.0))),
            events: std::iter::once(Event::ModifiersChanged(self.mods)).chain(events).collect(),
            ..Default::default()
        };
        let (app, frame) = (&mut self.app, &mut self.frame);
        let mut out = self.ctx.run_ui(input, |ui| app.ui(ui, frame));
        out.textures_delta.clear();
    }

    fn move_to(&mut self, p: Pos2) {
        self.run(vec![Event::PointerMoved(p)]);
    }

    fn button(&mut self, p: Pos2, button: PointerButton, pressed: bool) {
        self.run(vec![Event::PointerButton { pos: p, button, pressed, modifiers: self.mods }]);
    }

    fn click(&mut self, p: Pos2) {
        self.move_to(p);
        self.button(p, PointerButton::Primary, true);
        self.button(p, PointerButton::Primary, false);
        self.run(vec![]);
    }

    fn drag(&mut self, from: Pos2, to: Pos2, button: PointerButton) {
        self.move_to(from);
        self.button(from, button, true);
        for k in 1..=4 {
            self.move_to(from + (to - from) * (k as f32 / 4.0));
        }
        self.button(to, button, false);
        self.run(vec![]);
    }

    fn wheel(&mut self, p: Pos2, notches: f32) {
        self.move_to(p);
        self.run(vec![Event::MouseWheel { unit: MouseWheelUnit::Line, delta: vec2(0.0, notches), phase: TouchPhase::Move, source: egui::MouseWheelSource::Wheel, modifiers: self.mods }]);
        // egui smooths the wheel over some frames
        for _ in 0..30 {
            self.run(vec![]);
        }
    }

    /// Screen x of a frequency.
    fn x(&self, freq: f64) -> f32 {
        let g = &self.app.geom;
        let v = g.view.unwrap();
        g.x.0 + ((freq - v.lo()) / v.rate) as f32 * (g.x.1 - g.x.0)
    }

    fn in_spectrum(&self, freq: f64) -> Pos2 {
        pos2(self.x(freq), self.app.geom.spectrum.unwrap().center().y)
    }

    fn in_waterfall(&self, freq: f64) -> Pos2 {
        pos2(self.x(freq), self.app.geom.waterfall.unwrap().center().y)
    }
}

#[test]
fn click_and_drag_tune() {
    let mut r = Rig::new();
    r.click(r.in_spectrum(100.5e6));
    assert_eq!(r.app.s.offset, 500_000.0);
    r.click(r.in_waterfall(99.7e6));
    assert_eq!(r.app.s.offset, -300_000.0);
    // a drag takes the channel with it
    let (a, b) = (r.in_spectrum(99.7e6), r.in_spectrum(100.2e6));
    r.drag(a, b, PointerButton::Primary);
    assert_eq!(r.app.s.offset, 200_000.0);
    let (a, b) = (r.in_waterfall(100.2e6), r.in_waterfall(100.9e6));
    r.drag(a, b, PointerButton::Primary);
    assert_eq!(r.app.s.offset, 900_000.0);
    // the radio's centre did not move
    assert_eq!(r.app.s.center, 100e6);
}

#[test]
fn wheel_moves_the_channel() {
    let mut r = Rig::new();
    let p = r.in_spectrum(100.3e6);
    r.wheel(p, 1.0);
    assert_eq!(r.app.s.offset, 10_000.0);
    r.wheel(p, -3.0);
    assert_eq!(r.app.s.offset, -20_000.0);
    let p = r.in_waterfall(99.5e6);
    r.wheel(p, 2.0);
    assert_eq!(r.app.s.offset, 0.0);
    assert_eq!(r.app.s.zoom, 1.0);
    // outside the plots the wheel does nothing
    r.wheel(pos2(5.0, 5.0), 3.0);
    assert_eq!(r.app.s.offset, 0.0);
}

#[test]
fn wheel_at_the_band_edge_moves_a_radio() {
    let mut r = Rig::new();
    r.app.s.offset = 1_195_000.0;
    let p = r.in_spectrum(100e6);
    // a file can not move: the channel stops at the edge
    r.app.s.source.kind = SourceType::File;
    r.wheel(p, 2.0);
    assert_eq!((r.app.s.offset, r.app.s.center), (1_200_000.0, 100e6));
    // a radio moves its centre and the channel stays at the edge
    r.app.s.source.kind = SourceType::RtlUsb;
    r.wheel(p, 2.0);
    assert_eq!((r.app.s.offset, r.app.s.center), (1_200_000.0, 100.02e6));
}

#[test]
fn ctrl_wheel_zooms_at_the_pointer() {
    let mut r = Rig::new();
    let f = 100.6e6;
    let p = r.in_spectrum(f);
    r.mods = Modifiers::CTRL;
    r.wheel(p, 3.0);
    r.mods = Modifiers::NONE;
    let zoom = r.app.s.zoom;
    assert!(zoom > 1.5, "{zoom}");
    assert_eq!(r.app.s.offset, 0.0);
    // the frequency under the pointer stayed there
    assert!((r.x(f) - p.x).abs() < 1.0, "{} {}", r.x(f), p.x);
    // the waterfall kept its history of the whole band
    assert_eq!(r.app.waterfall.width(), 4096);
    assert!(r.app.waterfall.shown().0.len() < 4096);

    // a drag with the right button pans; the channel does not move
    let before = r.app.geom.view.unwrap().center;
    let (a, b) = (r.in_waterfall(100.6e6), r.in_waterfall(100.5e6));
    r.drag(a, b, PointerButton::Secondary);
    let after = r.app.geom.view.unwrap().center;
    assert!((after - before - 100e3).abs() < 5e3, "{}", after - before);
    assert_eq!(r.app.s.offset, 0.0);

    // Shift + wheel pans by a tenth of the view per notch
    r.mods = Modifiers::SHIFT;
    let p = r.in_spectrum(after);
    r.wheel(p, 1.0);
    r.mods = Modifiers::NONE;
    let v = r.app.geom.view.unwrap();
    assert!((v.center - (after - 0.1 * v.rate)).abs() < 1.0);

    // a new channel out of the view brings the view to it
    r.app.s.offset = -1.0e6;
    r.run(vec![]);
    r.run(vec![]);
    let v = r.app.geom.view.unwrap();
    assert!((v.lo()..=v.hi()).contains(&99e6));

    // Ctrl + wheel down goes back to the whole band
    r.mods = Modifiers::CTRL;
    let p = r.in_spectrum(99e6);
    r.wheel(p, -20.0);
    assert_eq!(r.app.s.zoom, 1.0);
}

#[test]
fn divider_and_level_slider() {
    let mut r = Rig::new();
    let d = r.app.geom.divider.unwrap().center();
    let h0 = r.app.geom.spectrum.unwrap().height();
    r.drag(d, d + vec2(0.0, 100.0), PointerButton::Primary);
    assert!(r.app.s.spec_frac > 0.5, "{}", r.app.s.spec_frac);
    let h1 = r.app.geom.spectrum.unwrap().height();
    assert!((h1 - h0 - 100.0).abs() < 12.0, "{h0} {h1}");

    // the Max slider: a drag down lowers the top of the spectrum and turns
    // the automatic levels off
    assert!(r.app.s.auto_range);
    let (_, top) = r.app.spectrum.shown_range().unwrap();
    let s = r.app.geom.max_slider.unwrap();
    // the handle is at the value: find its y on the slider (-150 .. 20 dB, top = 20)
    let y = s.bottom() - (top + 150.0) / 170.0 * s.height();
    r.drag(pos2(s.center().x, y), pos2(s.center().x, y + 30.0), PointerButton::Primary);
    assert!(!r.app.s.auto_range);
    assert!(r.app.s.spec_max_db < top - 5.0, "{} {top}", r.app.s.spec_max_db);
    assert!(r.app.s.spec_min_db < r.app.s.spec_max_db - 4.9);
}

#[test]
fn scale_drag_moves_the_radio() {
    let mut r = Rig::new();
    let s = r.app.geom.scale.unwrap();
    let (a, b) = (pos2(r.x(100.4e6), s.center().y), pos2(r.x(100.0e6), s.center().y));
    // a file has no centre to move
    r.app.s.source.kind = SourceType::File;
    r.drag(a, b, PointerButton::Primary);
    assert_eq!(r.app.s.center, 100e6);
    // a radio: the scale moves left by 400 kHz, so the centre goes up by 400 kHz
    r.app.s.source.kind = SourceType::RtlUsb;
    r.drag(a, b, PointerButton::Primary);
    assert!((r.app.s.center - 100.4e6).abs() < 5e3, "{}", r.app.s.center);
    assert_eq!(r.app.s.offset, 0.0);
    // the radio did not answer yet (its samples are still from 100.0 MHz):
    // the screen shows the new centre already, so the picture moved with the
    // pointer, and the samples stay at their true frequencies
    let v = r.app.geom.view.unwrap();
    assert_eq!(v.center, r.app.s.center);
    // 100.4 MHz was under the pointer at the start and is under it at the end
    assert!((r.x(100.4e6) - b.x).abs() < 3.0, "{} {}", r.x(100.4e6), b.x);
    // the radio answers: nothing jumps
    Arc::make_mut(&mut r.app.snap).center = r.app.s.center;
    r.run(vec![]);
    assert_eq!(r.app.geom.view.unwrap().center, v.center);
}

#[test]
fn right_click_menu_identifies_the_signal() {
    let mut r = Rig::new();
    // a signal 100 kHz wide at 100.5 MHz (2.4 MHz over 4096 bins)
    let bin = 2.4e6 / 4096.0;
    let (a, b) = (((1.65e6 / bin) as usize), ((1.75e6 / bin) as usize));
    for v in &mut Arc::make_mut(&mut r.app.snap).spectrum[a..b] {
        *v = -50.0;
    }
    r.run(vec![]);
    let p = r.in_spectrum(100.51e6);
    r.move_to(p);
    r.button(p, PointerButton::Secondary, true);
    r.button(p, PointerButton::Secondary, false);
    r.run(vec![]);
    let f = r.app.menu_freq.unwrap();
    assert!((f - 100.51e6).abs() < 3e3, "{f}");
    // the region is the signal with some room, not the place of the pointer
    let g = &r.app.geom;
    let axis = super::central::test_axis(g.view.unwrap(), g.x);
    let (lo, hi) = r.app.identify_region_for_test(axis, f);
    assert!((430e3..=450e3).contains(&lo) && (550e3..=570e3).contains(&hi), "{lo} {hi}");
    // only noise: a small region around the pointer
    let (lo, hi) = r.app.identify_region_for_test(axis, 99.5e6);
    assert!(lo < -500e3 && hi > -500e3 && hi - lo < 120e3, "{lo} {hi}");
    // a right-click did not move the channel or the view
    assert_eq!((r.app.s.offset, r.app.s.zoom), (0.0, 1.0));
}

#[test]
fn a_zoomed_view_asks_for_a_finer_spectrum_and_draws_it() {
    let mut r = Rig::new();
    assert_eq!(r.app.spectrum_view, Some((0.0, 1.0)));
    r.app.s.zoom = 16.0;
    r.run(vec![]);
    // the view is 1/16 of the band around the centre
    let (lo, hi) = r.app.spectrum_view.unwrap();
    assert!((lo - (0.5 - 1.0 / 32.0)).abs() < 1e-9 && (hi - (0.5 + 1.0 / 32.0)).abs() < 1e-9, "{lo} {hi}");
    assert!(!r.app.waterfall.fine_shown());
    // the engine answers with 4096 bins of 0.4375..0.5625 (an FFT of 32768)
    let detail = rusty_air_sdr_engine::SpectrumDetail { spectrum: vec![-104.0; 4096], span: (0.4375, 0.5625), fft_size: 32768, rbw_hz: 146.8, seq: 0 };
    Arc::make_mut(&mut r.app.snap).detail = Some(Arc::new(detail));
    r.run(vec![]);
    assert!(r.app.waterfall.fine_shown());
    // 2048 of its columns are on the screen (the history of the band had 256 there)
    assert_eq!(r.app.waterfall.shown().0, 1024..3072);
    // a view that leaves the detail shows the band again, until the engine follows
    r.app.view_pan = 0.9e6;
    r.run(vec![]);
    assert!(!r.app.waterfall.fine_shown());
    assert_eq!(r.app.waterfall.shown().0.len(), 256);
}
