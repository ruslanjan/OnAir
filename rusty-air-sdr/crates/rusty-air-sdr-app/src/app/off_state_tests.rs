// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Controls that cannot act now are off and say why (UI audit, second
//! round): the zoom while there is no spectrum, the rig before it answers.

use super::*;
use eframe::App as _;
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};

type State = (RustyAirSdrApp, eframe::Frame);

fn harness(size: egui::Vec2) -> Harness<'static, State> {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    let app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    Harness::builder().with_size(size).with_max_steps(60).with_accessibility_check(false).build_ui_state(
        |ui, (app, frame): &mut State| app.ui(ui, frame),
        (app, eframe::Frame::_new_kittest()),
    )
}

fn off(h: &Harness<'static, State>, label: &str) -> bool {
    h.get_by_label(label).accesskit_node().is_disabled()
}

#[test]
fn the_phone_zoom_is_off_without_a_spectrum_and_on_with_one() {
    let mut h = harness(egui::vec2(390.0, 800.0));
    h.run_steps(4);
    assert!(off(&h, "+") && off(&h, "\u{2212}"));
    // a spectrum: zoom in, then out
    Arc::make_mut(&mut h.state_mut().0.snap).spectrum = vec![-90.0; 8192];
    h.run_steps(2);
    assert!(!off(&h, "+") && off(&h, "\u{2212}"));
    h.get_by_label("+").click();
    h.run_steps(2);
    assert_eq!(h.state().0.s.zoom, 2.0);
    assert!(!off(&h, "\u{2212}"));
}

#[test]
fn the_zoom_slider_is_off_without_a_spectrum() {
    let mut h = harness(egui::vec2(1600.0, 1000.0));
    h.run_steps(4);
    let zoom = |h: &Harness<'static, State>| {
        h.root().children_recursive().find(|n| n.accesskit_node().role() == egui::accesskit::Role::Slider && n.accesskit_node().label().is_some_and(|l| l.starts_with("Zoom x"))).map(|n| n.accesskit_node().is_disabled())
    };
    assert_eq!(zoom(&h), Some(true));
    Arc::make_mut(&mut h.state_mut().0.snap).spectrum = vec![-90.0; 8192];
    h.run_steps(2);
    assert_eq!(zoom(&h), Some(false));
}

#[test]
fn the_rig_takes_no_command_before_it_answers() {
    let mut h = harness(egui::vec2(1600.0, 1000.0));
    h.state_mut().0.open_panel("sdr_rig");
    h.run_steps(3);
    h.get_by_label("Connect").click();
    h.run_steps(3);
    let tune = h.get_by_label_contains("Tune the rig to");
    assert!(tune.accesskit_node().is_disabled());
    assert!(off(&h, "USB"));
}
