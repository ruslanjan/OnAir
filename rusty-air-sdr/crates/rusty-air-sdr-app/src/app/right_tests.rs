// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the controls of the mode panel: each one shown has an effect.

use super::*;
use eframe::App as _;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use rusty_air_sdr_core::{Param, ParamKind};

type State = (RustyAirSdrApp, eframe::Frame);

fn harness(params: usize) -> Harness<'static, State> {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    app.tab = Tab::Params;
    let list = (0..params).map(|k| Param { key: format!("k{k}"), label: format!("setting {k}"), value: "true".into(), kind: ParamKind::Bool });
    Arc::make_mut(&mut app.snap).params = list.collect();
    let mut h = Harness::builder().with_size(egui::vec2(1400.0, 840.0)).with_max_steps(20).with_accessibility_check(false).build_ui_state(
        |ui, (app, frame): &mut State| app.ui(ui, frame),
        (app, eframe::Frame::_new_kittest()),
    );
    h.run();
    h
}

fn has(h: &Harness<'_, State>, label: &str) -> bool {
    h.query_all_by_label(label).next().is_some()
}

#[test]
fn simple_and_advanced_are_shown_only_when_they_change_the_settings() {
    // a mode with few settings: the two views would show the same rows
    let h = harness(right::SIMPLE_PARAMS);
    assert!(has(&h, "setting 0") && has(&h, "Reset this mode"));
    assert!(!has(&h, "Simple") && !has(&h, "Advanced"));
    // another tab: the choice has nothing to act on
    let mut h = harness(right::SIMPLE_PARAMS + 3);
    assert!(has(&h, "Simple") && has(&h, "Advanced"));
    h.state_mut().0.tab = Tab::Decodes;
    h.run();
    assert!(!has(&h, "Simple") && !has(&h, "Advanced"));
}

#[test]
fn simple_and_advanced_change_the_settings_shown() {
    let mut h = harness(right::SIMPLE_PARAMS + 3);
    let last = format!("setting {}", right::SIMPLE_PARAMS + 2);
    assert!(h.state().0.s.simple);
    assert!(has(&h, "setting 0") && !has(&h, &last));
    assert!(has(&h, "3 more settings in the Advanced view."));
    h.get_by_label("Advanced").click();
    h.run();
    assert!(!h.state().0.s.simple && has(&h, &last));
    h.get_by_label("Simple").click();
    h.run();
    assert!(h.state().0.s.simple && !has(&h, &last));
}
