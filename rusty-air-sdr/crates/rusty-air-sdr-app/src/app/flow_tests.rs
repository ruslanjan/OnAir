// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Buttons the UI audit's walk does not reach, because they show only at the
//! end of a flow (the last step of a lesson, a hidden left panel, the box
//! that asks before the program closes). Each is clicked here once.

use super::*;
use eframe::App as _;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;

type State = (RustyAirSdrApp, eframe::Frame);

fn harness(app: RustyAirSdrApp) -> Harness<'static, State> {
    Harness::builder().with_size(egui::vec2(1400.0, 840.0)).with_max_steps(60).with_accessibility_check(false).build_ui_state(
        |ui, (app, frame): &mut State| app.ui(ui, frame),
        (app, eframe::Frame::_new_kittest()),
    )
}

fn new_app() -> RustyAirSdrApp {
    let cc = eframe::CreationContext::_new_kittest(egui::Context::default());
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    app.s.prefs.first_run_done = true;
    app
}

#[test]
fn the_left_panel_comes_back_with_its_button() {
    let mut app = new_app();
    app.s.show_left = false;
    let mut h = harness(app);
    h.run();
    h.get_by_label(">>").click();
    h.run();
    assert!(h.state().0.s.show_left);
}

#[test]
fn the_last_step_of_a_lesson_goes_on_to_the_next_lesson() {
    let mut app = new_app();
    app.extras.lessons.open = true;
    (app.s.prefs.lesson, app.s.prefs.lesson_step) = (0, usize::MAX);
    let mut h = harness(app);
    h.run();
    h.get_by_label("Next lesson").click();
    h.run();
    assert_eq!((h.state().0.s.prefs.lesson, h.state().0.s.prefs.lesson_step), (1, 0));
}

#[test]
fn the_close_box_closes() {
    let mut app = new_app();
    app.s.prefs.confirm_quit = true;
    app.extras.ask_quit = true;
    let mut h = harness(app);
    h.run();
    h.get_by_label("Close RustyAirSDR").click();
    h.run();
    assert!(h.state().0.extras.quit_ok && !h.state().0.extras.ask_quit);
}
