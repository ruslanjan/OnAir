// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A copy, an export or a "look again" tells the user what it did (the UI
//! audit found them doing it without a word).

use super::*;
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};

type State = (RustyAirSdrApp, eframe::Frame);

fn harness() -> Harness<'static, State> {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    let app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    Harness::builder().with_size(egui::vec2(1600.0, 1000.0)).with_max_steps(60).with_accessibility_check(false).build_ui_state(
        |ui, (app, frame): &mut State| eframe::App::ui(app, ui, frame),
        (app, eframe::Frame::_new_kittest()),
    )
}

fn has_text(h: &Harness<'static, State>, part: &str) -> bool {
    h.query_by_label_contains(part).is_some()
        || h.root().children_recursive().any(|n| n.accesskit_node().value().is_some_and(|v| v.contains(part)))
}

#[test]
fn a_copy_says_copied() {
    let mut h = harness();
    h.run_steps(3);
    assert!(!has_text(&h, "Copied to the clipboard"));
    h.get_by_label("Copy diagnostics").click();
    h.run_steps(3);
    assert!(has_text(&h, "Copied to the clipboard"));
}

#[test]
fn look_again_says_what_it_found() {
    let mut h = harness();
    h.state_mut().0.open_panel("sdr_radios");
    h.run_steps(3);
    // the first look of the window says nothing; a press of the button does
    for _ in 0..50 {
        h.run_steps(1);
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    assert!(!has_text(&h, "Looked again"));
    h.get_by_label("Look again").click();
    // a real look on USB: slow on some machines
    assert!(wait_for(&mut h, "Looked again"), "no note after Look again");
}

/// Frames until `part` shows, up to a minute of real time.
fn wait_for(h: &mut Harness<'static, State>, part: &str) -> bool {
    let end = std::time::Instant::now() + std::time::Duration::from_secs(60);
    while std::time::Instant::now() < end {
        h.run_steps(1);
        if has_text(h, part) {
            return true;
        }
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    false
}

#[test]
fn an_export_of_the_memories_says_where() {
    // the file dialog of the tests writes into the files folder of the run (test_dirs)
    let mut h = harness();
    h.state_mut().0.open_panel("store_memories");
    h.run_steps(3);
    h.get_by_label("Export...").click();
    assert!(wait_for(&mut h, "saved "), "no note after Export");
}
