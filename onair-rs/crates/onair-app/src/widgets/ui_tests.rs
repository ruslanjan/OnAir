// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! kittest tests of the widgets of the main window (AccessKit queries and
//! clicks, no GPU).

use crate::settings::Settings;
use crate::widgets::mode_picker::mode_tree;
use crate::widgets::toolbar::{ToolbarState, ToolbarText, toolbar};
use egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use onair_core::{ModeId, RxStatus};

#[test]
fn tetra_is_found_and_picked_in_the_mode_tree() {
    let mut state = (ModeId("fm"), String::new());
    let mut harness = Harness::new_ui_state(
        |ui, (mode, search): &mut (ModeId, String)| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                mode_tree(ui, mode, search);
            });
        },
        state.clone(),
    );
    // the group heading shows its count
    harness.get_by_label_contains("Two-way Radio");
    harness.state_mut().1 = "tetra".to_owned();
    harness.run();
    // the search box's hint also names TETRA: take the button of the mode
    harness.get_by(|n| n.role() == Role::Button && n.label().is_some_and(|l| is_tetra(&l))).click();
    harness.run();
    state = harness.state().clone();
    assert_eq!(state.0, ModeId("tetra"));
}

/// The label of the TETRA row (not TETRAPOL, not TETRA DMO).
fn is_tetra(label: &str) -> bool {
    label.starts_with("TETRA") && !label.starts_with("TETRAPOL") && !label.starts_with("TETRA DMO")
}

#[test]
fn top_bar_tabs_step_and_mute() {
    let status = RxStatus::default();
    let mut harness = Harness::builder().with_size(egui::vec2(1800.0, 300.0)).build_ui_state(
        |ui, (s, text, out): &mut (Settings, ToolbarText, Vec<crate::widgets::toolbar::ToolbarOut>)| {
            let st = ToolbarState { running: false, engine_ok: true, status: &status, recording: false, adc_peak_db: Some(-12.0) };
            out.push(toolbar(ui, s, &st, text));
        },
        (Settings::default(), ToolbarText::default(), Vec::new()),
    );
    harness.get_by_label("Scan").click();
    harness.run();
    assert_eq!(harness.state().0.workspace, crate::settings::Workspace::Scan);
    assert!(harness.state().2.iter().any(|o| o.workspace_changed));
    harness.get_by_label("Mute").click();
    harness.run();
    assert!(harness.state().0.muted);
    harness.get_by_label_contains("step").click();
    harness.run();
    assert_eq!(harness.state().0.tune_step, 1.0);
    harness.get_by_label("Start").click();
    harness.run();
    assert!(harness.state().2.iter().any(|o| o.start));
}
