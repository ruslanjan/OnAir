// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! kittest tests of the widgets of the main window (AccessKit queries and
//! clicks, no GPU).

use crate::settings::Settings;
use crate::widgets::mode_picker::mode_tree;
use crate::widgets::toolbar::{ToolbarState, ToolbarText, toolbar};
use egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};
use rusty_air_sdr_core::{ModeId, RxStatus};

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
    let stats = rusty_air_sdr_engine::CleanupStats::default();
    let mut harness = Harness::builder().with_size(egui::vec2(1800.0, 300.0)).build_ui_state(
        |ui, (s, text, out): &mut (Settings, ToolbarText, Vec<crate::widgets::toolbar::ToolbarOut>)| {
            let st = ToolbarState {
                running: false,
                engine_ok: true,
                status: &status,
                recording: false,
                adc_peak_db: Some(-12.0),
                listen: 100e6,
                cleanup: &stats,
                starred: false,
            };
            crate::widgets::toolbar::workspace_tabs(ui, s);
            out.push(toolbar(ui, s, &st, text));
        },
        (Settings::default(), ToolbarText::default(), Vec::new()),
    );
    harness.get_by_label("Scan").click();
    harness.run();
    assert_eq!(harness.state().0.workspace, crate::settings::Workspace::Scan);
    harness.get_by_label("Mute").click();
    harness.run();
    assert!(harness.state().0.muted);
    harness.get_by_label_contains("step").click();
    harness.run();
    assert_eq!(harness.state().0.tune_step, 1.0);
    assert!(!harness.state().2.iter().any(|o| o.star));
    harness.get_by_label("Bookmark").click();
    harness.run();
    assert!(harness.state().2.iter().any(|o| o.star));
    harness.get_by_label("Start").click();
    harness.run();
    assert!(harness.state().2.iter().any(|o| o.start));
}

#[test]
fn arrow_keys_step_the_hovered_digit() {
    let mut harness = Harness::builder().with_size(egui::vec2(600.0, 80.0)).build_ui_state(
        |ui, (hz, changed): &mut (f64, u32)| {
            if crate::widgets::toolbar::freq_display(ui, hz, egui::Id::unique("digits")) {
                *changed += 1;
            }
        },
        (100e6, 0u32),
    );
    // the pointer on the last digit (1 Hz)
    let r = harness.ctx.content_rect();
    let p = egui::pos2(r.left() + 1.0, r.top() + 1.0);
    harness.run();
    let last = {
        // the readout starts at the left margin; find the 1 Hz digit by its width
        let font = egui::FontId::monospace(30.0);
        let dw = harness.ctx.fonts_mut(|f| f.glyph_width(&font, '0'));
        let sep = dw * 0.45;
        let n = crate::format::FREQ_DIGITS as f32;
        egui::pos2(p.x + 7.0 + dw * (n - 0.5) + sep * (n / 3.0 - 1.0), p.y + 20.0)
    };
    harness.input_mut().events.push(egui::Event::PointerMoved(last));
    harness.run();
    harness.key_press(egui::Key::ArrowUp);
    harness.run();
    assert_eq!(harness.state().0, 100e6 + 1.0);
    harness.key_press(egui::Key::ArrowDown);
    harness.key_press(egui::Key::ArrowDown);
    harness.run();
    assert_eq!(harness.state().0, 100e6 - 1.0);
    assert!(harness.state().1 >= 2);
}

/// Fields beside a label carry its name (screen readers, the UI audit).
#[test]
fn fields_and_check_boxes_carry_the_name_beside_them() {
    let h = Harness::new_ui_state(
        |ui, (text, on): &mut (String, bool)| {
            let name_lbl = ui.label("Callsign");
            ui.add(egui::TextEdit::singleline(text)).labelled_by(name_lbl.id);
            crate::widgets::named_checkbox(ui, on, "Active scan");
        },
        (String::new(), false),
    );
    assert_eq!(h.get_by_role_and_label(Role::TextInput, "Callsign").accesskit_node().role(), Role::TextInput);
    h.get_by_role_and_label(Role::CheckBox, "Active scan");
}
