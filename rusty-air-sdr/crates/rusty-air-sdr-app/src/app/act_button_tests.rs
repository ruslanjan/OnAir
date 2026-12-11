// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Buttons that act on a list or a state are off while there is nothing.

use super::*;
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};

type State = (RustyAirSdrApp, eframe::Frame);

/// The data of the app (history, logs, lists) in an empty folder of this
/// test run, never the user's: a saved list would turn a button on.
fn empty_data_dir() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        let d = std::env::temp_dir().join(format!("rusty-air-sdr-act-{}", std::process::id()));
        let _ = std::fs::create_dir_all(&d);
        // SAFETY: set once, before this test reads the data folder
        unsafe { std::env::set_var(rusty_air_sdr_store::DATA_DIR_ENV, &d) };
    });
}

fn open(panel: &str) -> Harness<'static, State> {
    empty_data_dir();
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    app.open_panel(panel);
    let mut h = Harness::builder().with_size(egui::vec2(1600.0, 1000.0)).with_max_steps(60).with_accessibility_check(false).build_ui_state(
        |ui, (app, frame): &mut State| eframe::App::ui(app, ui, frame),
        (app, eframe::Frame::_new_kittest()),
    );
    h.run_steps(4);
    h
}

/// A button that acts on a list or a state is off while there is nothing
/// to act on (the audit found them doing nothing, without a word).
#[test]
fn buttons_with_nothing_to_act_on_are_off() {
    for (panel, label) in [
        ("tx_transmit", "Clear"),
        ("tx_transmit", "Copy as CSV"),
        ("scan_scanner", "Clear"),
        ("scan_log", "Clear"),
        ("scan_channels", "Mute all"),
        ("scan_channels", "Unmute all"),
        ("scan_sweep", "Clear signals"),
        ("ham_heard", "Clear"),
        ("ham_spots", "Clear"),
        ("ham_aprs", "Clear"),
        ("ham_activate", "Stop"),
        ("ham_operate", "Clear DX"),
        ("ham_echolink", "Send"),
        ("geo_map", "Clear tracks"),
        ("audio_voice", "Release hold"),
        ("audio_voice", "Clear history"),
        ("audio_time_machine", "Discard"),
        ("toolbox_trunking", "Clear"),
    ] {
        let h = open(panel);
        let nodes: Vec<_> = h.query_all_by_label(label).collect();
        assert!(!nodes.is_empty(), "{panel}: no {label}");
        assert!(nodes.iter().all(|n| n.accesskit_node().is_disabled()), "{panel}: {label} is on with nothing to act on");
    }
}
