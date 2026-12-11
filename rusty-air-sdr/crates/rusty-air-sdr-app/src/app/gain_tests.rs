// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The gain stages of a radio (LNA, VGA ...) in the Gain part of the left panel.

use super::*;
use eframe::App as _;
use rusty_air_sdr_core::GainStage;

fn app_with_stages() -> RustyAirSdrApp {
    app_and_ctx().0
}

fn app_and_ctx() -> (RustyAirSdrApp, egui::Context) {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    let gain_stages = vec![
        GainStage::new("hackrf.lna", "LNA", (0.0, 40.0), 8.0, "dB", 16.0),
        GainStage::new("hackrf.vga", "VGA", (0.0, 62.0), 2.0, "dB", 20.0),
    ];
    app.snap = Arc::new(Snapshot { running: true, sample_rate: 2.4e6, gain_stages, ..Snapshot::default() });
    (app, ctx)
}

#[test]
fn only_changed_stages_of_a_gain_by_hand_go_to_the_engine() {
    let mut app = app_with_stages();
    let (lna, vga) = ("hackrf.lna".to_owned(), "hackrf.vga".to_owned());
    app.s.stage_gains.insert(lna.clone(), 24.0);
    // a stage of another radio is not sent to this one
    app.s.stage_gains.insert("airspy.mixer".into(), 9.0);
    app.s.gain_auto = true;
    assert!(app.pending_stages().is_empty());
    app.s.gain_auto = false;
    assert_eq!(app.pending_stages(), [(lna.clone(), Some(24.0))]);
    app.sent.stages.insert(lna.clone(), 24.0);
    assert!(app.pending_stages().is_empty());
    app.s.stage_gains.insert(vga.clone(), 30.0);
    assert_eq!(app.pending_stages(), [(vga, Some(30.0))]);
    // a stage that follows the Gain again is taken back
    app.s.stage_gains.remove(&lna);
    assert_eq!(app.pending_stages()[0], (lna, None));
}

#[test]
fn a_gain_from_a_panel_takes_the_stages_of_this_radio_back() {
    let mut app = app_with_stages();
    app.s.gain_auto = false;
    app.s.gain_db = 30.0;
    app.s.stage_gains.insert("hackrf.lna".into(), 24.0);
    app.s.stage_gains.insert("airspy.mixer".into(), 9.0);
    // the Gain controls' own value: the stages stay
    app.send(rusty_air_sdr_engine::Command::SetGain(Some(30.0)));
    assert_eq!(app.s.stage_gains.len(), 2);
    // a preset's gain: this radio's stages follow it, another radio's are kept
    app.send(rusty_air_sdr_engine::Command::SetGain(Some(12.0)));
    assert_eq!(app.s.stage_gains.keys().collect::<Vec<_>>(), ["airspy.mixer"]);
}

/// The left panel draws one slider for each stage, with a gain by hand and with automatic gain.
#[test]
fn stage_sliders_draw() {
    let (mut app, ctx) = app_and_ctx();
    let mut frame = eframe::Frame::_new_kittest();
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 840.0));
    for i in 0..6 {
        app.s.gain_auto = i < 3;
        let input = egui::RawInput { screen_rect: Some(screen), ..Default::default() };
        ctx.run_ui(input, |ui| app.ui(ui, &mut frame)).textures_delta.clear();
    }
    // drawing alone changes no stage
    assert!(app.s.stage_gains.is_empty());
}
