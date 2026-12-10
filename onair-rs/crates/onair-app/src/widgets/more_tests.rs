// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of Radio settings and the Tuner
//! section: headless frames, and the commands that a click sends.

use crate::settings::{Settings, SourceType};
use crate::widgets::radio_settings::{RadioUi, radio_settings};
use crate::widgets::tuner::{TunerUi, rate_row, second_mode};
use egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use onair_core::{DirectSampling, ModeId};
use onair_engine::{Command, SecondSpec, Snapshot};

/// The combo box that shows `text`.
fn combo<'a, S>(h: &'a Harness<'_, S>, text: &'a str) -> egui_kittest::Node<'a> {
    h.get_by(move |n| n.role() == Role::ComboBox && n.value().is_some_and(|v| v == text))
}

fn snap_rtl() -> Snapshot {
    Snapshot {
        controls: Some(onair_core::SourceControls {
            bias_tee: true,
            ppm: true,
            rtl: true,
            offset_tuning: true,
        }),
        rates: vec![1.024e6, 2.048e6, 2.4e6],
        auto_rate: 2.0e6,
        rate_note: Some("the radio runs at 2.048 Msps".into()),
        ..Snapshot::default()
    }
}

type RadioState = (Settings, RadioUi, Vec<Command>);

#[test]
fn radio_settings_send_their_commands() {
    let snap = snap_rtl();
    let mut s = Settings::default();
    s.source.kind = SourceType::RtlUsb;
    let mut h = Harness::builder()
        .with_size(egui::vec2(400.0, 900.0))
        .build_ui_state(
            move |ui, (s, r, out): &mut RadioState| {
                radio_settings(ui, s, &snap, r, out);
            },
            (s, RadioUi::default(), Vec::new()),
        );
    h.run();
    for l in [
        "Frequency correction",
        "Direct sampling (HF)",
        "Offset tuning",
        "Treat as DXpatrol SDR",
        "Converter (up-converter / LNB)",
    ] {
        h.get_by_label(l);
    }
    h.get_by_label("RTL AGC (chip gain)").click();
    h.run();
    match h.state().2.last() {
        Some(Command::SetRadioSettings(r)) => assert!(r.rtl_agc),
        other => panic!("{other:?}"),
    }
    h.get_by_label("Tuner AGC").click();
    h.run();
    assert!(!h.state().0.gain_auto);
    // a converter of the list
    combo(&h, "None").click();
    h.run();
    h.get_by_label("Ham It Up / Ham It Up Plus (125 MHz up)")
        .click();
    h.run();
    match h.state().2.last() {
        Some(Command::SetRadioSettings(r)) => {
            assert!(r.converter.active() && r.converter.lo_hz == 125e6)
        }
        other => panic!("{other:?}"),
    }
    h.get_by_label_contains("antenna 98.000000 MHz -> up-converter");
    // the calibration asks for a running receiver
    h.get_by_label("Calibrate...").click();
    h.run();
    h.get_by_label("Not with a converter in front of the radio.");
    // a preset keeps the settings and the ppm
    h.state_mut().0.radio.direct_sampling = DirectSampling::Q;
    h.state_mut().0.ppm = 3.0;
    h.state_mut().1.preset_name = "HF".into();
    h.run();
    h.get_by_label("Save").click();
    h.run();
    assert_eq!(h.state().0.radio_presets.len(), 1);
    h.state_mut().0.radio.direct_sampling = DirectSampling::Off;
    h.state_mut().0.ppm = 0.0;
    h.run();
    combo(&h, "Load (1)").click();
    h.run();
    h.get_by_label("HF").click();
    h.run();
    assert_eq!(h.state().0.radio.direct_sampling, DirectSampling::Q);
    assert_eq!(h.state().0.ppm, 3.0);
}

type TunerState = (Settings, TunerUi, Vec<Command>);

#[test]
fn tuner_rate_and_second_mode() {
    let snap = snap_rtl();
    let mut h = Harness::builder()
        .with_size(egui::vec2(420.0, 500.0))
        .build_ui_state(
            move |ui, (s, t, out): &mut TunerState| {
                rate_row(ui, s, &snap, out);
                second_mode(ui, s, &snap, t, out);
            },
            (Settings::default(), TunerUi::default(), Vec::new()),
        );
    h.run();
    h.get_by_label("the radio runs at 2.048 Msps");
    combo(&h, "Auto (2 Msps)").click();
    h.run();
    h.get_by_label("2.4 Msps").click();
    h.run();
    assert!(matches!(h.state().2.last(), Some(Command::SetSampleRate(Some(r))) if *r == 2.4e6));
    assert_eq!(h.state().0.sample_rate, Some(2.4e6));
    h.get_by_label("Second mode").click();
    h.run();
    h.get_by_label("Play its sound").click();
    h.run();
    assert!(
        h.state().2.len() == 1,
        "a stopped second mode waits for Run"
    );
    h.get_by_label("Run").click();
    h.run();
    let spec = SecondSpec {
        mode: ModeId("ais"),
        freq: 162e6,
        audio: true,
    };
    assert!(matches!(h.state().2.last(), Some(Command::SetSecondMode(Some(x))) if *x == spec));
    h.get_by_label_contains("Second: ");
    // AIS at 162 MHz is far from the capture of this test: the pop-up says so before Run
    h.get_by_label_contains("Does not fit");
}

#[test]
fn manual_rate_and_fit_check() {
    use crate::widgets::tuner::{manual_rate, second_fit};
    assert_eq!(manual_rate("2.4"), Some(2.4e6));
    assert_eq!(manual_rate(" 0,25 "), Some(0.25e6));
    assert_eq!(manual_rate("0"), None);
    assert_eq!(manual_rate("500"), None);
    assert_eq!(manual_rate("fast"), None);
    assert!(second_fit(100e6, 2e6, 100.5e6).is_ok_and(|t| t.starts_with("Fits: 0.500 MHz")));
    assert!(second_fit(100e6, 2e6, 101.5e6).is_err());
    assert!(second_fit(100e6, 0.0, 100e6).is_err());

    let snap = snap_rtl();
    let mut h = Harness::builder()
        .with_size(egui::vec2(420.0, 300.0))
        .build_ui_state(
            move |ui, (s, _t, out): &mut TunerState| rate_row(ui, s, &snap, out),
            (Settings::default(), TunerUi::default(), Vec::new()),
        );
    h.run();
    assert!(h.query_by_label("Set").is_none());
    combo(&h, "Auto (2 Msps)").click();
    h.run();
    h.get_by_label("Manual…").click();
    h.run();
    h.get_by(|n| n.role() == egui::accesskit::Role::TextInput)
        .focus();
    h.run();
    h.get_by(|n| n.role() == egui::accesskit::Role::TextInput)
        .type_text("1.2");
    h.run();
    h.get_by_label("Set").click();
    h.run();
    assert_eq!(h.state().0.sample_rate, Some(1.2e6));
    assert!(matches!(h.state().2.last(), Some(Command::SetSampleRate(Some(r))) if *r == 1.2e6));
    assert!(h.query_by_label("Set").is_none());
}

#[test]
fn old_settings_load_with_the_new_defaults() {
    let s: Settings = serde_json::from_str::<Settings>(r#"{"mode":"fm","sample_rate":-5}"#)
        .unwrap()
        .sanitized();
    assert_eq!(s.sample_rate, None);
    assert!(!s.second.on && s.radio_presets.is_empty());
    let mut n = Settings {
        sample_rate: Some(2.4e6),
        ..Settings::default()
    };
    n.radio.decimation = 4;
    let back: Settings = serde_json::from_str(&serde_json::to_string(&n).unwrap()).unwrap();
    assert_eq!(back, n);
}

/// The whole window with Radio settings open.
#[test]
fn headless_window_with_the_new_parts() {
    use crate::app::{OnAirApp, Options};
    use eframe::App as _;
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx.clone());
    let opts = Options {
        no_engine: true,
        show: Some("radio".into()),
        ..Options::default()
    };
    let mut app = OnAirApp::new(&cc, opts);
    let mut frame = eframe::Frame::_new_kittest();
    for _ in 0..4 {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1400.0, 1000.0),
            )),
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| app.ui(ui, &mut frame));
        out.textures_delta.clear();
        assert!(!ctx.tessellate(out.shapes, out.pixels_per_point).is_empty());
    }
}
