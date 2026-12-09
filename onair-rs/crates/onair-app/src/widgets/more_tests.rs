// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the audio clean-up pop-up, Radio settings and the Tuner
//! section: headless frames, and the commands that a click sends.

use crate::settings::{Settings, SourceType};
use crate::widgets::cleanup::cleanup_popup;
use crate::widgets::radio_settings::{RadioUi, radio_settings};
use crate::widgets::tuner::{TunerUi, rate_row, second_mode};
use egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use onair_core::{DirectSampling, ModeId};
use onair_engine::{AudioProfile, CleanupBank, CleanupChoice, Command, SecondSpec, Snapshot};

/// The combo box that shows `text`.
fn combo<'a, S>(h: &'a Harness<'_, S>, text: &'a str) -> egui_kittest::Node<'a> {
    h.get_by(move |n| n.role() == Role::ComboBox && n.value().is_some_and(|v| v == text))
}

type CleanupState = (CleanupBank, bool, Vec<Command>);

fn cleanup_harness(mode: ModeId) -> Harness<'static, CleanupState> {
    Harness::builder().with_size(egui::vec2(560.0, 560.0)).build_ui_state(
        move |ui, (bank, adv, out): &mut CleanupState| cleanup_popup(ui, bank, adv, mode, None, out),
        (CleanupBank::default(), false, Vec::new()),
    )
}

#[test]
fn cleanup_popup_sends_its_commands() {
    let mut h = cleanup_harness(ModeId("dmr"));
    h.run();
    combo(&h, "Automatic (Digital voice)");
    h.get_by_label("Voice noise remover (neural)");
    h.get_by_label("On").click();
    h.run();
    let last = h.state().2.last().cloned();
    match last {
        Some(Command::SetCleanup { profile, settings }) => {
            assert_eq!(profile, AudioProfile::DigitalVoice);
            assert!(settings.master);
        }
        other => panic!("{other:?}"),
    }
    assert!(h.state().0.get(AudioProfile::DigitalVoice).master);
    // Advanced: every switch of the chain
    h.get_by_label("Advanced").click();
    h.run();
    assert!(h.state().1);
    for l in [
        "Noise reduction",
        "Auto notch",
        "Manual notch",
        "Remove CTCSS/DCS tone",
        "Leveller",
        "Do not boost the noise between transmissions",
        "Silence gate",
        "Voice emphasis",
        "De-esser",
        "Record the cleaned sound",
    ] {
        h.get_by_label(l);
    }
    h.get_by_label("Silence gate").click();
    h.run();
    assert!(matches!(h.state().2.last(), Some(Command::SetCleanup { settings, .. }) if settings.gate));
    h.get_by_label("Reset to the preset").click();
    h.run();
    let s = h.state().0.get(AudioProfile::DigitalVoice);
    assert!(s.master && !s.gate, "the preset, with On kept");
    // a chosen kind
    combo(&h, "Automatic (Digital voice)").click();
    h.run();
    h.get_by_label("SSB / HF").click();
    h.run();
    assert!(
        h.state()
            .2
            .iter()
            .any(|c| matches!(c, Command::SetCleanupChoice { mode: ModeId("dmr"), choice: CleanupChoice::Profile(AudioProfile::Ssb) }))
    );
    combo(&h, "SSB / HF");
}

fn snap_rtl() -> Snapshot {
    Snapshot {
        controls: Some(onair_core::SourceControls { bias_tee: true, ppm: true, rtl: true, offset_tuning: true }),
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
    let mut h = Harness::builder().with_size(egui::vec2(400.0, 900.0)).build_ui_state(
        move |ui, (s, r, out): &mut RadioState| {
            radio_settings(ui, s, &snap, r, out);
        },
        (s, RadioUi::default(), Vec::new()),
    );
    h.run();
    for l in ["Frequency correction", "Direct sampling (HF)", "Offset tuning", "Treat as DXpatrol SDR", "Converter (up-converter / LNB)"] {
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
    h.get_by_label("Ham It Up / Ham It Up Plus (125 MHz up)").click();
    h.run();
    match h.state().2.last() {
        Some(Command::SetRadioSettings(r)) => assert!(r.converter.active() && r.converter.lo_hz == 125e6),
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
    let mut h = Harness::builder().with_size(egui::vec2(420.0, 500.0)).build_ui_state(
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
    assert!(h.state().2.len() == 1, "a stopped second mode waits for Run");
    h.get_by_label("Run").click();
    h.run();
    let spec = SecondSpec { mode: ModeId("ais"), freq: 162e6, audio: true };
    assert!(matches!(h.state().2.last(), Some(Command::SetSecondMode(Some(x))) if *x == spec));
    h.get_by_label_contains("Second: ");
}

#[test]
fn old_settings_load_with_the_new_defaults() {
    let s: Settings = serde_json::from_str::<Settings>(r#"{"mode":"fm","sample_rate":-5}"#).unwrap().sanitized();
    assert_eq!(s.cleanup, CleanupBank::default());
    assert_eq!(s.sample_rate, None);
    assert!(!s.second.on && s.radio_presets.is_empty());
    let mut n = Settings { sample_rate: Some(2.4e6), ..Settings::default() };
    n.radio.decimation = 4;
    n.cleanup.choose("fm", CleanupChoice::Profile(AudioProfile::Nfm));
    let back: Settings = serde_json::from_str(&serde_json::to_string(&n).unwrap()).unwrap();
    assert_eq!(back, n);
}

/// The whole window with Radio settings and the clean-up pop-up open.
#[test]
fn headless_window_with_the_new_parts() {
    use crate::app::{OnAirApp, Options};
    use eframe::App as _;
    for show in ["radio", "cleanup"] {
        let ctx = egui::Context::default();
        let cc = eframe::CreationContext::_new_kittest(ctx.clone());
        let opts = Options { no_engine: true, show: Some(show.into()), ..Options::default() };
        let mut app = OnAirApp::new(&cc, opts);
        let mut frame = eframe::Frame::_new_kittest();
        for _ in 0..4 {
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 1000.0))),
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| app.ui(ui, &mut frame));
            out.textures_delta.clear();
            assert!(!ctx.tessellate(out.shapes, out.pixels_per_point).is_empty());
        }
        if show == "cleanup" {
            assert!(egui::Popup::is_id_open(&ctx, crate::widgets::cleanup::popup_id()));
        }
    }
}
