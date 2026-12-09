// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! kittest tests of the Radio settings and the Tuner section.

use crate::radio_saved::RadioSaved;
use crate::settings::SourceType;
use crate::widgets::radio_settings::{RadioOut, converter_text, radio_section, title};
use crate::widgets::tuner::{TunerText, rate_row, rate_text, second_button_text, second_popup};
use egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use onair_core::{Converter, DirectSampling, ModeId, SourceControls};
use onair_engine::Snapshot;

type RadioState = (RadioSaved, f64, Vec<RadioOut>);

fn radio(snap: Snapshot) -> Harness<'static, RadioState> {
    Harness::builder().with_size(egui::vec2(380.0, 620.0)).build_ui_state(
        move |ui, (saved, ppm, out): &mut RadioState| {
            out.push(radio_section(ui, saved, ppm, &snap, 100e6));
        },
        (RadioSaved::default(), 0.0, Vec::new()),
    )
}

/// The switch or the button with this label (a box that a label names has
/// the same name).
fn press<S>(h: &mut Harness<'_, S>, role: Role, label: &str) {
    h.get_by(|n| n.role() == role && n.label().as_deref() == Some(label)).click();
    h.run();
}

fn combo_value<S>(h: &Harness<'_, S>, label: &str) -> String {
    h.get_by(|n| n.role() == Role::ComboBox && n.label().as_deref() == Some(label)).value().unwrap_or_default()
}

#[test]
fn texts() {
    assert_eq!(title(0), "Radio settings");
    assert_eq!(title(2), "Radio settings (2 changed)");
    let c = Converter::from_preset("spyverter");
    assert_eq!(converter_text(&c, 7.1e6), "antenna 7.100000 MHz -> up-converter LO 120.000000 -> radio 127.100000 MHz");
    assert_eq!(rate_text(None, 2e6), "Auto (2 Msps)");
    assert_eq!(rate_text(Some(2.4e6), 2e6), "2.4 Msps");
}

#[test]
fn radio_settings_edit_the_saved_settings() {
    let mut h = radio(Snapshot::default());
    press(&mut h, Role::CheckBox, "RTL AGC (chip gain)");
    press(&mut h, Role::CheckBox, "Treat as RTL-SDR Blog V4 / V4L");
    press(&mut h, Role::CheckBox, "Treat as DXpatrol SDR");
    let r = &h.state().0.radio;
    assert!(r.rtl_agc && r.treat_as_v4 && r.treat_as_dxpatrol);
    assert_eq!(h.state().0.changed(0.0), 3);

    press(&mut h, Role::ComboBox, "Direct sampling (HF)");
    h.get_by_label("Q input").click();
    h.run();
    assert_eq!(h.state().0.radio.direct_sampling, DirectSampling::Q);

    assert_eq!(combo_value(&h, "Converter (up-converter / LNB)"), "None");
    assert!(h.query_by_label("Mirror the spectrum (swap I and Q)").is_none());
    press(&mut h, Role::ComboBox, "Converter (up-converter / LNB)");
    h.get_by_label("SpyVerter (120 MHz up)").click();
    h.run();
    assert_eq!(h.state().0.radio.converter.preset, "spyverter");
    h.get_by_label_contains("radio 220.000000 MHz");
    press(&mut h, Role::CheckBox, "Mirror the spectrum (swap I and Q)");
    assert!(h.state().0.radio.converter.invert);

    press(&mut h, Role::ComboBox, "Decimate in OnAir");
    h.get_by_label("4 x").click();
    h.run();
    assert_eq!(h.state().0.radio.decimation, 4);

    assert!(!h.state().2.iter().any(|o| o.calibrate));
    press(&mut h, Role::Button, "Calibrate...");
    assert!(h.state().2.iter().any(|o| o.calibrate));
}

#[test]
fn a_radio_without_the_rtl_settings_has_them_off() {
    let snap = Snapshot { controls: Some(SourceControls::default()), source_notes: vec!["Below the range of the tuner".to_owned()], ..Snapshot::default() };
    let mut h = radio(snap);
    press(&mut h, Role::CheckBox, "RTL AGC (chip gain)");
    press(&mut h, Role::Button, "Calibrate...");
    assert!(!h.state().0.radio.rtl_agc);
    assert!(!h.state().2.iter().any(|o| o.calibrate));
    h.get_by_label("Below the range of the tuner");
    // the converter and the decimation are the engine's: any radio has them
    press(&mut h, Role::ComboBox, "Decimate in OnAir");
    h.get_by_label("2 x").click();
    h.run();
    assert_eq!(h.state().0.radio.decimation, 2);
}

type TunerState = (RadioSaved, TunerText);

fn tuner(snap: Snapshot, source: SourceType, popup: bool) -> Harness<'static, TunerState> {
    Harness::builder().with_size(egui::vec2(420.0, 420.0)).build_ui_state(
        move |ui, (saved, text): &mut TunerState| {
            if popup {
                second_popup(ui, saved, text, ModeId("fm"), &snap, 100e6);
            } else {
                rate_row(ui, saved, text, ModeId("fm"), &snap, source);
            }
        },
        (RadioSaved::default(), TunerText::default()),
    )
}

#[test]
fn rate_box_chooses_a_rate_for_the_mode() {
    let snap = Snapshot { auto_rate: 2e6, rates: vec![1e6, 2.4e6], rate_note: Some("radio runs at 2.048 Msps".to_owned()), ..Snapshot::default() };
    let mut h = tuner(snap.clone(), SourceType::RtlUsb, false);
    assert_eq!(combo_value(&h, "RATE"), "Auto (2 Msps)");
    h.get_by_label("radio runs at 2.048 Msps");
    press(&mut h, Role::ComboBox, "RATE");
    h.get_by_label("2.4 Msps").click();
    h.run();
    assert_eq!(h.state().0.rate_for(ModeId("fm")), Some(2.4e6));
    assert_eq!(h.state().0.rate_for(ModeId("dmr")), None);
    assert_eq!(combo_value(&h, "RATE"), "2.4 Msps");
    press(&mut h, Role::ComboBox, "RATE");
    h.get_by_label("Auto (2 Msps)").click();
    h.run();
    assert_eq!(h.state().0.rate_for(ModeId("fm")), None);
    // Manual: a typed rate
    press(&mut h, Role::ComboBox, "RATE");
    h.get_by_label("Manual…").click();
    h.run();
    h.get_by(|n| n.role() == Role::TextInput).focus();
    h.run();
    h.get_by(|n| n.role() == Role::TextInput).type_text("1.2");
    h.run();
    press(&mut h, Role::Button, "Set");
    assert_eq!(h.state().0.rate_for(ModeId("fm")), Some(1.2e6));
    assert!(h.query_by_label("Set").is_none());

    let file = tuner(Snapshot { sample_rate: 2.4e6, ..snap }, SourceType::File, false);
    file.get_by_label("2.4 Msps (file)");
    assert!(file.query_by(|n| n.role() == Role::ComboBox).is_none());
}

#[test]
fn second_mode_runs_and_stops() {
    let snap = Snapshot { center: 100e6, sample_rate: 2.4e6, ..Snapshot::default() };
    let mut h = tuner(snap, SourceType::RtlUsb, true);
    assert_eq!(second_button_text(&h.state().0), "Second mode");
    press(&mut h, Role::ComboBox, "Mode");
    // the first mode (FM) is not offered; take the first mode of the list
    // (a row far down the list is outside the pop-up until it is scrolled)
    let pick = onair_modes::registry::all().iter().map(|d| &d.info).find(|i| i.id != ModeId("fm") && (i.default_frequency - 100e6).abs() > 2e6).expect("a mode");
    let (id, dmr) = (pick.id, pick.name);
    h.get_by(|n| n.role() != Role::ComboBox && n.label().as_deref() == Some(dmr)).click();
    h.run();
    // the mode's own frequency is far from the band: it starts at the tuned one
    assert_eq!(h.state().0.second.mhz, 100.0);
    h.get_by_label_contains("Fits: 0.000 MHz");
    assert!(h.state().0.second.spec().is_none());
    press(&mut h, Role::Button, "Run");
    let spec = h.state().0.second.spec().expect("runs");
    assert_eq!((spec.mode, spec.freq, spec.audio), (id, 100e6, false));
    assert_eq!(second_button_text(&h.state().0), format!("Second: {dmr} 100.000 MHz"));
    press(&mut h, Role::CheckBox, "Play its sound");
    assert!(h.state().0.second.spec().is_some_and(|s| s.audio));
    press(&mut h, Role::Button, "Off");
    assert!(h.state().0.second.spec().is_none());
    assert_eq!(h.state().0.second.mode, id.0);
}
