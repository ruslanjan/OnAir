// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! kittest tests of the Audio cleanup pop-up.

use crate::settings::Settings;
use crate::widgets::cleanup_popup::{choice_text, popup_ui, stages_text};
use crate::widgets::toolbar::{ToolbarState, ToolbarText, toolbar};
use egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use onair_core::{ModeId, RxStatus};
use onair_engine::{AudioProfile, CleanupBank, CleanupStats};

type State = (CleanupBank, bool);

fn harness(mode: &'static str, advanced: bool) -> Harness<'static, State> {
    Harness::builder()
        .with_size(egui::vec2(560.0, 520.0))
        .build_ui_state(
            move |ui, (bank, adv): &mut State| {
                popup_ui(ui, bank, adv, ModeId(mode), &CleanupStats::default());
            },
            (CleanupBank::default(), advanced),
        )
}

/// The text that the "Settings for" box shows.
fn chosen(h: &Harness<'static, State>) -> String {
    h.get_by_role(Role::ComboBox).value().unwrap_or_default()
}

#[test]
fn texts() {
    assert_eq!(
        choice_text(AudioProfile::DigitalVoice, true),
        "Automatic (Digital voice)"
    );
    assert_eq!(choice_text(AudioProfile::Nfm, false), "NFM / VHF / UHF");
    assert_eq!(
        stages_text(&AudioProfile::DigitalVoice.preset()),
        "leveller"
    );
    assert_eq!(
        stages_text(&AudioProfile::Off.preset()),
        "Nothing is on for this kind of mode. See Advanced."
    );
    assert_eq!(
        stages_text(&AudioProfile::Generic.preset()),
        "noise reduction, auto notch, leveller"
    );
}

#[test]
fn basic_tab_turns_the_clean_up_on_for_the_kind_of_the_mode() {
    let mut h = harness("dmr", false);
    assert_eq!(chosen(&h), "Automatic (Digital voice)");
    h.get_by_label("leveller");
    assert!(h.query_by_label("Silence gate").is_none());
    h.get_by_label("On").click();
    h.run();
    h.get_by_label("Voice noise remover (neural)").click();
    h.run();
    let s = h.state().0.get(AudioProfile::DigitalVoice);
    assert!(s.master && s.neural);
    // the other kinds are untouched
    assert_eq!(
        h.state().0.get(AudioProfile::Nfm),
        AudioProfile::Nfm.preset()
    );
    h.get_by_label("leveller, voice noise remover");
    h.get_by_label("Advanced").click();
    h.run();
    assert!(h.state().1);
    h.get_by_label("Silence gate");
}

#[test]
fn music_and_data_get_no_neural_switch_in_basic() {
    let h = harness("fm", false);
    assert_eq!(chosen(&h), "Automatic (WFM broadcast)");
    assert!(h.query_by_label("Voice noise remover (neural)").is_none());
    let h = harness("pocsag", false);
    assert_eq!(chosen(&h), "Automatic (Data (off))");
    h.get_by_label_contains("A data mode");
}

#[test]
fn advanced_tab_edits_each_stage_and_resets_to_the_preset() {
    let mut h = harness("nfm", true);
    h.get_by_label("On").click();
    h.run();
    for label in [
        "Noise reduction",
        "Manual notch",
        "Remove CTCSS/DCS tone",
        "Do not boost the noise between transmissions",
        "Record the cleaned sound",
    ] {
        // the sliders of a stage carry the name of its switch: take the switch
        h.get_by(|n| n.role() == Role::CheckBox && n.label().as_deref() == Some(label))
            .click();
        h.run();
    }
    let s = h.state().0.get(AudioProfile::Nfm);
    let p = AudioProfile::Nfm.preset();
    assert!(s.master && !s.nr && s.notch && !s.sub_hp && !s.level_hold && s.rec_cleaned);
    assert!(p.nr && !p.notch && p.sub_hp && p.level_hold);
    h.get_by_label("Skip silence in the recording");
    h.get_by_label("Reset to the preset").click();
    h.run();
    // the preset comes back, the On switch stays
    assert_eq!(h.state().0.get(AudioProfile::Nfm), p.with_master(true));
}

#[test]
fn settings_for_chooses_a_kind_for_the_mode_only() {
    let mut h = harness("dmr", true);
    h.get_by_role(Role::ComboBox).click();
    h.run();
    h.get_by_label("SSB / HF").click();
    h.run();
    assert_eq!(h.state().0.profile_for("dmr"), (AudioProfile::Ssb, false));
    assert_eq!(
        h.state().0.profile_for("tetra"),
        (AudioProfile::DigitalVoice, true)
    );
    assert_eq!(chosen(&h), "SSB / HF");
    h.get_by_role(Role::ComboBox).click();
    h.run();
    h.get_by_label("Automatic").click();
    h.run();
    assert_eq!(
        h.state().0.profile_for("dmr"),
        (AudioProfile::DigitalVoice, true)
    );
}

#[test]
fn the_button_next_to_the_volume_opens_the_pop_up() {
    let status = RxStatus::default();
    let stats = CleanupStats::default();
    let mut h = Harness::builder()
        .with_size(egui::vec2(1800.0, 500.0))
        .build_ui_state(
            |ui, (s, text): &mut (Settings, ToolbarText)| {
                let st = ToolbarState {
                    running: false,
                    engine_ok: true,
                    status: &status,
                    recording: false,
                    adc_peak_db: None,
                    listen: 100e6,
                    cleanup: &stats,
                    starred: false,
                };
                toolbar(ui, s, &st, text);
            },
            (Settings::default(), ToolbarText::default()),
        );
    assert!(h.query_by_role(Role::ComboBox).is_none());
    h.get_by_label("Audio cleanup").click();
    h.run();
    h.get_by_role(Role::ComboBox);
    h.get_by_label("On").click();
    h.run();
    let s = &h.state().0;
    assert!(s.cleanup.settings_for(s.mode.0).master);
    // the pop-up stays open after a click inside it
    h.get_by_role(Role::ComboBox);
    // the "Settings for" list opens in the pop-up and does not close it
    h.get_by_role(Role::ComboBox).click();
    h.run();
    h.get_by_label("SSB / HF").click();
    h.run();
    assert_eq!(
        h.get_by_role(Role::ComboBox).value().as_deref(),
        Some("SSB / HF")
    );
    let s = &h.state().0;
    assert_eq!(s.cleanup.profile_for(s.mode.0), (AudioProfile::Ssb, false));
}

#[test]
fn the_bank_is_saved_and_repaired() {
    let mut s = Settings::default();
    let mut nfm = AudioProfile::Nfm.preset().with_master(true);
    nfm.nr_strength = 0.9;
    s.cleanup.set(AudioProfile::Nfm, nfm.clone());
    s.cleanup_advanced = true;
    let back: Settings = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
    assert_eq!(back.cleanup.get(AudioProfile::Nfm), nfm);
    assert!(back.cleanup_advanced);
    // a damaged file: too few kinds and a value out of range
    let mut bad = Settings::default();
    bad.cleanup.profiles.truncate(2);
    bad.cleanup.profiles[1].nr_strength = 7.0;
    let fixed = bad.sanitized();
    assert_eq!(fixed.cleanup.profiles.len(), AudioProfile::ALL.len());
    assert_eq!(fixed.cleanup.profiles[1].nr_strength, 1.0);
    assert_eq!(
        fixed.cleanup.get(AudioProfile::Cw),
        AudioProfile::Cw.preset()
    );
}
