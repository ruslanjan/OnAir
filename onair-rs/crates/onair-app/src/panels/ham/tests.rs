// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the ham panels.

use super::*;

#[test]
fn panel_ids_and_settings() {
    let p = panels();
    assert_eq!(p.len(), 13);
    let mut ids: Vec<_> = p.iter().map(|x| x.id()).collect();
    assert!(ids.iter().all(|i| i.starts_with("ham_")));
    ids.sort();
    ids.dedup();
    assert_eq!(ids.len(), 13);
    for mut x in panels() {
        x.load("not json");
        x.load("{}");
        if let Some(s) = x.save() {
            x.load(&s);
        }
        assert_eq!(x.group(), PanelGroup::Ham);
    }
    // network use is off by default
    assert!(!WlSettings::default().wl.telnet_enabled);
    assert!(!ElSettings::default().network_enabled);
}

#[test]
fn wav_header() {
    let w = wav_bytes(&[0.0, 1.0, -1.0], 48000);
    assert_eq!(w.len(), 44 + 6);
    assert_eq!(&w[0..4], b"RIFF");
    assert_eq!(u32::from_le_bytes([w[24], w[25], w[26], w[27]]), 48000);
    assert_eq!(i16::from_le_bytes([w[46], w[47]]), (32767.0 * 0.8) as i16);
}

#[test]
fn free_space_box_gives_free_space() {
    // finding B18: "Free space" gave the template's usual (real) ground
    assert_eq!(keyer_antenna::ground_choice(0).kind, GroundType::Free);
    assert_eq!(keyer_antenna::ground_choice(1).kind, GroundType::Perfect);
    assert_eq!(keyer_antenna::ground_choice(2).kind, GroundType::Real);
}

/// Run `f` with a frame context: no snapshot, the station K1ABC, 14.074 MHz.
pub(super) fn with_cx<R>(
    decodes: &[onair_core::Decode],
    f: impl FnOnce(&mut PanelCtx<'_>) -> R,
) -> R {
    let snap = onair_engine::Snapshot::default();
    let st = onair_core::Station {
        callsign: "K1ABC".into(),
        ..Default::default()
    };
    let mut r = super::super::Requests::default();
    let mut cx = PanelCtx {
        snapshot: &snap,
        new_decodes: decodes,
        new_text: &[],
        mode: onair_core::ModeId("ft8"),
        center: 14.074e6,
        offset: 0.0,
        station: &st,
        identify: None,
        identify_all: false,
        whole_span: false,
        follow_calls: false,
        source: None,
        new_memories: &[],
        requests: &mut r,
    };
    f(&mut cx)
}

/// Draw a panel (and a section of it) headless for some frames.
pub(super) fn render(p: &mut dyn Panel, section: Option<&str>) {
    let ctx = egui::Context::default();
    let input = || egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::vec2(1200.0, 800.0),
        )),
        ..Default::default()
    };
    for _ in 0..3 {
        let mut out = ctx.run_ui(input(), |ui| {
            with_cx(&[], |cx| {
                p.tick(cx);
                let drawn = section.is_some_and(|s| p.section_ui(s, ui, cx));
                if !drawn {
                    p.ui(ui, cx);
                }
            })
        });
        out.textures_delta.clear();
    }
}

#[test]
fn every_page_draws_headless() {
    for mut p in panels() {
        let id = p.id();
        if matches!(
            id,
            "ham_operate"
                | "ham_log"
                | "ham_contest"
                | "ham_activate"
                | "ham_guide"
                | "ham_heard"
                | "ham_spots"
        ) {
            render(p.as_mut(), None);
        }
        if id == "ham_operate" {
            render(p.as_mut(), Some("header"));
        }
    }
}
