// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of push to talk: the release check of each frame and the time limit. Nothing is transmitted.

use super::ptt::{PTT_MAX_S, duration_s, ptt_held};
use super::*;

/// A context whose last frame had the primary button down at `pos` (or up), with or without focus.
fn ctx_with(pos: egui::Pos2, pressed: bool, focused: bool) -> egui::Context {
    let ctx = egui::Context::default();
    let mut events = vec![egui::Event::PointerMoved(pos)];
    if pressed {
        events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
    }
    let mut out = ctx.run_ui(
        egui::RawInput {
            events,
            focused,
            ..Default::default()
        },
        |_| {},
    );
    // no renderer in a test: the font texture is not uploaded
    out.textures_delta.clear();
    ctx
}

/// A panel with push to talk on, as the button left it.
fn held_panel(ctx: Option<egui::Context>) -> TxPanel {
    let mut p = TxPanel::default();
    p.s.what = What::Voice;
    p.s.audio = AudioIn::Microphone;
    p.ptt_down = true;
    p.ptt.drawn = true;
    p.ptt.rect = Some(egui::Rect::from_min_size(
        egui::pos2(10.0, 10.0),
        egui::vec2(220.0, 36.0),
    ));
    p.ptt.ctx = ctx;
    p
}

#[test]
fn held_needs_all_four() {
    assert!(ptt_held(true, true, true, true));
    for i in 0..4 {
        let mut a = [true; 4];
        a[i] = false;
        assert!(!ptt_held(a[0], a[1], a[2], a[3]), "{a:?}");
    }
}

#[test]
fn a_held_button_stays_on() {
    let mut p = held_panel(Some(ctx_with(egui::pos2(50.0, 20.0), true, true)));
    p.ptt_tick();
    assert!(p.ptt_down);
    assert!(!p.ptt.drawn, "the tick takes the drawn mark");
}

#[test]
fn not_drawn_releases() {
    let mut p = held_panel(Some(ctx_with(egui::pos2(50.0, 20.0), true, true)));
    p.ptt.drawn = false;
    p.ptt_tick();
    assert!(!p.ptt_down);
    assert_eq!(p.message, "push to talk released");
}

#[test]
fn lost_focus_pointer_up_or_off_the_button_releases() {
    for (pos, pressed, focused) in [
        (egui::pos2(50.0, 20.0), true, false),
        (egui::pos2(50.0, 20.0), false, true),
        (egui::pos2(500.0, 500.0), true, true),
    ] {
        let mut p = held_panel(Some(ctx_with(pos, pressed, focused)));
        p.ptt_tick();
        assert!(!p.ptt_down, "{pos:?} {pressed} {focused}");
    }
    let mut p = held_panel(None);
    p.ptt_tick();
    assert!(!p.ptt_down, "no context: release");
}

#[test]
fn push_to_talk_always_has_a_time_limit() {
    let mut s = Saved {
        endless: true,
        ..Saved::default()
    };
    assert_eq!(duration_s(&s, false), None);
    let limit = PTT_MAX_S.min(safety::effective_time_limit(&s.safety));
    assert_eq!(duration_s(&s, true), Some(limit));
    s.safety.time_limit_s = 30.0;
    assert_eq!(duration_s(&s, true), Some(30.0));
    s.endless = false;
    s.seconds = 10.0;
    assert_eq!(duration_s(&s, true), Some(10.0));
    s.seconds = 1e6;
    assert_eq!(duration_s(&s, true), Some(30.0));
    assert_eq!(duration_s(&s, false), Some(1e6));
}
