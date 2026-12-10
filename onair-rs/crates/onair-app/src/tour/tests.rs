// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use egui::{Rect, pos2};

fn r() -> Rect {
    Rect::from_min_max(pos2(10.0, 10.0), pos2(100.0, 50.0))
}

#[test]
fn every_tour_has_steps_with_text() {
    assert_eq!(TOURS.len(), 4);
    assert_eq!(steps_of(None), FIRST_RUN);
    assert_eq!(steps_of(Some(1)), TOURS[1].steps);
    assert_eq!(steps_of(Some(99)), FIRST_RUN);
    for steps in TOURS.iter().map(|t| t.steps).chain([FIRST_RUN]) {
        assert!(!steps.is_empty());
        for s in steps {
            assert!(!s.title.is_empty() && s.text.ends_with('.'), "{}", s.title);
        }
    }
    assert_eq!(
        body(FIRST_RUN[2].text, 123),
        "123 modes, grouped by family. Use the search box to find one by name."
    );
    assert_eq!(body("No number.", 5), "No number.");
}

#[test]
fn an_anchor_is_present_for_two_frames() {
    let mut a = Anchors::default();
    assert!(!a.has(Anchor::Source, 0));
    a.set(Anchor::Source, r(), 7);
    assert!(a.has(Anchor::Source, 7) && a.has(Anchor::Source, 8));
    assert!(!a.has(Anchor::Source, 9));
    assert_eq!(a.get(Anchor::Source), Some(r()));
    assert_eq!(a.get(Anchor::Help), None);
    // an empty rectangle is not a part of the window
    a.set(
        Anchor::Help,
        Rect::from_min_max(pos2(5.0, 5.0), pos2(5.0, 9.0)),
        7,
    );
    assert!(!a.has(Anchor::Help, 7));
}

#[test]
fn steps_without_their_part_are_skipped() {
    let steps = FIRST_RUN;
    let mut a = Anchors::default();
    assert_eq!(a.next(steps, None, true, 1), None);
    assert_eq!(a.visible_count(steps, 1), 0);
    // Tuner (1), Spectrum (3) and Help (10) are on the screen
    for x in [Anchor::Tuning, Anchor::Spectrum, Anchor::Help] {
        a.set(x, r(), 1);
    }
    assert_eq!(a.visible_count(steps, 1), 3);
    assert_eq!(a.next(steps, None, true, 1), Some(1));
    assert_eq!(a.next(steps, Some(1), true, 1), Some(3));
    assert_eq!(a.next(steps, Some(3), true, 1), Some(10));
    assert_eq!(a.next(steps, Some(10), true, 1), None);
    assert_eq!(a.next(steps, Some(10), false, 1), Some(3));
    assert_eq!(a.next(steps, Some(1), false, 1), None);
    assert_eq!(a.next(steps, None, false, 1), None);
    assert_eq!(a.next(steps, Some(99), false, 1), Some(10));
    assert_eq!(
        (
            a.position(steps, 1, 1),
            a.position(steps, 3, 1),
            a.position(steps, 10, 1)
        ),
        (1, 2, 3)
    );
    assert_eq!(a.position(steps, 99, 1), 3);
    // the parts went away
    assert_eq!(a.visible_count(steps, 5), 0);
}

#[test]
fn the_first_run_tour_starts_once() {
    assert!(auto_start(true, false, true));
    assert!(!auto_start(false, false, true));
    assert!(!auto_start(true, true, true));
    // an update of an install that has settings already
    assert!(!auto_start(true, false, false));
    let s: TourSettings = serde_json::from_str("{}").unwrap();
    assert_eq!(s, TourSettings::default());
}

#[test]
fn marks_go_through_the_context() {
    let ctx = egui::Context::default();
    assert!(!anchors(&ctx).has(Anchor::View, ctx.cumulative_frame_nr()));
    mark(&ctx, Anchor::View, r());
    let a = anchors(&ctx);
    assert!(a.has(Anchor::View, ctx.cumulative_frame_nr()));
    assert_eq!(a.get(Anchor::View), Some(r()));
    assert_eq!(wanted(&ctx), None);
    set_wanted(&ctx, Some(Anchor::Modes));
    assert_eq!(wanted(&ctx), Some(Anchor::Modes));
    // the marks stay
    assert!(anchors(&ctx).has(Anchor::View, ctx.cumulative_frame_nr()));
}
