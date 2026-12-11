// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the SSB conversations window: the demo signals through the
//! scanner and the book, listening, the buttons and each tab drawn.

use super::ui::age_text;
use super::*;
use crate::panels::toolbox::tests::{draw, temp_dir, with_snap};
use rusty_air_sdr_core::Station;
use rusty_air_sdr_engine::Snapshot;

#[test]
fn the_demo_finds_conversations_and_the_window_draws() {
    let dir = temp_dir("ssb");
    let mut p = SsbPanel::new(dir.clone());
    p.load(r#"{"scan_on":false,"gap_sec":40.0,"favorites":[7100000.0]}"#);
    p.load("not json");
    assert!(!p.s.scan_on && p.s.gap_sec == 40.0);
    p.demo = true;
    p.s.auto_record = true;
    p.apply();
    run_demo(&p.core, &p.demo_busy, &p.demo_now, 20.0);
    let n = lock(&p.core).book.len();
    assert!(n >= 1, "the demo stations are found");
    let now = p.now();
    let first = lock(&p.core).book.list(&p.v.filter(), SortBy::Activity)[0].clone();
    // In the demo, Listen tunes nothing.
    let st = Station::default();
    let (_, r) = with_snap(&Snapshot::default(), &[], &st, 14.2e6, |cx| p.act(first.id, 1, cx, now));
    assert!(r.mode.is_none() && r.offset.is_none());
    assert!(p.note.starts_with("Demo signals"));
    with_snap(&Snapshot::default(), &[], &st, 14.2e6, |cx| p.act(first.id, 0, cx, now));
    assert!(p.s.favorites.contains(&first.dial_hz.round()) || lock(&p.core).book.find(first.id).unwrap().favorite);
    for tab in 0..3 {
        p.v.tab = tab;
        draw(&mut p, &st);
    }
    assert!(p.export("csv").starts_with("Saved"));
    assert!(std::fs::read_to_string(dir.join("ssb-conversations/conversations.csv")).unwrap().starts_with("id,frequency_mhz"));
    p.stop_demo();
    assert!(lock(&p.core).book.is_empty());
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn listen_tunes_inside_or_retunes_outside_the_span() {
    let dir = temp_dir("ssb-listen");
    let mut p = SsbPanel::new(dir.clone());
    run_demo(&p.core, &p.demo_busy, &p.demo_now, 12.0);
    let c = lock(&p.core).book.list(&p.v.filter(), SortBy::Frequency)[0].clone();
    let st = Station::default();
    let not_running = Snapshot::default();
    let (ok, _) = with_snap(&not_running, &[], &st, c.dial_hz, |cx| p.listen(c.id, cx));
    assert!(!ok && p.note == "Start the radio first.");
    let inside = Snapshot { running: true, center: c.dial_hz - 10_000.0, sample_rate: 96_000.0, ..Default::default() };
    let (ok, r) = with_snap(&inside, &[], &st, inside.center, |cx| p.listen(c.id, cx));
    assert!(ok);
    assert_eq!((r.center, r.offset, r.mode), (None, Some(10_000.0), Some(listen_mode(&c))));
    let outside = Snapshot { running: true, center: c.dial_hz + 1e6, sample_rate: 240_000.0, ..Default::default() };
    let (_, r) = with_snap(&outside, &[], &st, outside.center, |cx| p.listen(c.id, cx));
    assert_eq!((r.center, r.offset), (Some(c.dial_hz - 25_000.0), Some(25_000.0)));
    assert_eq!(p.listening, Some(c.id));
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn texts() {
    assert_eq!(age_text(-3.0), "0s");
    assert_eq!(age_text(185.0), "3m 05s");
    assert_eq!(age_text(7800.0), "2h 10m");
    let f = View { band: 6, side: 2, min_s: 3, ..View::default() }.filter();
    assert_eq!((f.band.as_str(), f.side, f.min_snr_db), ("20 m", Side::Lsb, Some(12.0)));
}

/// The search costs a large part of a processor core at a wide capture: it
/// runs only for somebody (the open window, or automatic recording).
#[test]
fn the_search_runs_only_while_it_is_in_use() {
    let dir = temp_dir("ssb-in-use");
    let mut p = SsbPanel::new(dir.clone());
    let st = Station::default();
    let tap = SsbTap { on: p.on.clone(), tx: bounded(1).0 };
    // a window that was never opened: the engine does not call the tap
    p.load("{}");
    with_snap(&Snapshot::default(), &[], &st, 14.2e6, |cx| p.tick(cx));
    assert!(p.s.scan_on && tap.wants() == TapMask::NONE);
    draw(&mut p, &st);
    assert!(tap.wants() == TapMask::IQ, "the open window searches");
    // the window closed some time ago
    p.drawn = Instant::now().checked_sub(OPEN_FOR * 2);
    with_snap(&Snapshot::default(), &[], &st, 14.2e6, |cx| p.tick(cx));
    assert!(tap.wants() == TapMask::NONE);
    // automatic recording works with the window closed
    p.load(r#"{"auto_record":true}"#);
    assert!(tap.wants() == TapMask::IQ);
    p.load(r#"{"auto_record":true,"scan_on":false}"#);
    assert!(tap.wants() == TapMask::NONE);
    let _ = std::fs::remove_dir_all(dir);
}
