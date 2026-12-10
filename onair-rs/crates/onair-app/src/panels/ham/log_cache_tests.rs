// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the log caches: the pages read the log once, not each frame.

use super::hub::{HamHub, new_hub};
use super::log_cache::{ContestCache, DupeCache, WorkedBefore};
use super::tests::render;
use super::*;

fn qso(call: &str, band: &str, contest: &str) -> LogQso {
    LogQso {
        call: call.into(),
        band: band.into(),
        mode: "FT8".into(),
        contest_id: contest.into(),
        ..LogQso::default()
    }
}

/// A hub with contest mode on and `log` published.
fn hub_with(log: &[LogQso]) -> HamHub {
    let mut h = HamHub::default();
    h.contest.on = true;
    h.publish(log, false);
    h
}

#[test]
fn dupes_are_read_once_until_the_log_changes() {
    let mut h = HamHub::default();
    h.contest.on = true;
    let id = h.contest.contest_id();
    h.publish(&[qso("W9XYZ", "20m", id)], false);
    let mut c = DupeCache::default();
    for _ in 0..100 {
        assert!(c.dupe(&h, "W9XYZ", "20m", "FT8"));
        assert!(!c.dupe(&h, "K1ABC", "20m", "FT8"));
    }
    assert_eq!(c.reads, 2, "one read per call");
    assert!(!c.dupe(&h, "W9XYZ", "40m", "FT8"), "another band");
    let log = h.log.to_vec();
    h.publish(&[log, vec![qso("K1ABC", "20m", id)]].concat(), false);
    assert!(c.dupe(&h, "K1ABC", "20m", "FT8"), "a new log is read again");
    assert!(!c.dupe(&h, "", "20m", "FT8"));
}

#[test]
fn worked_before_is_read_once_per_call_and_log() {
    let mut h = hub_with(&[qso("W9XYZ", "20m", ""), qso("W9XYZ/P", "40m", "")]);
    let mut w = WorkedBefore::default();
    for _ in 0..50 {
        assert_eq!(w.band(&h, "W9XYZ"), Some("40m"));
    }
    assert_eq!(w.reads, 1);
    assert_eq!(w.band(&h, "K1ABC"), None);
    assert_eq!(w.reads, 2);
    h.publish(&[qso("K1ABC", "15m", "")], false);
    assert_eq!(w.band(&h, "K1ABC"), Some("15m"));
    assert_eq!(w.reads, 3);
}

#[test]
fn the_contest_score_is_made_once_per_log() {
    let mut h = HamHub::default();
    let id = h.contest.contest_id();
    h.publish(&[qso("W9XYZ", "20m", id), qso("K1ABC", "20m", id)], false);
    let mut c = ContestCache::default();
    for _ in 0..20 {
        c.update(h.log_version, &h.contest, &h.log);
    }
    assert_eq!(c.reads, 1);
    assert_eq!(c.score.qsos, 2);
    assert_eq!(c.sheet.len(), 1);
    h.publish(&[], false);
    c.update(h.log_version, &h.contest, &h.log);
    assert_eq!((c.reads, c.score.qsos), (2, 0));
}

#[test]
fn the_pages_do_not_read_the_log_each_frame() {
    let hub = new_hub();
    {
        let mut h = hub.borrow_mut();
        let id = h.contest.contest_id();
        h.contest.on = true;
        h.publish(&[qso("W9XYZ", "20m", id)], false);
    }
    let mut c = contest::ContestPanel::new(hub.clone());
    render(&mut c, None);
    render(&mut c, None);
    assert_eq!(c.cache_reads(), 1);
    let mut p = operate::OperatePanel::new(hub.clone());
    p.select_for_test("W9XYZ");
    render(&mut p, None);
    render(&mut p, None);
    assert_eq!(p.worked_before_reads(), 1);
}
