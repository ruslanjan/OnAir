// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Hunt tab model (as C++ tests/scan/test_scan_hunt_vm.cpp).

use super::*;

#[test]
fn found_book_filters_and_sorts() {
    let mut b = FoundBook::default();
    b.seen(446.00625e6, "", "", 1.0);
    b.seen(446.0070e6, "nfm", "voice", 5.0); // the same row, now proven
    b.seen(156.8e6, "", "", 3.0);
    b.seen(156.8e6, "", "", 4.0);
    b.seen(162.0e6, "ais", "AIS msg 1", 2.0);
    assert_eq!(b.rows().len(), 3);
    let r = b.find(446.006e6).unwrap();
    assert!(r.proven && r.hits == 2 && r.proof == "voice");
    b.find_mut(162.0e6).unwrap().locked = true;
    let v = b.rows();
    assert_eq!(count(v, Filter::All), 3);
    assert_eq!(count(v, Filter::Proven), 1);
    assert_eq!(count(v, Filter::Unknown), 1);
    assert_eq!(count(v, Filter::LockedOut), 1);
    let freqs = |ix: Vec<usize>| ix.into_iter().map(|i| v[i].freq_hz).collect::<Vec<_>>();
    assert_eq!(freqs(visible(v, Filter::All, Sort::LastHeard)), vec![446.00625e6, 156.8e6, 162.0e6]);
    assert_eq!(freqs(visible(v, Filter::All, Sort::Frequency)), vec![156.8e6, 162.0e6, 446.00625e6]);
    assert_eq!(freqs(visible(v, Filter::All, Sort::Hits)), vec![156.8e6, 446.00625e6, 162.0e6]);
    b.find_mut(162.0e6).unwrap().star = true;
    let v = b.rows();
    assert_eq!(v[visible(v, Filter::All, Sort::Frequency)[0]].freq_hz, 162.0e6, "stars first");
    assert_eq!(visible(v, Filter::Proven, Sort::Hits).len(), 1);
}

#[test]
fn the_book_keeps_at_most_max_rows() {
    let mut b = FoundBook::default();
    b.seen(1e6, "", "", 0.0).star = true;
    for i in 1..=MAX_ROWS {
        b.seen(1e6 + i as f64 * 10e3, "", "", i as f64);
    }
    assert_eq!(b.rows().len(), MAX_ROWS);
    assert!(b.find(1e6).is_some(), "a starred row stays");
    assert!(b.find(1e6 + 10e3).is_none(), "the oldest goes");
}

#[test]
fn texts_and_ranges() {
    assert_eq!(last_text(0.5), "now");
    assert_eq!(last_text(f64::NAN), "now");
    assert_eq!(last_text(12.9), "12 s");
    assert_eq!(last_text(61.0), "1 min");
    assert_eq!(last_text(7300.0), "2 h");
    assert_eq!(parse_range("118-137"), Some((118e6, 137e6)));
    assert_eq!(parse_range(" 137 - 118 "), None);
    let (lo, hi) = parse_range("121.5").unwrap();
    assert!((hi - lo - 25e3).abs() < 1e-3);
    assert_eq!(parse_range("abc"), None);
    assert_eq!(range_text(118e6, 136.975e6), "118 - 136.975 MHz");
    let it = range_items(&[(446e6, 446.2e6)], "nfm", 12_500.0);
    assert_eq!(it[0].mode, "nfm");
    assert!(it[0].is_range());
    assert_eq!(range_items(&[(1e6, 2e6)], SWEEP_ONLY, 1e3)[0].mode, "");
    assert_eq!(look_for_label("dmr"), "DMR");
    assert_eq!(look_for_label("??"), "Any signal");
}

#[test]
fn catch_card_states() {
    let c = catch_card(false, true, false, false, 0.0, 0.0, 2.0);
    assert_eq!(c.kind, CatchKind::Idle);
    let c = catch_card(true, false, false, false, 0.0, 0.0, 2.0);
    assert_eq!((c.kind, c.show_signal), (CatchKind::Scanning, false));
    let c = catch_card(true, true, false, false, 0.0, 0.0, 2.0);
    assert_eq!((c.kind, c.ring), (CatchKind::Caught, 1.0));
    let c = catch_card(true, true, true, false, 10.0, 11.0, 2.0);
    assert_eq!(c.kind, CatchKind::Holding);
    assert!((c.ring - 0.5).abs() < 1e-9 && (c.hang_left_s - 1.0).abs() < 1e-9);
    let c = catch_card(true, false, false, true, 10.0, 0.0, 2.0);
    assert_eq!((c.word, c.ring), ("Holding", 1.0));
}
