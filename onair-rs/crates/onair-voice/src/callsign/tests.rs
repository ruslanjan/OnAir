// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn keys(t: &str) -> Vec<String> {
    find_callsigns(t).into_iter().map(|h| h.key).collect()
}

#[test]
fn flights() {
    // "level" is also the telephony name of an airline (as in the C++ table)
    assert_eq!(
        keys("Lufthansa one two three alpha, climb flight level 340")[0],
        "DLH123A"
    );
    assert_eq!(keys("Speedbird 4 7 2 contact London"), ["BAW472"]);
    assert_eq!(keys("wizz air twenty three zero five"), ["WZZ2305"]);
    assert_eq!(keys("ryanair zero zero seven"), ["RYR7"]);
    assert_eq!(keys("DLH123 and DLH 045 and abc12"), ["DLH123", "DLH45"]);
    assert_eq!(keys("easy niner tree x ray"), ["EZY93X"]);
}

#[test]
fn registrations() {
    assert_eq!(
        keys("november one two three alpha bravo cleared to land"),
        ["N123AB"]
    );
    assert_eq!(keys("traffic N123AB ahead"), ["N123AB"]);
    assert_eq!(keys("hotel bravo alpha lima charlie good day"), ["HBALC"]);
    assert!(keys("the a b c d e").is_empty());
}

#[test]
fn speakers_and_table() {
    let h = find_callsigns("Lufthansa one two three descend flight level one two zero");
    assert_eq!(guess_speaker(&h), "ATC");
    assert_eq!(h[0].spoken, "Lufthansa one two three");
    let h = find_callsigns("descend flight level one two zero Lufthansa one two three");
    assert_eq!(guess_speaker(&h), "Aircraft");
    assert_eq!(telephony_to_icao("speedbird"), Some("BAW"));
    assert_eq!(telephony_to_icao("nobody"), None);
    assert!(telephony_count() > 150);
    assert!(find_callsigns("").is_empty());
    let _ = find_callsigns("ünïcode ✓ twenty");
}
