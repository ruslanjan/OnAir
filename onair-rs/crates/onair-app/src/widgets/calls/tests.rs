// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::time::UNIX_EPOCH;

fn at(secs: u64, mut d: Decode) -> Decode {
    d.time = UNIX_EPOCH + Duration::from_secs(1_800_000_000 + secs);
    d
}

fn p25(summary: &str) -> Decode {
    Decode::new(ModeId("p25"), summary)
        .field("nac", "3D0")
        .field("kind", "group")
        .field("source", 2145)
        .field("destination", 141)
}

#[test]
fn a_p25_call_from_start_to_end() {
    let mut p = CallsPanel::default();
    p.push(&[at(
        0,
        p25("group call 2145 -> TG 141, encrypted").field("encrypted", "yes"),
    )]);
    assert_eq!(p.len(), 1);
    let c = p.calls().next().unwrap();
    assert!(c.active && c.encrypted && c.group);
    assert_eq!((c.name().as_str(), c.state()), ("P25 TG 141", "encrypted"));
    assert!(p.active_encrypted().is_some());
    p.push(&[at(
        6,
        p25("end of group call")
            .field("encrypted", "yes")
            .field("voice_frames", 315)
            .field("errors_pct", "2.7")
            .field("duration_s", "6.12"),
    )]);
    assert_eq!(p.len(), 1, "the end joins the call");
    let c = p.calls().next().unwrap();
    assert!(!c.active);
    assert_eq!(
        (c.events, c.errors_pct, c.duration_s),
        (2, Some(2.7), Some(6.12))
    );
    assert!(p.active_encrypted().is_none());
    // the next call to the same group is a new row
    p.push(&[at(20, p25("group call 2145 -> TG 141"))]);
    assert_eq!(p.len(), 2);
}

#[test]
fn slots_and_groups_stay_apart_and_silence_ends_a_call() {
    let mut p = CallsPanel::default();
    let dmr = |slot: u8, tg: u32| {
        Decode::new(ModeId("dmr"), "call")
            .field("slot", slot)
            .field("kind", "group")
            .field("source", 7)
            .field("destination", tg)
    };
    p.push(&[
        at(0, dmr(1, 9)),
        at(0, dmr(2, 9)),
        at(1, dmr(1, 10)),
        at(1, dmr(1, 9)),
    ]);
    assert_eq!(p.len(), 3);
    assert_eq!(p.calls().map(|c| c.events).collect::<Vec<_>>(), [2, 1, 1]);
    p.tick(UNIX_EPOCH + Duration::from_secs(1_800_000_000 + 3));
    assert!(p.calls().all(|c| c.active));
    p.tick(UNIX_EPOCH + Duration::from_secs(1_800_000_000 + 30));
    assert!(p.calls().all(|c| !c.active));
    // decodes that name nobody are not calls
    p.push(&[at(40, Decode::new(ModeId("dmr"), "idle").field("cc", 1))]);
    assert_eq!(p.len(), 3);
    // the end of a call whose IDs never came is one
    p.push(&[at(
        50,
        Decode::new(ModeId("p25"), "end of voice")
            .field("voice_frames", 18)
            .field("duration_s", "2.00"),
    )]);
    assert_eq!(p.len(), 4);
    let c = p.calls().last().unwrap();
    assert_eq!(c.name(), "P25 voice");
    assert_eq!(
        c.start,
        UNIX_EPOCH + Duration::from_secs(1_800_000_000 + 48),
        "the start is the end less the length"
    );
}

#[test]
fn filter_sort_keep_and_csv() {
    let mut p = CallsPanel::default();
    for i in 0..5u64 {
        p.push(&[at(
            i * 20,
            p25("call").field("duration_s", format!("{}", i + 1)),
        )]);
    }
    p.push(&[at(
        200,
        Decode::new(ModeId("dmr"), "x")
            .field("source", 1)
            .field("talkgroup", "a,b"),
    )]);
    assert_eq!(p.visible().len(), 6);
    assert_eq!(p.visible()[0], 6, "the active call is first");
    p.sort = Sort::Longest;
    assert_eq!(p.visible()[0], 5);
    p.search = "dmr tg".into();
    assert_eq!(p.visible(), [6]);
    p.search.clear();
    p.only_active = true;
    assert_eq!(p.visible(), [6]);
    p.only_active = false;
    p.find_mut(2).unwrap().keep = true;
    p.find_mut(2).unwrap().note = "say \"hi\"".into();
    p.only_kept = true;
    assert_eq!(p.visible(), [2]);
    let csv = p.csv();
    assert_eq!(csv.lines().count(), 2);
    assert!(
        csv.lines()
            .nth(1)
            .unwrap()
            .contains("P25 TG 141,2145,141,2.00,1,ended,,true,\"say \"\"hi\"\"\","),
        "{csv}"
    );
    p.only_kept = false;
    p.clear();
    assert_eq!(p.len(), 1, "Clear leaves the kept call");
}

#[test]
fn the_list_is_capped_but_kept_calls_stay() {
    let mut p = CallsPanel::default();
    p.push(&[at(0, p25("first").field("duration_s", "1"))]);
    p.find_mut(1).unwrap().keep = true;
    for i in 0..(MAX_CALLS as u64 + 50) {
        p.push(&[at(100 + i * 30, p25("call").field("duration_s", "1"))]);
    }
    assert_eq!(p.len(), MAX_CALLS);
    assert!(p.find(1).is_some());
    assert!(p.find(2).is_none());
}
