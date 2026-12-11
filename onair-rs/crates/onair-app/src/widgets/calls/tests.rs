// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::time::UNIX_EPOCH;

fn at(secs: u64, mut d: Decode) -> Decode {
    d.time = UNIX_EPOCH + Duration::from_secs(1_800_000_000 + secs);
    d
}

fn p25(summary: &str) -> Decode {
    Decode::new(ModeId("p25"), summary).field("nac", "3D0").field("kind", "group").field("source", 2145).field("destination", 141)
}

#[test]
fn a_p25_call_from_start_to_end() {
    let mut p = CallsPanel::default();
    p.push(&[at(0, p25("group call 2145 -> TG 141, encrypted").field("encrypted", "yes"))]);
    assert_eq!(p.len(), 1);
    let c = p.calls().next().unwrap();
    assert!(c.active && c.encrypted && c.group);
    assert_eq!((c.name().as_str(), c.state()), ("P25 TG 141", "encrypted"));
    assert!(p.active_encrypted().is_some());
    p.push(&[at(
        6,
        p25("end of group call").field("encrypted", "yes").field("voice_frames", 315).field("errors_pct", "2.7").field("duration_s", "6.12"),
    )]);
    assert_eq!(p.len(), 1, "the end joins the call");
    let c = p.calls().next().unwrap();
    assert!(!c.active);
    assert_eq!((c.events, c.errors_pct, c.duration_s), (2, Some(2.7), Some(6.12)));
    assert!(p.active_encrypted().is_none());
    // the next call to the same group is a new row
    p.push(&[at(20, p25("group call 2145 -> TG 141"))]);
    assert_eq!(p.len(), 2);
}

#[test]
fn slots_and_groups_stay_apart_and_silence_ends_a_call() {
    let mut p = CallsPanel::default();
    let dmr = |slot: u8, tg: u32| Decode::new(ModeId("dmr"), "call").field("slot", slot).field("kind", "group").field("source", 7).field("destination", tg);
    p.push(&[at(0, dmr(1, 9)), at(0, dmr(2, 9)), at(1, dmr(1, 10)), at(1, dmr(1, 9))]);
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
    p.push(&[at(50, Decode::new(ModeId("p25"), "end of voice").field("voice_frames", 18).field("duration_s", "2.00"))]);
    assert_eq!(p.len(), 4);
    let c = p.calls().last().unwrap();
    assert_eq!(c.name(), "P25 voice");
    assert_eq!(c.start, UNIX_EPOCH + Duration::from_secs(1_800_000_000 + 48), "the start is the end less the length");
}

#[test]
fn filter_sort_keep_and_csv() {
    let mut p = CallsPanel::default();
    for i in 0..5u64 {
        p.push(&[at(i * 20, p25("call").field("duration_s", format!("{}", i + 1)))]);
    }
    p.push(&[at(200, Decode::new(ModeId("dmr"), "x").field("source", 1).field("talkgroup", "a,b"))]);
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
    assert!(csv.lines().nth(1).unwrap().contains("P25 TG 141,2145,141,2.00,1,ended,,true,\"say \"\"hi\"\"\","), "{csv}");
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

fn tetra(summary: &str) -> Decode {
    Decode::new(ModeId("tetra"), summary)
}

#[test]
fn a_tetra_call_has_no_addresses_but_a_call_identifier() {
    let mut p = CallsPanel::default();
    // the decodes of the TETRA receiver: the set-up PDU, the voice of the timeslot, the release
    p.push(&[at(0, tetra("TETRA call 5323: set-up").field("call_id", 5323).field("event", "set-up").field("encrypted", "no"))]);
    assert_eq!(p.len(), 1);
    assert_eq!(p.calls().next().unwrap().name(), "TETRA call 5323");
    p.push(&[at(1, tetra("TETRA clear voice on timeslot 2").field("timeslot", 2).field("call_id", 5323))]);
    // the list ends a silent call itself; the end of the voice still belongs to it
    p.tick(UNIX_EPOCH + Duration::from_secs(1_800_000_000 + 20));
    assert!(!p.calls().next().unwrap().active);
    p.push(&[at(31, tetra("TETRA end of voice").field("timeslot", 2).field("duration_s", "30.10").field("voice_frames", 501).field("call_id", 5323))]);
    assert_eq!(p.len(), 1, "one call, not one per decode");
    let c = p.calls().next().unwrap();
    assert_eq!((c.slot.as_str(), c.events, c.duration_s, c.active), ("2", 3, Some(30.1), false));
    // the release after the voice is not a call of its own; the next talk spurt is
    let release = || tetra("TETRA call 5323: release").field("call_id", 5323).field("event", "release").field("released", "yes");
    p.push(&[at(32, release())]);
    assert_eq!(p.len(), 1);
    p.push(&[at(40, tetra("TETRA clear voice on timeslot 2").field("timeslot", 2).field("call_id", 5323))]);
    assert_eq!(p.len(), 2);
    p.push(&[at(43, release())]);
    let c = p.calls().last().unwrap();
    assert_eq!((c.active, c.duration_s, c.events), (false, Some(3.0), 2));
    // voice whose set-up PDU was not heard, and an encrypted call on another carrier
    p.push(&[at(50, tetra("TETRA clear voice on timeslot 3").field("timeslot", 3))]);
    p.push(&[at(53, tetra("TETRA end of voice").field("timeslot", 3).field("duration_s", "3.00").field("voice_frames", 50))]);
    p.push(&[at(54, tetra("TETRA call 77: set-up").field("call_id", 77).field("encrypted", "yes"))]);
    assert_eq!(p.len(), 4);
    let names: Vec<_> = p.calls().skip(2).map(|c| (c.name(), c.state())).collect();
    assert_eq!(names, [("TETRA voice".to_owned(), "ended"), ("TETRA call 77".to_owned(), "encrypted")]);
    p.search = "5323".into();
    assert_eq!(p.visible().len(), 2);
}

#[test]
fn the_names_the_other_voice_modes_give_the_two_ends() {
    let one = |d: Decode| {
        let mut p = CallsPanel::default();
        p.push(&[at(0, d)]);
        assert_eq!(p.len(), 1);
        let c = p.calls().next().unwrap();
        (c.from.clone(), c.to.clone(), c.group)
    };
    let d = |mode: &'static str| Decode::new(ModeId(mode), "call").field("duration_s", "2.0");
    let got = |from: &str, to: &str, group: bool| (from.to_owned(), to.to_owned(), group);
    // `group` is a flag here, not the group
    assert_eq!(one(d("motorola_type_ii").field("group", true).field("tg", 1616).field("src", 12)), got("12", "1616", true));
    assert_eq!(one(d("edacs_trunking").field("group", false).field("gid", 301).field("lid", 77)), got("77", "301", false));
    assert_eq!(one(d("edacs_trunking").field("group", true).field("gid", 301).field("lid", -1)), got("", "301", true));
    assert_eq!(one(d("tetra_dmo").field("src", 5).field("dest", 9).field("group", true)), got("5", "9", true));
    assert_eq!(one(d("p25_phase_2").field("src", 5).field("dst", 9).field("group", false)), got("5", "9", false));
    assert_eq!(one(d("nxdn").field("src", 5).field("dst", 9).field("call_type", "group")), got("5", "9", true));
    // and here it is the group
    assert_eq!(one(d("tetrapol").field("group", 4021).field("talker", 88)), got("88", "4021", true));
    assert_eq!(one(d("dstar").field("my", "SP5ABC").field("ur", "CQCQCQ")), got("SP5ABC", "CQCQCQ", false));
    assert_eq!(one(d("mpt1327_trunking").field("caller", "20/301").field("called", "20/400")), got("20/301", "20/400", false));
}
