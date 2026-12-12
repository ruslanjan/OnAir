// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the trunking follower window: grants become second mode
//! commands, Off undoes them, the window draws.

use super::tests::{draw, temp_dir, with_snap};
use super::trunking::TrunkingPanel;
use crate::panels::Panel;
use rusty_air_sdr_core::{Decode, ModeId, Station};
use rusty_air_sdr_engine::{Command, Snapshot};

#[test]
fn follows_a_grant_and_stops_at_off() {
    let dir = temp_dir("trunking");
    let mut p = TrunkingPanel::new(dir.clone());
    p.load("not json");
    p.load(r#"{"on": true}"#);
    assert!(p.s.on);
    let snap = Snapshot { running: true, center: 851.5e6, sample_rate: 2.4e6, ..Default::default() };
    let g = Decode::new(ModeId("p25"), "grant").field("type", "grant").field("tg", "101").field("freq_hz", "851012500");
    let (_, r) = with_snap(&snap, &[g], &Station::default(), 851.5e6, |cx| p.step(cx, 1.0));
    assert!(matches!(r.commands.as_slice(), [Command::SetSecondMode(Some(s))] if s.freq == 851_012_500.0), "{:?}", r.commands);
    assert_eq!(p.f.pool.now_talking().len(), 1);
    // A channel plan from CSV is kept as its export.
    let m = p.take_csv("chan,5,460.125\n", false);
    assert!(m.starts_with("1 rows read"), "{m}");
    assert_eq!(p.f.pool.plan.channel_count(), 1);
    assert!(!p.s.plan_csv.is_empty());
    draw(&mut p, &Station::default());
    // Off: the call ends and the second mode goes off.
    p.s.on = false;
    let (_, r) = with_snap(&snap, &[], &Station::default(), 851.5e6, |cx| p.step(cx, 2.0));
    assert!(matches!(r.commands.as_slice(), [Command::SetSecondMode(None)]), "{:?}", r.commands);
    assert!(!p.active);
    let csv = std::fs::read_to_string(p.export_log().unwrap()).unwrap();
    assert!(csv.lines().nth(1).unwrap().contains(",101,"), "{csv}");
    // The saved text gives the same plan back.
    let saved = p.save().unwrap();
    let mut q = TrunkingPanel::new(dir);
    q.load(&saved);
    assert_eq!(q.f.pool.plan.channel_count(), 1);
}

/// One frame of the panel with a radio as the source (it can retune).
fn radio_frame(p: &mut TrunkingPanel, snap: &Snapshot, decodes: &[Decode], center: f64, now: f64) -> crate::panels::Requests {
    let mut r = crate::panels::Requests::default();
    let src = rusty_air_sdr_core::SourceKind::RtlUsb { index: 0 };
    let station = Station::default();
    let mut cx = crate::panels::PanelCtx {
        snapshot: snap,
        new_decodes: decodes,
        new_text: &[],
        mode: ModeId("dmr"),
        center,
        offset: 0.0,
        station: &station,
        identify: None,
        identify_all: None,
        whole_span: false,
        follow_calls: false,
        muted: false,
        source: Some(&src),
        new_memories: &[],
        requests: &mut r,
    };
    p.step(&mut cx, now);
    r
}

#[test]
fn retunes_through_the_top_bar_for_a_call_outside_and_back() {
    let mut p = TrunkingPanel::new(temp_dir("trunking-retune"));
    p.load(r#"{"on": true, "cfg": {"leave_control": true}}"#);
    assert!(p.s.cfg.leave_control && p.f.pool.config().leave_control);
    let home = 425.0e6;
    let snap = Snapshot { running: true, center: home, sample_rate: 2.4e6, ..Default::default() };
    radio_frame(&mut p, &snap, &[], home, 0.0);
    let g = Decode::new(ModeId("dmr"), "grant").field("type", "grant").field("tg", "90").field("freq_hz", "428000000");
    let r = radio_frame(&mut p, &snap, &[g], home, 1.0);
    // The capture moves through the top bar (centre request), never as a raw command.
    assert_eq!(r.center, Some(428.0e6));
    assert!(matches!(r.commands.as_slice(), [Command::SetSecondMode(Some(s))] if s.freq == 428.0e6), "{:?}", r.commands);
    draw(&mut p, &Station::default());
    // Off while on the call: the capture goes back to the control channel.
    p.s.on = false;
    let away = Snapshot { center: 428.0e6, ..snap.clone() };
    let r = radio_frame(&mut p, &away, &[], 428.0e6, 2.0);
    assert_eq!(r.center, Some(home));
    assert!(matches!(r.commands.as_slice(), [Command::SetSecondMode(None)]), "{:?}", r.commands);
    // A recording (the helper's source is none) never retunes.
    let mut q = TrunkingPanel::new(temp_dir("trunking-file"));
    q.load(r#"{"on": true, "cfg": {"leave_control": true}}"#);
    let g = Decode::new(ModeId("dmr"), "grant").field("type", "grant").field("tg", "90").field("freq_hz", "428000000");
    with_snap(&snap, &[], &Station::default(), home, |cx| q.step(cx, 0.0));
    let (_, r) = with_snap(&snap, &[g], &Station::default(), home, |cx| q.step(cx, 1.0));
    assert!(r.center.is_none() && r.commands.is_empty(), "{:?}", r.commands);
}

/// Follow calls above the spectrum runs the follower on a DMR control channel without its own switch, and retunes
/// for a call outside the capture; the channel is learnt from a call heard on the control carrier.
#[test]
fn follow_calls_above_the_spectrum_follows_grants_and_retunes() {
    let mut p = TrunkingPanel::new(temp_dir("trunking-top"));
    assert!(!p.s.on && !p.s.cfg.leave_control);
    let home = 425.0e6;
    let snap = Snapshot { running: true, center: home, sample_rate: 2.4e6, ..Default::default() };
    let frame = |p: &mut TrunkingPanel, decodes: &[Decode], now: f64, top: bool| {
        let mut r = crate::panels::Requests::default();
        let src = rusty_air_sdr_core::SourceKind::RtlUsb { index: 0 };
        let station = Station::default();
        let mut cx = crate::panels::PanelCtx {
            snapshot: &snap,
            new_decodes: decodes,
            new_text: &[],
            mode: ModeId("dmr"),
            center: home,
            offset: 0.0,
            station: &station,
            identify: None,
            identify_all: None,
            whole_span: top,
            follow_calls: top,
            source: Some(&src),
            new_memories: &[],
            muted: false,
            requests: &mut r,
        };
        p.step(&mut cx, now);
        r
    };
    let grant = |ch: u32, tg: u32| {
        Decode::new(ModeId("dmr"), "grant")
            .field("slot", 1)
            .field("opcode", "0x31")
            .field("source", 7)
            .field("destination", tg)
            .field("type", "grant")
            .field("kind", "group")
            .field("channel", ch)
            .field("channel_slot", 1)
    };
    // off: nothing
    frame(&mut p, &[grant(10, 1)], 0.0, false);
    assert!(!p.active);
    // on above the spectrum: a grant for an unknown channel waits; its voice on a whole-span carrier teaches it
    frame(&mut p, &[], 0.5, true);
    assert!(p.active && p.f.pool.config().leave_control && !p.s.cfg.leave_control);
    frame(&mut p, &[grant(10, 1)], 1.0, true);
    let voice = Decode::new(ModeId("dmr"), "group call")
        .field("slot", 1)
        .field("kind", "group")
        .field("source", 7)
        .field("destination", 1)
        .field("wide_freq_hz", "425500000");
    frame(&mut p, &[voice], 1.5, true);
    assert_eq!(p.f.learner.freq(10).map(|x| x.0), Some(425.5e6));
    // a second channel known gives the line: channel 410 is 5 MHz up (12.5 kHz raster), outside the capture: retune
    let ann = Decode::new(ModeId("dmr"), "channel")
        .field("type", "channel_freq")
        .field("kind", "control")
        .field("channel", 20)
        .field("freq_hz", "425625000");
    frame(&mut p, &[ann], 2.0, true);
    let r = frame(&mut p, &[grant(410, 2)], 20.0, true);
    assert_eq!(r.center, Some(430.5e6), "{:?}", r.commands);
    draw(&mut p, &Station::default());
    // grants of a channel with no frequency are listed as waiting
    frame(&mut p, &[grant(4000, 1)], 21.0, true);
    assert_eq!(p.f.waiting.get(&4000), Some(&1));
}

/// The main receiver belongs on the control channel: when it is elsewhere in the capture (another follower moved
/// it) and a whole-span receiver hears the control channel's aloha, it is tuned back there.
#[test]
fn follow_calls_puts_the_main_receiver_back_on_the_control_channel() {
    let mut p = TrunkingPanel::new(temp_dir("trunking-home"));
    let centre = 425.013e6;
    let snap = Snapshot { running: true, center: centre, sample_rate: 2.4e6, ..Default::default() };
    let frame = |p: &mut TrunkingPanel, decodes: &[Decode], offset: f64, now: f64| {
        let mut r = crate::panels::Requests::default();
        let station = Station::default();
        let mut cx = crate::panels::PanelCtx {
            snapshot: &snap,
            new_decodes: decodes,
            new_text: &[],
            mode: ModeId("dmr"),
            center: centre,
            offset,
            station: &station,
            identify: None,
            identify_all: None,
            whole_span: true,
            follow_calls: true,
            source: None,
            new_memories: &[],
            muted: false,
            requests: &mut r,
        };
        p.step(&mut cx, now);
        r
    };
    let aloha = Decode::new(ModeId("dmr"), "aloha")
        .field("slot", 1)
        .field("opcode", "0x19")
        .field("fid", "0")
        .field("kind", "control")
        .field("wide_freq_hz", "425975500");
    // the main receiver sits on another network's carrier 1.7 MHz away from the control channel
    let r = frame(&mut p, &[aloha], -713_000.0, 1.0);
    assert_eq!(r.offset, Some(425.9755e6 - centre));
    assert_eq!(p.f.pool.control_channel_hz(), 425.9755e6);
    // on it: no tune; the main receiver's own aloha (no whole-span field) keeps it
    let own = Decode::new(ModeId("dmr"), "aloha").field("slot", 1).field("opcode", "0x19").field("fid", "0");
    let r = frame(&mut p, &[own], 962_500.0, 2.0);
    assert_eq!(r.offset, None);
    // nothing heard for longer than 30 s: the follower takes the tuned frequency again
    let r = frame(&mut p, &[], -713_000.0, 40.0);
    assert_eq!(r.offset, None);
}
