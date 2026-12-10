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
