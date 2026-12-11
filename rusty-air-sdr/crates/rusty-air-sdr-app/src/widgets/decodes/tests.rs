// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the decode list.

use super::*;
use rusty_air_sdr_core::ModeId;
use std::time::{Duration, UNIX_EPOCH};

fn dec(mode: ModeId, s: &str) -> Decode {
    let mut d = Decode::new(mode, s).field("mmsi", 244_123_456);
    d.time = UNIX_EPOCH + Duration::from_secs(1_796_652_187);
    d
}

#[test]
fn ring_drops_oldest() {
    let mut log = DecodeLog::new(3);
    for i in 0..5 {
        log.push(dec(ModeId("ais"), &format!("ship {i}")));
    }
    assert_eq!(log.len(), 3);
    assert_eq!(log.dropped, 2);
    assert_eq!(log.row(0).unwrap().decode.summary, "ship 2");
    assert_eq!(log.row(2).unwrap().decode.summary, "ship 4");
    assert_eq!(log.find(3).unwrap().decode.summary, "ship 2");
    assert!(log.find(1).is_none());
    log.clear();
    assert!(log.is_empty());
}

#[test]
fn cap_can_change() {
    let mut log = DecodeLog::new(MAX_ROWS);
    log.extend((0..5003).map(|i| dec(ModeId("adsb"), &i.to_string())));
    assert_eq!(log.len(), 5003, "the default keeps more than 5000 rows");
    assert_eq!(log.dropped, 0);
    log.set_cap(5000);
    assert_eq!((log.len(), log.dropped), (5000, 3));
    assert_eq!(log.row(0).unwrap().decode.summary, "3");
    assert_eq!(log.find(4).unwrap().decode.summary, "3");
    log.set_cap(1_000_000);
    log.push(dec(ModeId("adsb"), "next"));
    assert_eq!(log.len(), 5001);
}

#[test]
fn matches_follow_new_and_dropped_rows() {
    let mut p = DecodePanel::default();
    p.log.set_cap(4);
    p.filter = "klm".into();
    for i in 0..3 {
        p.log.push(dec(ModeId("adsb"), &format!("KLM{i}")));
        p.log.push(dec(ModeId("adsb"), &format!("SAS{i}")));
    }
    // the 4 rows left: KLM1 SAS1 KLM2 SAS2
    let shown = |p: &mut DecodePanel| -> Vec<String> {
        let ids: Vec<u64> = p.visible().iter().copied().collect();
        ids.iter().map(|&id| p.log.find(id).unwrap().decode.summary.clone()).collect()
    };
    assert_eq!(shown(&mut p), ["KLM1", "KLM2"]);
    p.log.push(dec(ModeId("adsb"), "KLM3"));
    p.log.push(dec(ModeId("adsb"), "x"));
    assert_eq!(shown(&mut p), ["KLM2", "KLM3"]);
    p.filter = "sas".into();
    assert_eq!(shown(&mut p), ["SAS2"]);
    p.clear();
    assert!(shown(&mut p).is_empty());
    p.log.push(dec(ModeId("adsb"), "SAS9"));
    assert_eq!(shown(&mut p), ["SAS9"]);
}

#[test]
fn filter() {
    let mut log = DecodeLog::new(10);
    log.push(dec(ModeId("ais"), "MMSI 244123456 TITANIC"));
    log.push(dec(ModeId("adsb"), "KLM123 FL350"));
    log.push(dec(ModeId("pocsag"), "Hello pager"));
    assert_eq!(log.filtered(""), vec![0, 1, 2]);
    assert_eq!(log.filtered("klm"), vec![1]);
    assert_eq!(log.filtered("ADS-B fl350"), vec![1]);
    assert_eq!(log.filtered("ais titanic"), vec![0]);
    assert_eq!(log.filtered("mmsi=244"), vec![0, 1, 2]);
    assert!(log.filtered("nothing").is_empty());
    assert!(matches("abc", &[]));
}

#[test]
fn json_lines() {
    let d = dec(ModeId("ais"), "ship \"A\"").at(54.5, 25.25);
    let mut out = Vec::new();
    let n = write_json_lines(&mut out, [&d, &dec(ModeId("nfm"), "x")]).unwrap();
    assert_eq!(n, 2);
    let text = String::from_utf8(out).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.len(), 2);
    let v: Value = serde_json::from_str(lines[0]).unwrap();
    assert_eq!(v["mode"], "AIS");
    assert_eq!(v["summary"], "ship \"A\"");
    assert_eq!(v["time"], "2026-12-07T14:03:07.000Z");
    assert_eq!(v["fields"]["mmsi"], "244123456");
    assert_eq!(v["position"]["lat"], 54.5);
    let v2: Value = serde_json::from_str(lines[1]).unwrap();
    assert!(v2.get("position").is_none());
}
