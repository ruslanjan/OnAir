// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the insight analysers.

use super::*;
use rusty_air_sdr_core::{Decode, ModeId};

#[test]
fn geo_helpers() {
    let (lat, lon) = grid_to_lat_lon("KO24").unwrap();
    assert!((lat - 54.5).abs() < 1e-9 && (lon - 25.0).abs() < 1e-9);
    assert!(grid_to_lat_lon("RR73").is_none());
    assert!(grid_to_lat_lon("ZZ99").is_none());
    assert!(grid_to_lat_lon("KO24pq").is_some());
    assert!((distance_km(0.0, 0.0, 0.0, 1.0) - 111.19).abs() < 0.1);
    assert!((bearing_deg(0.0, 0.0, 0.0, 1.0) - 90.0).abs() < 1e-6);
    assert_eq!(compass8(44.0), "NE");
    assert_eq!(compass8(350.0), "N");
    assert_eq!(dur_text(30.0), "30 s");
    assert_eq!(dur_text(900.0), "15 min");
    assert_eq!(dur_text(9000.0), "2.5 h");
}

#[test]
fn calls_and_reports() {
    assert!(valid_call("LY1ABC"));
    assert!(valid_call("dl1xyz/p"));
    assert!(valid_call("DL/LY1ABC"));
    assert!(!valid_call("CQ"));
    assert!(!valid_call("12345"));
    assert!(!valid_call("LY1ABCDE"));
    assert_eq!(parse_report("-12"), Some((-12, false)));
    assert_eq!(parse_report("R+05"), Some((5, true)));
    assert_eq!(parse_report("RR73"), None);
    assert_eq!(
        words("<LY1ABC/P> dl1xyz -12"),
        vec!["LY1ABC/P", "DL1XYZ", "-12"]
    );
}

#[test]
fn who_hears_me_and_heard_me_finding() {
    let mut h = Hub::default();
    h.set_station("LY1ABC", "KO24", None);
    h.on_ftx(10.0, "20m", "CQ DL1XYZ JO62", -5.0);
    h.on_ftx(25.0, "20m", "LY1ABC DL1XYZ -12", -8.0);
    let f = h.take();
    assert_eq!(f.len(), 1);
    assert_eq!(f[0].kind, "heard_me");
    assert!(
        f[0].text.starts_with("DL1XYZ hears you on 20m: -12 dB"),
        "{}",
        f[0].text
    );
    assert!(f[0].position.is_some());
    let r = &h.hears.list()[0];
    assert_eq!(r.balance(), Some(-4));
    assert!(r.distance_km.unwrap() > 500.0);
    // the second time is no news
    h.on_ftx(40.0, "20m", "LY1ABC DL1XYZ R-10", -8.0);
    assert!(h.take().is_empty());
    assert_eq!(h.hears.best_per_band().len(), 1);
}

#[test]
fn antenna_pattern_finds_the_best_sector() {
    let mut p = AntennaPattern::default();
    for i in 0..200 {
        let brg = f64::from(i % 12) * 30.0 + 5.0;
        let km = 500.0 + f64::from(i) * 20.0;
        let snr = -10.0 - 5.0 * km.log10() as f32 + if brg < 30.0 { 8.0 } else { 0.0 };
        p.add(brg, km, snr);
    }
    p.add(0.0, 10.0, 0.0); // ground wave: ignored
    assert_eq!(p.len(), 200);
    assert_eq!(p.best_sector(5), Some(0));
    assert!(p.sectors(5)[0].mean_db > 5.0);
}

#[test]
fn busted_calls() {
    let mut b = BustedCalls::default();
    for _ in 0..5 {
        b.add("LY1ABC");
    }
    let v = b.check("LY1ABD", false, 3);
    assert!(v.busted && v.likely == "LY1ABC", "{v:?}");
    assert!(b.check("XX", false, 3).busted);
    assert!(!b.check("DL1XYZ", false, 3).busted);
    // E (.) and I (..) differ by one Morse element
    for _ in 0..5 {
        b.add("DL1EE");
    }
    let v = b.check("DL1EI", true, 3);
    assert!(v.busted);
}

#[test]
fn aprs_paths_floods_beacons_digis() {
    assert_eq!(path_problem("WIDE7-7", 2), "WIDE7-7 (more than 2 hops)");
    assert_eq!(path_problem("RELAY,WIDE2-1", 2), "RELAY (obsolete)");
    assert_eq!(path_problem("WIDE1-1,WIDE2-1", 2), "");
    assert_eq!(used_digis("LY2X,LY3Y*,WIDE2-1"), vec!["LY2X", "LY3Y"]);
    assert!(used_digis("WIDE2-2").is_empty());

    let mut a = AprsHealth::default();
    let mut out = Vec::new();
    a.add(0.0, "ly1abc", "WIDE5-5", "x", None, &mut out);
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].kind, "aprs_path");
    out.clear();
    for (i, d) in ["D1", "D2", "D3", "D4", "D5"].iter().enumerate() {
        a.add(
            100.0 + i as f64,
            "LY2B",
            &format!("{d}*"),
            "same",
            None,
            &mut out,
        );
    }
    assert!(out.iter().any(|i| i.kind == "aprs_flood"), "{out:?}");
    out.clear();
    // a fixed station that beacons each minute
    for i in 0..8 {
        a.add(
            1000.0 + f64::from(i) * 60.0,
            "LY3C",
            "D9*",
            &format!("p{i}"),
            Some((54.0, 25.0)),
            &mut out,
        );
    }
    assert!(out.iter().any(|i| i.kind == "aprs_overbeacon"), "{out:?}");
    assert!(
        a.stations()
            .iter()
            .any(|s| s.call == "LY3C" && s.over_beacon)
    );
    // D9 relayed 8 times at 60 s, then silent
    out.clear();
    for i in 0..4 {
        a.add(
            2000.0 + f64::from(i) * 60.0,
            "LY4D",
            "D9*",
            &format!("q{i}"),
            None,
            &mut out,
        );
    }
    a.tick(2300.0 + 3600.0, &mut out);
    assert!(out.iter().any(|i| i.kind == "aprs_digi_silent"), "{out:?}");
    assert!(a.digis(5900.0).iter().any(|d| d.call == "D9" && d.silent));
}

#[test]
fn pager_automatic_burst_silent() {
    let mut p = PagerPatterns::default();
    let mut out = Vec::new();
    for i in 0..8 {
        p.add(
            1000.0 + f64::from(i) * 900.0,
            "POCSAG 1",
            "ch",
            &format!("TEST {i:02}:00 OK"),
            &mut out,
        );
    }
    assert!(out.iter().any(|i| i.kind == "pager_auto"), "{out:?}");
    assert!(p.automatic("POCSAG 1"));
    assert!((p.info("POCSAG 1").interval_sec - 900.0).abs() < 1.0);
    out.clear();
    let t0 = 1000.0 + 8.0 * 900.0 + 5000.0;
    for i in 0..6 {
        p.add(
            t0 + f64::from(i) * 30.0,
            "POCSAG 2",
            "ch",
            &format!("FIRE {i} STREET"),
            &mut out,
        );
    }
    assert!(out.iter().any(|i| i.kind == "pager_burst"), "{out:?}");
    out.clear();
    for i in 0..30 {
        p.add(
            t0 + 1000.0 + f64::from(i) * 10.0,
            "POCSAG 3",
            "ch2",
            "x",
            &mut out,
        );
    }
    p.tick(t0 + 1000.0 + 300.0 + 4000.0, &mut out);
    assert!(
        out.iter()
            .any(|i| i.kind == "pager_silent" && i.key == "ch2"),
        "{out:?}"
    );
}

#[test]
fn schedule_watch_says_overdue() {
    let mut s = ScheduleWatch::default();
    let day = 86400.0;
    let mut out = Vec::new();
    // a chart at 10:30 UTC for 4 days, the receiver on the frequency all day
    for d in 0..4 {
        let base = f64::from(d) * day;
        for m in 600..630 {
            s.tick(base + f64::from(m) * 60.0, &[10_100_800.0], &mut out);
        }
        s.decoded(base + 630.0 * 60.0, "WEFAX DWD", 10_100_800.0);
        for m in 631..700 {
            s.tick(base + f64::from(m) * 60.0, &[10_100_800.0], &mut out);
        }
    }
    assert!(out.is_empty());
    // the fifth day: no decode
    let base = 4.0 * day;
    for m in 600..700 {
        s.tick(base + f64::from(m) * 60.0, &[10_100_800.0], &mut out);
    }
    assert_eq!(out.len(), 1, "{out:?}");
    assert!(
        out[0].text.contains("overdue (usually at 10:30 UTC"),
        "{}",
        out[0].text
    );
    assert_eq!(s.all().len(), 1);
}

#[test]
fn talkgroups_heatmap_and_changes() {
    assert_eq!(talkgroup_of("TG 1234/slot1"), "TG 1234");
    assert_eq!(talkgroup_of("private 55"), "");
    assert_eq!(week_hour(0.0, 0), 3 * 24); // Thursday 00:00
    let mut h = TalkgroupHeatmap::default();
    let week = 7.0 * 86400.0;
    for w in 0..4 {
        h.add_call(
            10.0 * week + f64::from(w) * week + 3600.0 * 9.0,
            300.0,
            "DMR TG 1",
            None,
        );
    }
    assert!(h.expected("DMR TG 1", 13.0 * week + 3600.0 * 9.5).unwrap() > 100.0);
    assert!(h.next_busy("DMR TG 1", 14.0 * week).is_some());
    let saved = h.save();
    let mut h2 = TalkgroupHeatmap::default();
    h2.load(&saved);
    h2.load("garbage\nT x|999|1\nE 5 nan\n");
    assert_eq!(h2.talkgroups(), vec!["DMR TG 1".to_string()]);
    assert_eq!(h2.grid("DMR TG 1"), h.grid("DMR TG 1"));

    let mut c = TalkgroupChanges::default();
    let mut out = Vec::new();
    for i in 0..4 {
        c.add_call(f64::from(i), "TG 9", false, false, &mut out);
    }
    c.add_call(10.0, "TG 9", true, false, &mut out);
    c.add_call(20.0, "TG 9", true, true, &mut out);
    c.add_call(30.0, "TG 9", true, true, &mut out);
    c.add_call(30.0 + 8.0 * 86400.0, "TG 9", true, false, &mut out);
    let kinds: Vec<_> = out.iter().map(|i| i.kind.as_str()).collect();
    assert_eq!(kinds, vec!["tg_encrypted", "tg_emergency", "tg_awake"]);
}

#[test]
fn erlang_and_trunk_load() {
    assert!((erlang_b(1, 1.0) - 0.5).abs() < 1e-9);
    assert_eq!(erlang_b(0, 1.0), 1.0);
    let a = offered_from_carried(5, 3.0);
    assert!((a * (1.0 - erlang_b(5, a)) - 3.0).abs() < 1e-6);
    let mut t = TrunkLoad::default();
    // two channels busy all hour
    for c in 0..2 {
        t.add_call(3600.0, 7200.0, &format!("ch{c}"));
    }
    let r = t.hour(3600.0);
    assert_eq!(r.peak_concurrent, 2);
    assert!((r.carried_erl - 2.0).abs() < 1e-9);
    let mut out = Vec::new();
    t.tick(4.0 * 3600.0, "DMR", &mut out);
    assert!(out.iter().any(|i| i.kind == "trunk_load"), "{out:?}");
    assert!(!t.hours().is_empty());
}

#[test]
fn hub_reads_decodes() {
    let mut h = Hub::default();
    let aprs = Decode::new(ModeId("aprs"), "LY1ABC>APRS,RELAY:!hello")
        .field("from", "LY1ABC")
        .field("path", "RELAY");
    h.feed(&aprs, 1.0, 144.8e6);
    let ft8 = Decode::new(ModeId("ft8"), "x")
        .field("message", "CQ DL1XYZ JO62")
        .field("snr_db", "-5")
        .field("rf_hz", "14075000");
    h.feed(&ft8, 2.0, 14.074e6);
    assert_eq!(h.hears.grid_of("DL1XYZ"), Some("JO62"));
    assert_eq!(h.calls.count("DL1XYZ"), 1);
    let page = Decode::new(ModeId("pocsag"), "x")
        .field("ric", "123")
        .field("text", "hello");
    h.feed(&page, 3.0, 466e6);
    assert_eq!(h.pager.info("POCSAG 123").pages, 1);
    let call = Decode::new(ModeId("dmr"), "end of call")
        .field("slot", 1)
        .field("kind", "group")
        .field("destination", "91")
        .field("encrypted", "no")
        .field("duration_s", "4.5");
    h.feed(&call, 100.0, 439e6);
    assert_eq!(h.heat.talkgroups(), vec!["DMR TG 91".to_string()]);
    assert!(h.trunk.contains_key("DMR"));
    let private = Decode::new(ModeId("dmr"), "x")
        .field("kind", "unit to unit")
        .field("destination", "7")
        .field("duration_s", "2");
    h.feed(&private, 110.0, 439e6);
    assert_eq!(
        h.heat.talkgroups().len(),
        1,
        "private calls are not followed"
    );
    let wefax = Decode::new(ModeId("wefax"), "chart").field("station", "DWD");
    h.feed(&wefax, 200.0, 10.1008e6);
    assert_eq!(h.sched.followed(), 1);
    // bad input does not panic
    h.feed(
        &Decode::new(ModeId("dmr"), "x").field("duration_s", "nan"),
        f64::NAN,
        f64::NAN,
    );
    h.tick(1e6, &[]);
    let f = h.take();
    assert!(f.iter().any(|i| i.kind == "aprs_path"));
    assert_eq!(h.recent().len(), f.len());
    assert_eq!(ham_band(14.074e6), "20m");
}
