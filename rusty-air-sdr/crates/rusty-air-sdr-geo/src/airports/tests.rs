// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn frequency_rules() {
    assert_eq!(airport_khz(118.5), Some(118_500));
    assert_eq!(airport_khz(118.505), Some(118_505));
    assert_eq!(airport_khz(118.510), Some(118_510));
    assert_eq!(airport_khz(118.52), Some(118_525));
    assert_eq!(airport_khz(118.998), Some(119_000));
    assert_eq!(airport_khz(118.502), Some(118_500));
    assert_eq!(airport_khz(118.512), None);
    assert_eq!(airport_khz(243.0), Some(243_000));
    for bad in [0.0, -5.0, f64::NAN, f64::INFINITY, 9000.0, 0.05] {
        assert_eq!(airport_khz(bad), None, "{bad}");
    }
    assert_eq!(channel_hz(118_505), (118.5e6, true));
    let (hz, n) = channel_hz(118_510);
    assert!(n && (hz - 118.508_333e6).abs() < 1.0);
    assert_eq!(channel_hz(121_500), (121.5e6, false));
}

#[test]
fn builtin_table_and_search() {
    let db = AirportDb::builtin();
    assert!(db.len() > 10_000, "{}", db.len());
    let lhr = db.find("egll").unwrap();
    assert_eq!(db.find("LHR").unwrap().icao, "EGLL");
    assert!(lhr.airband_count() > 3 && lhr.kind == 'L');
    let hits = db.search("vilnius", 10, None, false);
    assert_eq!(db.all()[hits[0].index].icao, "EYVI");
    let hits = db.search("EYV", 10, None, false);
    assert!(db.all()[hits[0].index].icao.starts_with("EYV"));
    assert!(db.search("", 10, None, false).is_empty());
    assert!(db.search("zzqqxxyy", 10, None, false).is_empty());
    // from a position: equal matches by distance
    let h = db.search("international", 5, Some((54.687, 25.28)), false);
    assert_eq!(h.len(), 5);
    assert!(h.iter().all(|x| x.km.is_some()));
    // scheduled airports first, then the nearest
    let s: Vec<bool> = h.iter().map(|x| db.all()[x.index].scheduled).collect();
    assert!(s.windows(2).all(|w| w[0] >= w[1]));
    let near = db.nearby(54.687, 25.28, 30.0, 50, true);
    assert_eq!(db.all()[near[0].index].icao, "EYVI");
    assert!(near.iter().all(|h| h.km.unwrap() <= 30.0));
    let ch = airband_channels(lhr);
    assert!(ch.len() >= 3);
    assert!(
        ch.iter()
            .all(|c| c.label.starts_with("EGLL ") && (118e6..=137.1e6).contains(&c.hz))
    );
    assert!(ch.windows(2).all(|w| w[0].hz <= w[1].hz));
}

#[test]
fn damaged_text_and_round_trip() {
    let t = "# x\nA\tTEST\tTST\tTest Field\tTown\tLT\t54.0\t25.0\t500\tM\t1\nF\tTWR\t118505\t\nF\tGND\tx\t\nA\tBAD\t\t\t\t\t95\t0\t0\tS\t0\nF\tTWR\t118500\t\nZ\tjunk\nA\tshort\n";
    let (db, rep) = AirportDb::parse_tsv(t);
    assert_eq!(
        rep,
        AirportReport {
            airports: 1,
            freqs: 1,
            skipped: 5
        }
    );
    let (back, _) = AirportDb::parse_tsv(&db.to_tsv());
    assert_eq!(back.all(), db.all());
    let ch = airband_channels(&back.all()[0]);
    assert_eq!(ch[0].label, "TEST Tower");
    assert!(ch[0].is_833);
    let (e, r) = AirportDb::parse_tsv("");
    assert!(e.is_empty() && r == AirportReport::default());
}
