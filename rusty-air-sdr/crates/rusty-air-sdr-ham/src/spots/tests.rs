// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

const DAY: f64 = 1_794_441_600.0;

#[test]
fn cluster_lines() {
    let s = parse_cluster_line(
        "DX de W3LPL:     14025.0  JA1ABC       CW 599 up 2                 1234Z FN20\r\n",
        DAY + 12.0 * 3600.0 + 40.0 * 60.0,
    )
    .unwrap();
    assert!(s.src == SpotSrc::Cluster && s.spotter == "W3LPL" && s.call == "JA1ABC");
    assert!((s.freq_hz - 14_025_000.0).abs() < 1e-3);
    assert!(s.mode == "CW" && s.comment == "CW 599 up 2" && s.spotter_grid == "FN20");
    assert_eq!(s.utc, DAY + 12.0 * 3600.0 + 34.0 * 60.0);
    assert_eq!(s.band(), "20m");
    assert!((parse_split(&s.comment, s.freq_hz).unwrap() - 14_027_000.0).abs() < 1e-3);
    let s = parse_cluster_line(
        "DX de DK8NE-#:   14025.0  JA1ABC       CW    12 dB  25 WPM  CQ      1234Z",
        DAY + 13.0 * 3600.0,
    )
    .unwrap();
    assert!(
        s.src == SpotSrc::Rbn
            && s.spotter == "DK8NE"
            && s.snr == 12
            && s.wpm == 25
            && s.mode == "CW"
    );
    let s = parse_cluster_line("DX de OH2BH:  7074.5 K1ABC  -12 dB 2355Z", DAY + 300.0).unwrap();
    assert!(s.utc == DAY - 300.0 && s.mode == "FT8");
    assert_eq!(
        parse_cluster_line("DX de G3XYZ: 14200.0 VK2ABC 59 tnx 1000Z", DAY + 39600.0)
            .unwrap()
            .mode,
        "SSB"
    );
    assert_eq!(
        parse_cluster_line(
            "DX de G3XYZ: 14080.0 VK2ABC rtty contest 1000Z",
            DAY + 39600.0
        )
        .unwrap()
        .mode,
        "RTTY"
    );
    for l in [
        "Hello W3LPL, welcome to the cluster",
        "DX de X: abc JA1ABC 1200Z",
        "DX de X: 14025.0 ABC 1200Z",
        "DX de X: 14025.0 JA1ABC CW 2460Z",
        "DX de \u{0101}\u{0101}\u{0101}\u{0101}: 14025.0 JA1ABC CW 2460Z",
    ] {
        assert!(parse_cluster_line(l, DAY).is_none(), "{l}");
    }
    assert_eq!(spot_mode_guess("", 3.530e6, 1), "CW");
    assert_eq!(spot_mode_guess("usb", 3.530e6, 1), "SSB");
    assert_eq!(spot_mode_guess("PSK", 14.070e6, 1), "PSK31");
    assert_eq!(spot_mode_guess("", 145.5e6, 1), "FM");
    assert_eq!(spot_mode_guess("", 14.072e6, 1), "");
}

#[test]
fn times() {
    assert_eq!(iso_utc("2026-11-12T10:15:30"), 1_794_478_530.0);
    assert_eq!(iso_utc("2026-11-12T10:15:30Z"), 1_794_478_530.0);
    assert_eq!(iso_utc("2026-11-12 10:15:30.123"), 1_794_478_530.0);
    assert_eq!(iso_utc("2026-11-12T10:15"), 1_794_478_500.0);
    assert_eq!(iso_utc("2000-01-01T00:00:00"), 946_684_800.0);
    assert_eq!(iso_utc("bad"), 0.0);
    assert_eq!(iso_utc("2026-13-12T10:15:30"), 0.0);
}

#[test]
fn pota_sota_psk() {
    let j = r#"[{"spotId":1,"activator":"K1ABC","frequency":"14062","mode":"CW","reference":"US-0001","parkName":null,
            "spotTime":"2026-11-12T10:15:30","spotter":"W2XYZ","comments":"QRT soon \"tnx\" é","name":"Acadia National Park","grid4":"FN54",
            "grid6":"FN54ab","nested":{"a":[1,2,{"b":"c"}]},"invalid":false},
            {"activator":"","frequency":"7"},
            {"activator":"N0CALL","frequency":"7074.5","mode":"FT8","reference":"US-1234","name":"Park","spotTime":"2026-11-12T10:16:00","grid4":"EN34"}]"#;
    let v = parse_pota_spots(j);
    assert_eq!(v.len(), 2);
    assert!(
        v[0].call == "K1ABC"
            && v[0].reference == "US-0001"
            && v[0].ref_name == "Acadia National Park"
    );
    assert!(
        (v[0].freq_hz - 14_062_000.0).abs() < 1e-3
            && v[0].utc == 1_794_478_530.0
            && v[0].grid == "FN54ab"
    );
    assert_eq!(v[0].comment, "QRT soon \"tnx\" \u{e9}");
    assert!(v[1].call == "N0CALL" && v[1].grid == "EN34");
    assert!(parse_pota_spots("").is_empty() && parse_pota_spots("{\"x\":1}").is_empty());
    assert!(parse_pota_spots("[{\"activator\":\"K1ABC\",").is_empty());

    let j = r#"[{"id":1,"userID":2,"timeStamp":"2026-11-12T09:00:00.123","comments":"cw","callsign":"G4XYZ","associationCode":"W7W",
            "summitCode":"LC-001","activatorCallsign":"n7abc/p","activatorName":"Al","frequency":"14.062","mode":"cw",
            "summitDetails":"Some Peak, 1234m, 8 Points","highlightColor":null}]"#;
    let v = parse_sota_spots(j);
    assert_eq!(v.len(), 1);
    assert!(v[0].call == "N7ABC/P" && v[0].mode == "CW" && v[0].reference == "W7W/LC-001");
    assert!(
        v[0].spotter == "G4XYZ"
            && v[0].utc == DAY + 9.0 * 3600.0
            && v[0].ref_name.starts_with("Some Peak")
    );

    let x = r#"<?xml version="1.0" encoding="UTF-8"?><receptionReports currentSeconds="1794441700">
            <activeReceiver callsign="X1X" locator="AA00"/>
            <receptionReport receiverCallsign="DL1XYZ" receiverLocator="JO62qm" senderCallsign="LY1ABC" senderLocator="KO24" frequency="14075879"
              flowStartSeconds="1794440000" mode="FT8" sNR="-12" />
            <receptionReport receiverCallsign="K1ABC" senderCallsign="LY1ABC" frequency="14075900" flowStartSeconds="1794440100" mode="FT8" sNR="-20"/>
            <receptionReport receiverCallsign="" senderCallsign="LY1ABC" frequency="14075900"/>
            </receptionReports>"#;
    let v = parse_psk_reporter_xml(x);
    assert_eq!(v.len(), 2);
    assert!(v[0].spotter == "K1ABC" && v[0].snr == -20 && v[0].utc == 1_794_440_100.0);
    assert!(v[1].spotter == "DL1XYZ" && v[1].spotter_grid == "JO62qm" && v[1].grid == "KO24");
    assert!(parse_psk_reporter_xml("not xml").is_empty());
    let _ = parse_psk_reporter_xml("<receptionReport a=\"");
}

#[test]
fn splits() {
    let near = |t: &str, dx: f64, want: f64| {
        let got = parse_split(t, dx);
        assert!(got.is_some_and(|g| (g - want).abs() < 1e-3), "{t}: {got:?}");
    };
    near("listening UP 5-10", 14.195e6, 14.2025e6);
    near("QSX 14.205", 14.195e6, 14.205e6);
    near("qsx 205", 14.195e6, 14.205e6);
    near("QSX 14205", 14.195e6, 14.205e6);
    near("dwn 3", 7.010e6, 7.007e6);
    near("UP", 7.010e6, 7.011e6);
    near("pse UP2", 7.010e6, 7.012e6);
    near("UP 14.025", 14.020e6, 14.025e6);
    for t in ["UP0L de UN7XX", "CQ DX", "UPDATE", ""] {
        assert!(parse_split(t, 7.010e6).is_none(), "{t}");
    }
    assert!(parse_split("UP 99", 14.020e6).is_none());
}

#[test]
fn spot_book() {
    let mut b = SpotBook::default();
    let mut s = ExtSpot {
        src: SpotSrc::Cluster,
        call: "JA1ABC".into(),
        freq_hz: 14_025_000.0,
        mode: "CW".into(),
        utc: DAY + 100.0,
        spotter: "A1AA".into(),
        ..ExtSpot::default()
    };
    b.add(s.clone());
    s.utc = DAY + 200.0;
    s.spotter = "B1BB".into();
    s.freq_hz = 14_025_100.0;
    b.add(s.clone());
    assert!(b.rows().len() == 1 && b.rows()[0].spotters == 2 && b.rows()[0].s.utc == DAY + 200.0);
    s.utc = DAY + 150.0;
    s.spotter = "C1CC".into();
    b.add(s.clone());
    assert!(b.rows().len() == 1 && b.rows()[0].s.utc == DAY + 200.0);
    let mut r = s.clone();
    r.src = SpotSrc::Rbn;
    r.utc = DAY + 250.0;
    b.add(r);
    let mut f = s.clone();
    f.freq_hz = 7_025_000.0;
    f.utc = DAY + 300.0;
    b.add(f);
    let mut p = s.clone();
    p.src = SpotSrc::Pota;
    p.call = "K1ABC".into();
    p.mode = "SSB".into();
    p.freq_hz = 14_250_000.0;
    p.utc = DAY + 50.0;
    b.add(p);
    assert!(
        b.rows().len() == 4
            && b.rows()[0].s.freq_hz == 7_025_000.0
            && b.rows()[3].s.call == "K1ABC"
    );
    assert_eq!(b.filter("20m", "", 0xFF).len(), 3);
    assert_eq!(b.filter("", "CW", SpotSrc::Rbn.bit()).len(), 1);
    assert_eq!(b.filter("", "ssb", 0xFF).len(), 1);
    assert!(b.filter("", "", 0).is_empty());
    let mut bad = s.clone();
    bad.call.clear();
    b.add(bad);
    assert_eq!(b.rows().len(), 4);
    b.expire(DAY + 50.0 + 1801.0);
    assert_eq!(b.rows().len(), 3);
    b.expire(DAY + 300.0 + 1801.0);
    assert!(b.rows().is_empty());
}
