// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn text_positions() {
    let p = text_position("16", "N 51.470,W 0.450,35000,6, 290").unwrap();
    assert!((p.lat - 51.47).abs() < 1e-9 && (p.lon + 0.45).abs() < 1e-9 && p.alt_ft == Some(35000));
    let p = text_position("H1", "POSN51283W001234,ABC,123456,350").unwrap();
    assert!(
        (p.lat - (51.0 + 283.0 / 600.0)).abs() < 1e-9
            && (p.lon + 1.0 + 234.0 / 600.0).abs() < 1e-9
            && p.alt_ft == Some(35000)
    );
    let p = text_position("20", "/PSN51300 E002300,,101010,240").unwrap();
    assert!((p.lat - 51.3).abs() < 1e-9 && (p.lon - 2.3).abs() < 1e-9);
    assert!(text_position("H1", "nothing here").is_none());
    assert!(text_position("16", "N x").is_none());
}

#[test]
fn adsc_round_trip() {
    let mut g = adsc_basic_group(51.4, -0.45, 35000, 1234.5);
    g.extend(adsc_flight_id_group("BA0117"));
    g.extend(adsc_earth_ref_group(270.0, 450.0, -512));
    let t = adsc_text("LHRCAYA", "G-EUUA", &g);
    let a = decode_adsc(&t, false).unwrap();
    assert!(a.crc_ok && a.complete);
    let p = a.pos.unwrap();
    assert!((p.lat - 51.4).abs() < 1e-3 && (p.lon + 0.45).abs() < 1e-3 && p.alt_ft == 35000);
    assert_eq!(a.flight_id, "BA0117");
    let e = a.earth.unwrap();
    assert!((e.track_deg - 270.0).abs() < 0.1 && e.ground_kt == 450.0 && e.vs_fpm == -512);
    assert_eq!(a.reg, "G-EUUA");
    let mut bad = t.into_bytes();
    let n = bad.len();
    bad[n - 6] = if bad[n - 6] == b'0' { b'1' } else { b'0' };
    assert!(
        !decode_adsc(std::str::from_utf8(&bad).unwrap(), false)
            .unwrap()
            .crc_ok
    );
}

#[test]
fn cpdlc_envelope_found() {
    let c = cpdlc_envelope("/LHRCAYA.AT1.G-EUUA0123456789ABCDEF").unwrap();
    assert_eq!(c.imi, "AT1");
    assert_eq!(c.ground, "LHRCAYA");
    assert!(!c.crc_ok);
}

#[test]
fn multi_block_join() {
    let mk = |blk: u8, text: &str, last: bool| Msg {
        reg: "G-ABCD".into(),
        label: "H1".into(),
        msg_num: "M01".into(),
        block_id: blk,
        acars_text: text.into(),
        acars_final: last,
        acars: true,
        ..Msg::default()
    };
    let mut r = Reassembler::default();
    assert!(matches!(r.feed(mk(b'1', "FIRST ", false), 0.0), Fed::Held));
    match r.feed(mk(b'2', "SECOND", true), 1.0) {
        Fed::Joined(m) => {
            assert_eq!(m.acars_text, "FIRST SECOND");
            assert_eq!(m.acars_blocks, 2);
        }
        _ => panic!("not joined"),
    }
    assert!(matches!(r.feed(mk(b'3', "ALONE", false), 2.0), Fed::Held));
    assert!(r.flush(10.0).is_empty());
    let f = r.flush(100.0);
    assert_eq!(f.len(), 1);
    assert!(f[0].acars_incomplete);
}
