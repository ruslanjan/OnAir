// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Format knowledge about IDA reassembly and SBD headers as documented by iridium-toolkit (no code copied); not checked against a
// real recording. SafetyCast: the message layer (C codes, text, NNNN) is from the published manual; that it travels in the
// payload of SBD packets is INFERRED and unverified on air, as in the C++.

use super::super::frame::{BurstBits, build_ida, decode_burst};
use super::*;

fn frames_of(pk: &[u8]) -> Vec<Frame> {
    let parts = split_ida(pk);
    let n = parts.len();
    parts
        .iter()
        .enumerate()
        .map(|(i, p)| {
            decode_burst(&BurstBits {
                bits: build_ida(p, (i % 8) as i32, i + 1 < n),
                downlink: true,
                ..Default::default()
            })
        })
        .collect()
}

#[test]
fn acars_through_ida() {
    let pk = build_sbd_acars(
        "A6-EDA",
        "RA",
        b'A',
        "WX DXB 34C WIND 330/12KT",
        false,
        "",
        true,
    );
    let mut asm = IdaAssembler::default();
    let mut got = Vec::new();
    for (i, f) in frames_of(&pk).iter().enumerate() {
        assert!(f.ok);
        got.extend(asm.feed(f, true, 1.6e9, i as f64 * 0.09));
    }
    assert_eq!(got.len(), 1);
    assert_eq!(got[0].data, pk);
    let s = parse_sbd(&got[0].data, true).unwrap();
    let a = s.acars.unwrap();
    assert_eq!((a.crc, a.parity), (1, 1));
    assert_eq!(a.text, "WX DXB 34C WIND 330/12KT");
    assert_eq!(acars_reg(&a.reg), (1, "A6-EDA".into(), 0));
    // from the aircraft: sequence and flight
    let pk = build_sbd_acars(
        "896411",
        "H1",
        b'2',
        "#M1BPOSN25123E056456,,125000,370",
        true,
        "EK0501",
        false,
    );
    let a = parse_sbd(&pk, false).unwrap().acars.unwrap();
    assert_eq!((a.flight.as_str(), a.crc), ("EK0501", 0));
    assert_eq!(acars_reg(&a.reg).0, 2);
}

#[test]
fn safetycast() {
    let pk = build_sbd_safetycast(
        2,
        24,
        "26S054W070",
        11,
        "SECURITE\r\nDRIFTING CONTAINER IN POSITION 26-10S 054-20W",
        7,
        false,
    );
    let s = parse_sbd(&pk, true).unwrap();
    let m = safetycast_from_sbd(&s).unwrap();
    assert_eq!((m.area_kind, m.radius_nm, m.msg_id), (4, 70, 7));
    assert_eq!((m.lat, m.lon), (-26.0, -54.0));
    assert_eq!(m.priority, "urgency");
    let pk = build_sbd_safetycast(1, 31, "09", 1, "NAVAREA IX 231/26 TEST MESSAGE", 1, true);
    let m = safetycast_from_sbd(&parse_sbd(&pk, true).unwrap()).unwrap();
    assert!(m.test && m.area == "NAVAREA/METAREA 09");
    assert!(parse_safetycast(b"0 1 31 09 01 00\r\nNO END").is_none());
    assert!(parse_safetycast(b"0 1 99 09 01 00\r\nX\r\nNNNN").is_none());
    for len in 0..40 {
        let junk: Vec<u8> = (0..len).map(|i| (i * 37 % 256) as u8).collect();
        let _ = parse_sbd(&junk, true);
        let _ = parse_safetycast(&junk);
    }
}
