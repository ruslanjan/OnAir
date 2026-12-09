// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn fields_roundtrip() {
    for cs in ["ONAIR", "LY2EN/P", "A", "123456789"] {
        assert_eq!(callsign_decode(callsign_encode(cs).unwrap()), cs);
    }
    assert!(
        callsign_encode("").is_none()
            && callsign_encode("ABCDEFGHIJ").is_none()
            && callsign_encode("A_B").is_none()
    );
    assert_eq!(grid_decode(grid_encode("KO24RM").unwrap()), "KO24RM");
    assert!(grid_encode("ZZ99ZZ").is_none());
    let (lat, lon) = grid_center("KO24RM").unwrap();
    assert!(
        (lat - 54.52).abs() < 0.05 && (lon - 25.45).abs() < 0.1,
        "{lat} {lon}"
    );
    let c = Chat {
        from: "ONAIR".into(),
        to: "CQ".into(),
        first_message: true,
        text: "HELLO WORLD 73".into(),
        ..Chat::default()
    };
    let m = encode_chat(&c);
    assert_eq!(expected_message_bits(&m), m.len());
    let d = decode_chat(&m).unwrap();
    assert_eq!(
        (d.from.as_str(), d.to.as_str(), d.text.as_str()),
        ("ONAIR", "CQ", "HELLO WORLD 73")
    );
    let b = BeaconFull {
        call: "LY1A".into(),
        grid: "KO24RM".into(),
        lat: 54.6,
        lon: 25.3,
        power_step: 100,
        link_quality: 3,
        text: "HI".into(),
    };
    let m = encode_beacon_full(&b);
    assert_eq!(expected_message_bits(&m), m.len());
    let d = decode_beacon_full(&m).unwrap();
    assert!((d.lat - 54.6).abs() < 1e-4 && (d.lon - 25.3).abs() < 1e-4 && d.text == "HI");
    let m = encode_data(b"abc");
    assert_eq!(decode_data(&m).unwrap(), b"abc");
    assert_eq!(expected_message_bits(&m), m.len());
}

#[test]
fn blocks_and_reassembly() {
    let c = Chat {
        from: "ONAIR".into(),
        to: "CQ".into(),
        first_message: true,
        text: "X".repeat(100),
        ..Chat::default()
    };
    let m = encode_chat(&c);
    let blocks = split_message(128, 5, &m);
    assert!(blocks.len() > 1);
    let mut r = Reassembly::default();
    for b in blocks.iter().rev() {
        assert_eq!(r.on_block(128, b), Some(5));
    }
    assert_eq!(r.message(5).unwrap(), m);
    let mut bad = blocks[0].clone();
    bad[20] ^= 1;
    assert!(parse_block(128, &bad).is_none());
}
