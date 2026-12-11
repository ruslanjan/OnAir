// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn rs_crc_packing() {
    let mut b = make_data_block(0x4A, b"hello ARDOP").unwrap();
    assert_eq!(b.len(), body_length(0x4A).unwrap());
    for k in [0usize, 5, 20, 33, 50, 60, 70, 82] {
        b[k] ^= 0x5A;
    }
    let p = parse_body(0x4A, &b).unwrap();
    assert_eq!(p.payload, b"hello ARDOP");
    assert_eq!(p.rs_fixed, 8);
    for k in 0..12 {
        b[k * 3] ^= 0x11;
    }
    assert!(parse_body(0x4A, &b).is_none());
    let id = make_id_frame("ly2abc", "KO24HL");
    let p = parse_body(0x30, &id).unwrap();
    assert_eq!((p.from.as_str(), p.locator.as_str()), ("LY2ABC", "KO24HL"));
    assert_eq!(type_parity(0x30), type_parity(0x30));
    let (lat, lon) = locator_lat_lon("KO24HL").unwrap();
    assert!(
        (lat - 54.47).abs() < 0.1 && (lon - 24.6).abs() < 0.1,
        "{lat} {lon}"
    );
}
