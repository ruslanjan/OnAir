// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn round_trips() {
    let l = Message {
        typ: LOCATION,
        status: 2,
        pos_valid: true,
        lat: 54.6872,
        lon: 25.2797,
        alt_baro: 230.5,
        alt_geo: 245.0,
        height: 120.0,
        speed: 8.5,
        vspeed: Some(1.5),
        direction: 270.0,
        horiz_acc: 10,
        timestamp: 12345,
        ..Message::default()
    };
    assert_eq!(decode_message(&encode_message(&l)).unwrap(), l);
    let fast = Message {
        speed: 70.0,
        direction: 90.0,
        vspeed: None,
        ..l.clone()
    };
    let d = decode_message(&encode_message(&fast)).unwrap();
    assert!((d.speed - 70.0).abs() < 0.4 && d.direction == 90.0 && d.vspeed.is_none());
    let b = Message {
        typ: BASIC_ID,
        id_type: 1,
        ua_type: 2,
        id: "1581F5FKD229400B".into(),
        ..Message::default()
    };
    assert_eq!(decode_message(&encode_message(&b)).unwrap(), b);
    let s = Message {
        typ: SYSTEM,
        op_loc_type: 1,
        class_type: 1,
        op_valid: true,
        op_lat: -33.5,
        op_lon: 151.25,
        op_alt: 126.0,
        category: 1,
        ua_class: 2,
        sys_time: 245000000,
        ..Message::default()
    };
    assert_eq!(decode_message(&encode_message(&s)).unwrap(), s);
    let mut out = Vec::new();
    assert_eq!(
        decode_block(&encode_pack(&[b.clone(), s.clone(), l.clone()]), &mut out),
        Some(3)
    );
    assert_eq!(out, vec![b.clone(), s, l]);
    let mut out = Vec::new();
    assert_eq!(
        from_ble_adv_data(&ble_service_data(7, &b), &mut out),
        Some(7)
    );
    assert_eq!(out, vec![b]);
    assert!(decode_block(&[0xF2, 25, 200], &mut out).is_none());
}
