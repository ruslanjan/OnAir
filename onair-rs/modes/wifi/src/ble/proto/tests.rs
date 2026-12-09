// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn whitening_and_crc() {
    // whitening is an involution and depends on the channel
    let mut a = [1u8, 2, 3, 4, 5];
    whiten(&mut a, 37);
    let w37 = a;
    whiten(&mut a, 37);
    assert_eq!(a, [1, 2, 3, 4, 5]);
    whiten(&mut a, 38);
    assert_ne!(a, w37);
    // a known advertising packet: CRC of an empty-ish PDU is deterministic
    let pdu = make_pdu(ADV_NONCONN_IND, true, &[1, 2, 3, 4, 5, 6], false);
    assert_eq!(crc24(&pdu, ADV_CRC_INIT) >> 24, 0);
    assert_eq!(channel_mhz(37), 2402.0);
    assert_eq!(adv_channel_of(2480.05), 39);
}

#[test]
fn parse_beacons() {
    let uuid = [7u8; 16];
    let d = AdBuilder::new().flags(6).ibeacon(&uuid, 100, 7, -59).b;
    let p = make_pdu(
        ADV_IND,
        true,
        &adv_payload(&[1, 2, 3, 4, 5, 0xC0], &d),
        false,
    );
    let a = parse_pdu(&p).unwrap();
    assert!(a.beacon.contains("major 100 minor 7"), "{}", a.beacon);
    assert_eq!(addr_text(&a.adv), "C0:05:04:03:02:01");
    assert!(parse_pdu(&[0, 40, 1]).is_none());
    let e = AdBuilder::new().eddystone_url(-20, 3, b"example\x07").b;
    let p = make_pdu(ADV_NONCONN_IND, true, &adv_payload(&[0; 6], &e), false);
    assert!(
        parse_pdu(&p)
            .unwrap()
            .beacon
            .contains("https://example.com")
    );
    let b = AdBuilder::new()
        .service_data16(0xFCD2, &[0x40, 0x02, 0xCA, 0x09, 0x01, 0x5D])
        .b;
    let p = make_pdu(ADV_NONCONN_IND, true, &adv_payload(&[0; 6], &b), false);
    let a = parse_pdu(&p).unwrap();
    assert!(
        a.beacon.contains("temperature 25.06 C") && a.beacon.contains("battery 93 %"),
        "{}",
        a.beacon
    );
}
