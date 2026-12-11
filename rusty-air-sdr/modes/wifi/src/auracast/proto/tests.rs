// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn round_trips() {
    let s = SyncInfo {
        offset_units: 100,
        us300: true,
        interval_units: 16,
        ch_map: [0xFF, 0xFF, 0xFF, 0xFF, 0x1F],
        sca: 2,
        aa: 0x50655F2A,
        crc_init: 0x1234AB,
        event_counter: 7,
    };
    let e = ExtPdu {
        adv_mode: 0,
        adv_a: Some([0x11, 0x22, 0x33, 0x44, 0x55, 0xC6]),
        sid: 3,
        did: 0x123,
        sync: Some(s),
        tx_power: 0,
        data: ad_announcement(0x0A1B2C, true, 6, "RustyAirSDR Auracast"),
        ..Default::default()
    };
    let pdu = build_ext(&e);
    let p = parse_ext(&pdu).unwrap();
    assert_eq!(p, e);
    assert_eq!(p.sync.unwrap().used_channels(), 37);
    let mut a = Announce::default();
    parse_announce(&p.data, &mut a);
    assert!(
        a.broadcast_id == Some(0x0A1B2C)
            && a.public
            && !a.encrypted
            && a.high_quality
            && a.name == "RustyAirSDR Auracast"
    );
    let b = super::super::default_base();
    assert_eq!(parse_base(&build_base(&b)).unwrap(), b);
    let bi = BigInfo {
        offset: 123,
        iso_interval_units: 8,
        num_bis: 2,
        nse: 4,
        bn: 2,
        sub_interval: 1000,
        pto: 1,
        bis_spacing: 4000,
        irc: 1,
        max_pdu: 100,
        seed_aa: 0x78E52493,
        sdu_interval: 10000,
        max_sdu: 100,
        base_crc_init: 0x4321,
        ch_map: 0x1F_FFFF_FFFF,
        payload_count: 200,
        ..Default::default()
    };
    assert_eq!(parse_big_info(&build_big_info(&bi)).unwrap(), bi);
    for n in 0..pdu.len() {
        let _ = parse_ext(&pdu[..n]);
    }
    assert!(parse_ext(&[7, 1, 0x3F]).is_none());
}
