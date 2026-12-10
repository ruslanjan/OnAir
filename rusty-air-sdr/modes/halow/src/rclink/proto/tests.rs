// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn packets_round_trip() {
    // MD5 known answer
    assert_eq!(
        hex_compact(&md5(b"abc")),
        "900150983cd24fb0d6963f7d28e17f72"
    );
    let mut pos = vec![0u8; 28];
    pos[4..8].copy_from_slice(&546_872_000i32.to_le_bytes());
    pos[8..12].copy_from_slice(&252_797_000i32.to_le_bytes());
    for v in [1, 2] {
        let f = mavlink_frame(v, 33, 1, 1, 1, &pos);
        let (d, used) = mavlink_scan(&f);
        assert_eq!(used, f.len());
        assert_eq!(d.len(), 1);
        assert_eq!(d[0].kind, "GLOBAL_POSITION_INT");
        assert!((d[0].pos.unwrap().0 - 54.6872).abs() < 1e-6);
    }
    for golay in [false, true] {
        let s = sik_build(25, b"hello mavlink", 300, golay);
        let p = sik_parse(&s).unwrap();
        assert_eq!(
            (p.net_id, p.window, p.golay, &p.data[..]),
            (25, 300, golay, &b"hello mavlink"[..])
        );
        if golay {
            let mut e = s.clone();
            e[3] ^= 0x10;
            e[20] ^= 0x01;
            assert_eq!(sik_parse(&e).unwrap().data, b"hello mavlink");
        }
    }
    let d8 = frsky_d8_parse(&frsky_d8_build(
        0x4321,
        9,
        &[1500, 1600, 1700, 1800, 2000, 2200, 2400, 2600],
    ));
    assert_eq!(
        (d8.ok, d8.id.as_str(), d8.detail.as_str()),
        (true, "4321", "1500 1600 1700 1800 2000 2200 2400 2600")
    );
    assert!(frsky_x_parse(&frsky_x_build(0xBEEF, 3, &[0x11; 20])).ok);
    assert!(flysky_parse(&flysky_build(0x11223344, &[1500; 8])).ok);
    assert_eq!(
        flysky_parse(&afhds2a_build(0xAABBCCDD, 1, &[1500; 14])).kind,
        "AFHDS 2A channels"
    );
    let s = sfhss_parse(&sfhss_build(0xBC11, 7, 11, 3, &[1520, 1020, 2020, 1777]));
    assert!(
        s.detail
            .starts_with("CH1-4: 1520 1020 2020 1777, hop channel 7, hop code 11, packet 2"),
        "{}",
        s.detail
    );
    let p = sfhss_build(0x1234, 5, 7, 2, &[1520, 1020, 2020, 1777]);
    for i in 0..13 * 8 {
        let mut q = p.clone();
        q[i / 8] ^= 1 << (i % 8);
        assert!(!sfhss_parse(&q).ok);
    }
    let (seed, x, rnd) = ([7u8; 32], [150u8; 32], [3u8; 10]);
    let a = reticulum_announce(&seed, &x, "nomadnetwork.node", &rnd, b"Node A", 1);
    let r = reticulum_parse(&a);
    assert!(
        r.ok && r.kind == "ANNOUNCE"
            && r.detail.contains("signature good")
            && r.detail.contains("Node A"),
        "{r:?}"
    );
    let mut bad = a.clone();
    bad[50] ^= 1;
    assert!(!reticulum_parse(&bad).ok);
    // ExpressLRS SYNC then an RC frame with nonce 9
    let uid = elrs_uid_from_phrase("onair test");
    let mut link = ElrsLink::default();
    let mut sync = [2u8, 5, 42, 3, 0, uid[4], uid[5], 0];
    let c = elrs_crc(
        14,
        ELRS_CRC14_POLY,
        &sync[..7],
        elrs_crc_init(uid[4], uid[5]),
    );
    sync[0] |= ((c >> 8) << 2) as u8;
    sync[7] = c as u8;
    assert_eq!(elrs_parse(&sync, &mut link).kind, "SYNC");
    let mut rc = [0u8, 0xAB, 0xCD, 0x12, 0x34, 0x56, 0x80, 0];
    let c = elrs_crc(
        14,
        ELRS_CRC14_POLY,
        &rc[..7],
        elrs_crc_init(uid[4], uid[5]) ^ 9,
    );
    rc[0] |= ((c >> 8) << 2) as u8;
    rc[7] = c as u8;
    let d = elrs_parse(&rc, &mut link);
    assert!(d.ok && d.detail.contains("nonce 9"), "{d:?}");
}
