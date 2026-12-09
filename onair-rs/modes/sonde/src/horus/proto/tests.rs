// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Written from the horusdemodlib wiki ("2 Modem Details", "4 Packet Format Details", "5 Customising a Horus Binary v2 Packet");
// the layer 2 constants follow horusdemodlib's horus_l2.c / golay23.c (LGPL-2.1, David Rowe and Tomas Haerdin), see
// THIRD_PARTY.md. No code was copied.

use super::*;

#[test]
fn crc_golay_and_frames() {
    // the wiki's check value of CRC16-CCITT (0xFFFF): "123456789" -> 0x29B1
    assert_eq!(crc16(b"123456789"), 0x29B1);
    for d in [0u32, 1, 0x5A5, 0xFFF] {
        let w = golay_encode(d);
        assert_eq!(golay_decode(w), (d, 0));
        assert_eq!(golay_decode(w ^ 0b100_0000_0001_0000_0000_0001).0, d);
    }
    assert_eq!(frame_bytes(V1_BYTES), 45);
    assert_eq!(frame_bytes(V2_BYTES), 65);
    let p = Packet {
        payload_id: 256,
        seq: 1234,
        hour: 1,
        minute: 2,
        second: 3,
        lat: -34.5,
        lon: 138.6,
        alt_m: 12345.0,
        speed_kmh: 20,
        sats: 8,
        temp_c: -12,
        batt_v: 3.0,
        ..Packet::default()
    };
    let t = Tables::default();
    for v in [1u8, 2] {
        let mut p = p.clone();
        if v == 1 {
            p.payload_id = 3;
        }
        let b = build_binary(&p, v, Some(&[0xF4, 0x01, 0x85, 0xFF, 45, 0x34, 0x21, 0, 0]));
        let mut f = encode_frame(&b);
        assert_eq!(f[..2], UW);
        // three bit errors
        for i in [40usize, 41, 300] {
            f[i / 8] ^= 1 << (i % 8);
        }
        let (pl, fixes) = decode_frame(&f[2..], b.len()).unwrap();
        assert_eq!(pl, b);
        assert_eq!(fixes, 3);
        let k = parse_binary(&pl, &t).unwrap();
        assert_eq!(k.seq, 1234);
        assert!((k.lat + 34.5).abs() < 1e-5);
        if v == 2 {
            assert_eq!(k.callsign, "4FSKTEST-V2");
            assert_eq!(k.custom[0], ("ascent_rate".to_string(), "5.0".to_string()));
            assert_eq!(
                k.custom[1],
                ("ext_temperature".to_string(), "-12.3".to_string())
            );
            assert_eq!(
                k.custom[3],
                ("ext_pressure".to_string(), "850.0".to_string())
            );
        } else {
            assert_eq!(k.callsign, "ID 3");
        }
        let s = parse_sentence(&k.sentence).unwrap();
        assert_eq!(s.callsign, k.callsign);
        assert_eq!(s.alt_m, 12345.0);
        let mut bad = pl.clone();
        bad[7] ^= 1;
        assert!(parse_binary(&bad, &t).is_none());
    }
    assert!(parse_sentence("$$X,1,00:00:00,1,2,3*0000").is_none());
    assert!(parse_sentence("").is_none());
    assert!(parse_sentence("$$*ZZZZ").is_none());
    assert!(parse_sentence("$$é,1,2*ab").is_none());
    let (ids, bad) = parse_id_list("# c\n1, A\n2\tB\nx, y\n3 C # z\n");
    assert_eq!(ids, vec![(1, "A".into()), (2, "B".into()), (3, "C".into())]);
    assert_eq!(bad, 1);
}
