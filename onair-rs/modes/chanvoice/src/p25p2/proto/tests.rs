// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The MAC PDU coding (RS(63,35), CRC-12) is read from OP25's p25p2_tdma.cc behaviour (GPL-3), credited in THIRD_PARTY.md.

use super::*;

#[test]
fn codes_roundtrip() {
    for facch in [false, true] {
        let n = if facch {
            FACCH_AIR_BYTES
        } else {
            SACCH_AIR_BYTES
        };
        let mac = mac_ptt(n, 1234567, 1001, 0x84, 0x1234, None);
        let mut p = mac_encode_air(facch, &mac);
        for k in [3, 40, 77, 100] {
            p[k] ^= 2;
        }
        let (m, e) = mac_decode_air(facch, &p).unwrap();
        assert_eq!(m, mac);
        assert!(e >= 1);
    }
    let mi = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99];
    let (mut b, a) = ess_encode(0x84, 0x1234, &mi);
    b[3] ^= 9;
    let e = ess_decode(&b, &a).unwrap();
    assert_eq!((e.alg, e.key, e.mi), (0x84, 0x1234, mi));
    for i in 0..128 {
        let mut d = [0u8; 20];
        isch_info(i, &mut d);
        assert_eq!(isch_decode(isch_value(&d) ^ 0x101), Some((i, 2)));
    }
    for duid in [0, 3, 6, 9, 12, 13, 15] {
        let mut b = [0u8; BURST];
        duid_put(duid, &mut b);
        assert_eq!(duid_get(&b), duid);
    }
}
