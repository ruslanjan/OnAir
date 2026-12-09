// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A burst is 24 sync bits (15 bit-sync ones, 9 frame-sync bits) and a 112 bit (short) or 144 bit (long) message. Bits are numbered
// from 1 as in the specification; the arrays hold bit n at index n-1. Bits 25-85 are protected by the 21 bit BCH(82,61) check in
// 86-106; a long message has a second field of bits 107-132 with the 12 bit BCH(38,26) check in 133-144.

use super::*;

#[test]
fn round_trip_and_bch() {
    for s in test_beacons() {
        let b = encode(&s);
        let mut c = b.clone();
        let o = decode(&mut c).expect("decodes");
        assert_eq!(o.corrected, 0);
        assert_eq!(o.mid, s.mid);
        assert_eq!(o.long_msg, s.long_msg);
        if s.has_pos {
            assert!(o.has_pos);
            let tol = if s.long_msg { 0.002 } else { 0.13 };
            assert!(
                (o.lat - s.lat).abs() < tol && (o.lon - s.lon).abs() < tol,
                "{o:?}"
            );
        }
        // 3 errors in BCH-1, 2 in BCH-2
        let mut e = b.clone();
        for p in [30, 60, 99] {
            e[p] ^= 1;
        }
        if s.long_msg {
            e[110] ^= 1;
            e[140] ^= 1;
        }
        let o2 = decode(&mut e).expect("repairs");
        assert_eq!(e, b);
        assert_eq!(o2.hex_id, o.hex_id);
        assert_eq!(o2.corrected, if s.long_msg { 5 } else { 3 });
    }
    let mut c = encode(&test_beacons()[0]);
    let o = decode(&mut c).unwrap();
    assert_eq!(o.country, "Lithuania");
    assert!(o.id_text.contains("MMSI 277123456"), "{}", o.id_text);
    assert!(o.homing && o.fine);
    let mut u = encode(&test_beacons()[3]);
    let o = decode(&mut u).unwrap();
    assert!(o.id_text.contains("OXTEST"), "{}", o.id_text);
    assert_eq!(o.country, "Denmark");
    assert_eq!(o.hex_id.len(), 15);
}
