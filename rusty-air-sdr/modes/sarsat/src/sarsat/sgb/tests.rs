// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// 250 bit message = 202 information bits + 48 bit BCH(250,202) (up to 6 errors), bits numbered from 1. Odd bits go through the I
// channel, even bits through the Q channel; each channel bit is 256 chips of a PRN sequence (inverted for a 1), 38 400 chips/s,
// O-QPSK (Q half a chip later). The preamble is 25 channel bits of 0 on both channels. The rotating field (bits 155-202) is only
// identified (bits 155-158).

use super::*;

#[test]
fn prn_and_bch() {
    // the first chips of the normal I segment (Table 2.2: 0000 0000 0000 0000 0000 0010 ...) come from register value 1
    let p = prn(false, false);
    assert_eq!(p[0], 1);
    assert!(p[1..22].iter().all(|&c| c == 0));
    for s in test_beacons() {
        let b = encode(&s);
        let mut e = b.clone();
        for k in [3, 50, 99, 150, 201, 240] {
            e[k] ^= 1;
        }
        assert_eq!(correct(&mut e), Some(6));
        assert_eq!(e, b);
        let o = decode(&b).unwrap();
        assert_eq!(o.tac, s.tac);
        assert_eq!(o.hex_id.len(), 23);
        if s.has_pos {
            assert!((o.lat - s.lat).abs() < 1e-4 && (o.lon - s.lon).abs() < 1e-4);
        } else {
            assert!(!o.has_pos);
        }
    }
    let mut e = encode(&test_beacons()[0]);
    for k in [1, 2, 3, 4, 5, 6, 7, 8] {
        e[k * 20] ^= 1;
    }
    let r = correct(&mut e);
    assert!(r.is_none() || decode(&e).map(|b| b.tac) != Some(4711) || r == Some(0));
}

#[test]
fn burst_demod_clean() {
    let s = &test_beacons()[1];
    let mut x = vec![Complex32::default(); 2000];
    x.extend(burst_samples(&encode(s), FS, 1234.0, false, 0.0));
    x.extend(vec![Complex32::default(); 2000]);
    let h = demod_burst(&x, 2000, 1200.0).expect("decodes");
    assert_eq!(h.b.tac, 65535);
    assert!((h.cfo_hz - 1234.0).abs() < 5.0, "{}", h.cfo_hz);
}
