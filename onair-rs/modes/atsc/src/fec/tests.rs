// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn field_round_trip() {
    let mut enc = FieldEncoder::new();
    let mut dec = FieldDecoder::new();
    let mut sent = Vec::new();
    let mut got = Vec::new();
    let mut sym = vec![0u8; FIELD_SYMS];
    let mut lv = vec![0f32; FIELD_SYMS];
    let mut seed = 1u32;
    for f in 0..4 {
        let mut ts = vec![0u8; DATA_SEGS * TS_BYTES];
        for p in 0..DATA_SEGS {
            ts[p * TS_BYTES] = 0x47;
            for b in &mut ts[p * TS_BYTES + 1..(p + 1) * TS_BYTES] {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                *b = (seed >> 24) as u8;
            }
            ts[p * TS_BYTES + 1] &= 0x7F;
            sent.push(ts[p * TS_BYTES..(p + 1) * TS_BYTES].to_vec());
        }
        enc.encode(&ts, f & 1 == 1, &mut sym);
        for (l, &s) in lv.iter_mut().zip(sym.iter()) {
            *l = level_of(s) + 0.3;
        }
        let mut st = FieldStats::default();
        dec.decode(&lv, &mut got, &mut st, None);
        assert_eq!(st.rs_failed, 0);
    }
    assert_eq!(got.len(), 4 * DATA_SEGS - DELAY_SEGS);
    for (i, (p, ok)) in got.iter().enumerate() {
        assert!(ok);
        assert_eq!(&p[..], &sent[i][..], "packet {i}");
    }
}
