// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn ita2_round_trip() {
    let mut v = Vec::new();
    let mut fig = false;
    for c in "HELLO 123 WORLD?".bytes() {
        encode_ita(c, &mut fig, &mut v);
    }
    let mut d = Ita2::default();
    let s: String = v.iter().map(|&c| d.put(c)).collect();
    assert_eq!(s, "HELLO 123 WORLD?");
}

#[test]
fn bauer_corrects_one_error() {
    for d in 0..32 {
        let w = d | (bauer_check(d) << 5);
        for b in 0..10 {
            let (got, dist) = FskRx::bauer_decode(w ^ (1 << b));
            assert_eq!((got, dist), (d, 1));
        }
    }
}

#[test]
fn coquelet_mapping_round_trip() {
    for v in 1..32 {
        let mut wire = 0;
        for i in 0..5 {
            if v & (1 << i) != 0 {
                wire |= 1 << (4 - i);
            }
        }
        let t1 = (0..8).find(|&i| COQ1[i] == wire & 7).unwrap();
        let t2 = (0..4).find(|&i| COQ2[i] == (wire >> 3) & 3).unwrap();
        assert_eq!(coq_to_ita(bits_from_coq(t1, t2)), v);
    }
}
