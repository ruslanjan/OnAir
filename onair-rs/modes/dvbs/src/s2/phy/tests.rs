// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn dims_and_frames() {
    let d = Dims::new(QPSK, 5, false).unwrap();
    assert_eq!(d.xfec_symbols, 32400);
    assert_eq!(d.frame_symbols(false), 32490);
    assert_eq!(d.frame_symbols(true), 33282);
    let d = Dims::new(APSK32, 8, true).unwrap();
    assert_eq!(d.slots, 36);
    assert!(Dims::new(QPSK, 10, true).is_none());
    assert!(Dims::new(PSK8, 0, false).is_none());
    assert_eq!(pls_frame_symbols(0), 3330);
}

#[test]
fn constellations_unit_energy() {
    for m in 0..4 {
        for r in 0..RATES {
            let c = constellation(m, r);
            let e: f32 = c.iter().map(|p| p.norm_sqr()).sum::<f32>() / c.len() as f32;
            assert!((e - 1.0).abs() < 0.01, "mod {m} rate {r}: {e}");
        }
    }
}

#[test]
fn pls_codes_distinct() {
    let h = headers();
    for a in 0..128 {
        let s = pls_decode(&h[a][26..]);
        assert_eq!(s.code as usize, a);
        assert!(s.score > 0.99 && s.second < 0.8);
    }
}

#[test]
fn interleave_round_trip() {
    let bits: Vec<u8> = (0..64800).map(|i| ((i * 7 + i / 13) & 1) as u8).collect();
    let mut il = Vec::new();
    let mut back = Vec::new();
    for (m, r) in [(1, 4), (1, 5), (2, 7), (3, 9)] {
        bit_interleave(&bits, m, r, &mut il);
        let llr: Vec<f32> = il.iter().map(|&b| 1.0 - 2.0 * b as f32).collect();
        bit_deinterleave_llr(&llr, m, r, &mut back);
        let hard: Vec<u8> = back.iter().map(|&v| (v < 0.0) as u8).collect();
        assert_eq!(hard, bits);
    }
}

#[test]
fn demap_matches_map() {
    for (m, r) in [(0, 5), (1, 5), (2, 7), (3, 8)] {
        let bps = m + 2;
        let bits: Vec<u8> = (0..bps * 64).map(|i| ((i * 37 / 5) & 1) as u8).collect();
        let mut s = Vec::new();
        map_bits(&bits, m, r, &mut s);
        let mut llr = Vec::new();
        demap(&s, m, r, 0.05, &mut llr);
        for (b, l) in bits.iter().zip(&llr) {
            assert_eq!(*b == 1, *l < 0.0);
        }
    }
}
