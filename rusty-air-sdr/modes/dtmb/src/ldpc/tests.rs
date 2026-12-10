// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn prng(s: &mut u32) -> u32 {
    *s ^= *s << 13;
    *s ^= *s >> 17;
    *s ^= *s << 5;
    *s
}

#[test]
fn ldpc_round_trip() {
    let mut s = 7u32;
    for r in [Rate::R04, Rate::R06, Rate::R08] {
        let code = ldpc_code(r);
        let info: Vec<u8> = (0..code.info_bits())
            .map(|_| (prng(&mut s) & 1) as u8)
            .collect();
        let w = code.encode_full(&info);
        assert_eq!(w.len(), LDPC_VARS);
        assert_eq!(code.syndrome_weight(&w), 0, "{r:?}");
        // noisy LLRs with a few wrong signs
        let sent = &w[5..];
        let llr: Vec<f32> = sent
            .iter()
            .map(|&b| {
                let v = if b == 0 { 2.0 } else { -2.0 };
                if prng(&mut s).is_multiple_of(50) {
                    -v * 0.5
                } else {
                    v
                }
            })
            .collect();
        let mut dec = LdpcDecoder::new(code);
        let mut out = vec![0u8; code.info_bits()];
        let res = dec.decode(&llr, &mut out, 50, 0.6);
        assert!(res.ok, "{r:?}");
        assert_eq!(out, info);
    }
}

#[test]
fn bch_and_interleaver() {
    let mut s = 3u32;
    let msg: Vec<u8> = (0..BCH_K).map(|_| (prng(&mut s) & 1) as u8).collect();
    let mut w = vec![0u8; BCH_N];
    bch_encode(&msg, &mut w);
    assert_eq!(bch_decode(&mut w.clone()), 0);
    for p in [0, 100, 761] {
        let mut e = w.clone();
        e[p] ^= 1;
        assert_eq!(bch_decode(&mut e), 1);
        assert_eq!(e, w);
    }
    let mut il = ConvInterleaver::<u32>::new(2, false);
    let mut de = ConvInterleaver::<u32>::new(2, true);
    let d = il.total_delay();
    let x: Vec<u32> = (1..=(d as u32 + 500)).collect();
    let mut y = vec![0; x.len()];
    let mut z = vec![0; x.len()];
    il.process(&x, &mut y);
    de.process(&y, &mut z);
    assert_eq!(&z[d..], &x[..x.len() - d]);
    // NR decoding of a clean block
    let xb = 0x5Au8;
    let y = nr_parity(xb);
    let mut l = [0f32; 16];
    for i in 0..8 {
        l[i] = if (xb >> (7 - i)) & 1 != 0 { -1.0 } else { 1.0 };
        l[8 + i] = if (y >> (7 - i)) & 1 != 0 { -1.0 } else { 1.0 };
    }
    let mut o = [0f32; 8];
    nr_soft_decode(&l, &mut o);
    for i in 0..8 {
        assert_eq!(o[i] < 0.0, (xb >> (7 - i)) & 1 != 0);
    }
}
