// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the scrambler, the code
// polynomials, the puncture patterns and the interleaver equations come from src/decode.c, the check sums from src/frame.c and
// src/pids.c. The Viterbi decoder and the Reed-Solomon code are OnAir's own. Port of `core/src/hdr/hdr_fec.cpp`.

use super::*;

#[test]
fn viterbi_round_trip() {
    let mut n = crate::util::Noise::new(3);
    for c in [CODE_FM, CODE_E1, CODE_E2] {
        let bits: Vec<u8> = (0..500).map(|_| (n.uni() < 0.5) as u8).collect();
        let mut enc = vec![0u8; 1500];
        conv_encode(&c, &bits, &mut enc);
        let soft: Vec<f32> = enc
            .iter()
            .map(|&b| if b != 0 { 1.0 } else { -1.0 } + 0.6 * n.gauss())
            .collect();
        let mut out = vec![0u8; 500];
        Viterbi::default().decode(&c, &soft, &mut out);
        assert_eq!(out, bits);
    }
}

#[test]
fn rs_corrects_four() {
    let mut b = [0u8; 96];
    for (i, v) in b.iter_mut().enumerate() {
        *v = (i * 7 + 3) as u8;
    }
    rs_encode_header(&mut b);
    let good = b;
    b[3] ^= 0x55;
    b[40] ^= 1;
    b[90] ^= 0xFF;
    b[60] ^= 0x10;
    assert_eq!(rs_decode_header(&mut b), Some(4));
    assert_eq!(b, good);
    b[1] ^= 1;
    b[2] ^= 1;
    b[3] ^= 1;
    b[4] ^= 1;
    b[5] ^= 1;
    assert_ne!(rs_decode_header(&mut b).map(|_| b), Some(good));
}

#[test]
fn checksums() {
    let mut f = b"123456789".to_vec();
    append_fcs(&mut f);
    assert_eq!(fcs16(&f), FCS_GOOD);
    let mut bits = [0u8; 80];
    bits[3] = 1;
    put_crc12(&mut bits);
    assert_eq!(crc12(&bits), {
        let mut v = 0u16;
        for i in 0..12 {
            v = (v << 1) | bits[68 + i] as u16;
        }
        v
    });
}
