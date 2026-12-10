// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn tables_and_coding() {
    let n: Vec<usize> = (0..5).map(|w| info(w).nsd).collect();
    assert_eq!(n, [24, 52, 108, 234, 468]);
    // published S1G rates (one stream, 8 us GI): 1 MHz MCS 0 0.3 Mbit/s, 2 MHz MCS 8 7.8, 16 MHz MCS 9 78
    assert!((data_rate_mbps(W1, 0, 1, false) - 0.3).abs() < 1e-9);
    assert!((data_rate_mbps(W2, 8, 1, false) - 7.8).abs() < 1e-9);
    assert!((data_rate_mbps(W16, 9, 1, false) - 78.0).abs() < 1e-9);
    assert!(!mcs_valid(W2, 9, 1) && mcs_valid(W2, 9, 3));
    let bits: Vec<u8> = scrambler_seq(0x33, 200);
    let llr: Vec<f32> = conv_encode(&[bits.clone(), vec![0; 6]].concat())
        .iter()
        .map(|&b| if b != 0 { 1.0 } else { -1.0 })
        .collect();
    assert_eq!(&viterbi(&llr)[..200], &bits[..]);
    let s = scrambler_seq(0x5D, 100);
    assert_eq!(scrambler_from(&s[..7], 100), s);
    for nb in [1, 2, 4, 6, 8] {
        for v in 0..(1u32 << nb) {
            let b: Vec<u8> = (0..nb).map(|i| (v >> i & 1) as u8).collect();
            let mut l = [0f32; 8];
            demap_qam(map_qam(&b, nb), 0.01, nb, &mut l);
            for i in 0..nb {
                assert_eq!(l[i] > 0.0, b[i] != 0);
            }
        }
    }
    for w in 0..5 {
        let s = Sig {
            w,
            pre: if w == 0 { PRE_1M } else { PRE_SHORT },
            mcs: if w == 0 { 10 } else { 2 },
            len: 77,
            id: 33 * w as u32,
            ..Sig::default()
        };
        assert_eq!(parse_sig(&sig_bits(&s), w, s.pre), Some(s.clone()));
    }
}
