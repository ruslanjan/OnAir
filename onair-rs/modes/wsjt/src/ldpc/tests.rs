// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn ldpc174_encode_decode() {
    let b = crate::msg77::pack77("CQ K1ABC FN42").unwrap();
    let cw = encode174(&b);
    assert!(check_crc14(&cw));
    let llr: Vec<f32> = cw
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            if i % 17 == 3 {
                -1.0
            } else if v != 0 {
                2.0
            } else {
                -2.0
            }
        })
        .collect();
    // fix the flipped sign for the bits that are 0 (only the 1s were flipped)
    let llr: Vec<f32> = llr
        .iter()
        .zip(cw.iter())
        .enumerate()
        .map(|(i, (&l, &v))| if i % 17 == 3 && v == 0 { 1.0 } else { l })
        .collect();
    let mut out = [0u8; N];
    assert_eq!(bp174(&llr, 40, &mut out), 0);
    assert_eq!(out, cw);
    let mut out2 = [0u8; N];
    assert!(osd174(&llr, 10, &mut out2, None));
    assert_eq!(out2, cw);
}

#[test]
fn other_codes_encode_decode() {
    for t in [&LDPC240_101, &LDPC240_74, &LDPC128_90] {
        let msg: Vec<u8> = (0..t.k).map(|i| ((i * 7 + 3) % 5 == 0) as u8).collect();
        let cw = t.encode(&msg);
        let llr: Vec<f32> = cw
            .iter()
            .enumerate()
            .map(|(i, &v)| {
                let s = if v != 0 { 3.0 } else { -3.0 };
                if i % 23 == 5 { -s * 0.3 } else { s }
            })
            .collect();
        let mut out = vec![0u8; t.n];
        assert_eq!(t.bp(&llr, 50, &mut out), 0);
        assert_eq!(out, cw);
        let mut o2 = vec![0u8; t.n];
        let want = cw.clone();
        assert!(t.osd(&llr, 1, &mut o2, &|c: &[u8]| c == want.as_slice()));
    }
}
