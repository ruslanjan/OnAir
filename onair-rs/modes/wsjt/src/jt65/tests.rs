// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn rs_corrects_errors_and_erasures() {
    let d: [u8; 12] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12];
    let mut cw = rs_encode63(&d);
    // reversed order as the decoder sees it
    cw.reverse();
    let good = cw;
    for i in 0..20 {
        cw[i * 3] ^= 0x15;
    }
    let era: Vec<usize> = (0..10).map(|i| i * 3).collect();
    assert!(rs_decode63(&mut cw, &era).is_some());
    assert_eq!(cw, good);
}
