// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn coding_round_trips() {
    let mut m = [0x2Bu8; 23];
    m[0] = 0x49;
    m[1] = 0x06;
    m[2] = 0x1B;
    let c = xcch_encode(&m);
    let b = xcch_interleave(&c);
    let mut soft = [[0f32; 114]; 4];
    for k in 0..4 {
        for i in 0..114 {
            soft[k][i] = if b[k][i] != 0 { -4.0 } else { 4.0 };
        }
    }
    soft[1][7] = -soft[1][7];
    assert_eq!(xcch_decode(&xcch_deinterleave(&soft)), Some(m));
    let sc = sch_encode(13, 123_456);
    let mut l78 = [0f32; 78];
    for i in 0..78 {
        l78[i] = if sc[i] != 0 { -4.0 } else { 4.0 };
    }
    let (bsic, f) = sch_decode(&l78).unwrap();
    assert_eq!(bsic, 13);
    // the SCH only carries T3' (multiple of 10 + 1)
    assert_eq!(f % 51, 1 + 10 * ((123_456 % 51 - 1) / 10));
}
