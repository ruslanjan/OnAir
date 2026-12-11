// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
#[test]
fn fsk_alone() {
    let rate = 4e6;
    let phy: Vec<u8> = (0..20u8).collect();
    let bits = frame_bits(&phy, 0x55);
    let mut x = vec![Complex32::default(); 20000];
    x.extend(modulate_fsk(
        &bits,
        BIT_RATE,
        DEVIATION_HZ,
        rate,
        500e3,
        1.0,
        0.0,
        0.0,
        0.3,
        0.0,
    ));
    x.extend(vec![Complex32::default(); 20000]);
    let mut rx = Receiver::new(rate, &[500e3]);
    let mut out = Vec::new();
    for c in x.chunks(4096) {
        rx.feed(c, &mut out);
    }
    assert_eq!(out.len(), 1);
}
