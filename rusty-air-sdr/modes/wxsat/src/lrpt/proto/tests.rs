// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn jpeg_round_trip() {
    let mut px = [[0u8; 112]; 8];
    for (y, row) in px.iter_mut().enumerate() {
        for (x, v) in row.iter_mut().enumerate() {
            *v = test_pixel(0, x + 224, y + 16);
        }
    }
    let u = encode_image_packet(&px, 28, 80, 20000, 36_000_000);
    let s = decode_image_packet(&u).unwrap();
    assert_eq!((s.mcu, s.q, s.ms), (28, 80, 36_000_000));
    let err: i32 = (0..8)
        .flat_map(|y| (0..112).map(move |x| (y, x)))
        .map(|(y, x)| (s.px[y][x] as i32 - px[y][x] as i32).abs())
        .max()
        .unwrap();
    assert!(err <= 6, "{err}");
    assert!(decode_image_packet(&u[..20]).is_none());
}
