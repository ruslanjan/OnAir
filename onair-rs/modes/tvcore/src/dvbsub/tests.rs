// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn display_roundtrip() {
    let bmp: Vec<Vec<u8>> = (0..10)
        .map(|y| (0..40).map(|x| ((x + y) % 7 == 0) as u8).collect())
        .collect();
    let pes = display_set_pes(1, 0, 5.0, 100, 400, &bmp);
    let mut d = DvbSubDecoder::new(0x300, 1, 1);
    d.feed_pes(&pes);
    assert_eq!(d.displays(), 1);
    assert!(d.display_at(4.0).is_none());
    let s = d.display_at(5.5).unwrap();
    assert_eq!(s.regions.len(), 1);
    let r = &s.regions[0];
    assert_eq!((r.x, r.y, r.w, r.h), (100, 400, 40, 10));
    for (y, row) in bmp.iter().enumerate() {
        for (x, &v) in row.iter().enumerate() {
            let a = r.rgba[(y * 40 + x) * 4 + 3];
            assert_eq!(a > 128, v == 1, "pixel {x},{y}");
        }
    }
    assert_eq!(s.composite().len(), 720 * 576 * 4);
    // an empty page clears (after the minimum show time)
    let mut clear = DvbSubDecoder::new(0x300, 1, 1);
    clear.feed_pes(&pes);
    clear.feed_pes(&display_set_pes(1, 1, 6.0, 0, 0, &[]));
    assert!(clear.display_at(5.1).is_some());
    assert!(clear.display_at(6.2).is_some()); // still within 1.5 s of first being shown
    assert!(clear.display_at(7.0).is_none());
}
