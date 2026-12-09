// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn prefixes_decode_and_improve() {
    let img = synthetic_picture(160, 120);
    let full = encode_image(&img, 1 << 20, 5);
    let exact = decode_image(&full.bytes, &full.info);
    assert!(psnr_rgb(&img, &exact) > 30.0, "{}", psnr_rgb(&img, &exact));
    let mut last = 0.0;
    for n in [200, 1000, 4000] {
        let e = encode_image(&img, n, 5);
        assert!(e.bytes.len() <= n);
        let p = psnr_rgb(&img, &decode_image(&e.bytes, &e.info));
        assert!(p > last, "{n}: {p}");
        last = p;
        // a prefix of the long stream gives the same picture class
        let q = psnr_rgb(&img, &decode_image(&full.bytes[..n], &full.info));
        assert!(q > 10.0, "{n}: {q}");
    }
    assert!(
        decode_image(
            &[0xFF; 10],
            &StreamInfo {
                w: 0,
                ..StreamInfo::default()
            }
        )
        .rgb
        .is_empty()
    );
}
