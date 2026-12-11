// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Decoding uses the `hayro-jpeg2000` crate (pure safe Rust, Apache-2.0 OR MIT, built without its SIMD
// feature, so no `unsafe` anywhere). The C++ app decodes GK-2A with its own decoder
// (core/src/image/j2k.cpp) and FY-4 with OpenJPEG; both are replaced by the crate here.
//
// The test encoder is a port of `encodeLossless` in core/src/image/j2k.cpp (written from the standard):
// one tile, one component, reversible 5/3, 64 x 64 code-blocks, one layer, LRCP. The test signals of
// GK-2A and FY-4 send their pictures with it.

use super::*;

fn picture(w: usize, h: usize, prec: u32) -> Vec<u16> {
    let mx = (1u32 << prec) - 1;
    (0..w * h)
        .map(|i| {
            let (x, y) = ((i % w) as f64, (i / w) as f64);
            let v = 0.5 + 0.4 * (x * 0.21 + (y * 0.13).sin() * 2.0).sin() * (y * 0.17).cos();
            ((v * mx as f64) as u32 + (i as u32 * 7) % 5).min(mx) as u16
        })
        .collect()
}

#[test]
fn lossless_round_trip() {
    for &(w, h, prec, levels) in &[
        (128, 24, 10, 3),
        (96, 48, 12, 4),
        (70, 33, 8, 2),
        (5, 3, 8, 0),
        (200, 130, 16, 5),
    ] {
        let p = picture(w, h, prec);
        let cs = encode_lossless(&p, w, h, prec, levels);
        assert!(!cs.is_empty());
        let d = decode(&cs).unwrap_or_else(|| panic!("{w}x{h} {prec} bit not decoded"));
        assert_eq!((d.width, d.height, d.precision), (w, h, prec));
        assert_eq!(d.pix, p, "{w}x{h} {prec} bit {levels} levels");
    }
}

#[test]
fn damaged_streams_do_not_panic() {
    let p = picture(64, 64, 10);
    let cs = encode_lossless(&p, 64, 64, 10, 3);
    let mut s = 0x1234_5678u32;
    for cut in [0, 2, 10, 50, cs.len() / 2, cs.len() - 3] {
        let _ = decode(&cs[..cut]);
    }
    for _ in 0..200 {
        let mut c = cs.clone();
        for _ in 0..8 {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            let i = s as usize % c.len();
            c[i] ^= (s >> 8) as u8;
        }
        let _ = decode(&c);
    }
    assert!(decode(&[]).is_none());
    assert!(encode_lossless(&p, 0, 64, 10, 3).is_empty());
}
