// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::picture::{Pattern, draw_test_card};

pub(crate) fn config(w: usize, h: usize, bitrate: f64, intra_only: bool) -> EncoderConfig {
    EncoderConfig {
        width: w,
        height: h,
        rate_code: (3, 0, 0),
        fps: 25.0,
        bitrate,
        gop_frames: 25,
        intra_only,
    }
}

/// A picture with detail everywhere (so every code of the coefficient table is used).
pub(crate) fn noisy(w: usize, h: usize, seed: u32) -> Yuv {
    let mut f = Yuv::new(w, h);
    draw_test_card(&mut f, seed, 25.0, Pattern::TestCard);
    let mut s = seed.wrapping_mul(2654435761).wrapping_add(12345);
    let mut rnd = move || {
        s = s.wrapping_mul(1664525).wrapping_add(1013904223);
        (s >> 24) as i32
    };
    for (i, p) in f.y.iter_mut().enumerate() {
        let amp = 1 + (i / 97) % 64;
        *p = (*p as i32 + rnd() % amp as i32 - amp as i32 / 2).clamp(16, 235) as u8;
    }
    f
}

#[test]
fn start_codes_and_sizes() {
    let mut e = Encoder::new(config(352, 288, 2e6, false));
    let f = noisy(352, 288, 1);
    let a = e.encode(&f);
    assert!(a.key && a.data.starts_with(&[0, 0, 1, 0xB3]));
    // 352 x 288 in the sequence header
    assert_eq!(&a.data[4..7], &[0x16, 0x01, 0x20]);
    // one slice start code per macroblock row
    let slices = a
        .data
        .windows(4)
        .filter(|w| w[..3] == [0, 0, 1] && (1..=0xAF).contains(&w[3]))
        .count();
    assert_eq!(slices, 18);
    // the same picture again: a P-picture that sends nothing
    let b = e.encode(&f);
    assert!(!b.key && b.data.starts_with(&[0, 0, 1, 0]));
    assert!(b.data.len() < 18 * 8 + 32, "{}", b.data.len());
}

#[test]
fn keeps_to_the_bitrate() {
    for intra_only in [false, true] {
        let mut e = Encoder::new(config(352, 288, 600e3, intra_only));
        let mut bytes = 0;
        for n in 0..100 {
            bytes += e.encode(&noisy(352, 288, n)).data.len();
            assert!(
                e.backlog <= 600e3 * BUFFER_SECONDS + 1.0,
                "backlog {}",
                e.backlog
            );
        }
        let rate = bytes as f64 * 8.0 / 4.0;
        assert!(rate < 600e3 * 1.15 && rate > 600e3 * 0.5, "{rate}");
    }
}

#[test]
fn far_too_low_a_bitrate_repeats_pictures() {
    let mut e = Encoder::new(config(352, 288, 70e3, true));
    let mut repeated = 0;
    for n in 0..50 {
        repeated += e.encode(&noisy(352, 288, n)).repeated as u32;
    }
    assert!(repeated > 25, "{repeated}");
    assert!(e.backlog <= 70e3 * BUFFER_SECONDS + 1.0);
}

#[test]
fn a_still_picture_uses_the_row_cache() {
    let mut e = Encoder::new(config(352, 288, 1e6, true));
    let f = noisy(352, 288, 3);
    let mut last = Vec::new();
    for _ in 0..12 {
        last = e.encode(&f).data;
    }
    // the level has settled: the slices of the next picture are the same and come from the cache
    let level = e.level_p;
    let again = e.encode(&f);
    assert_eq!(again.level, level);
    assert_eq!(again.data.len(), last.len());
    assert_eq!(again.data[32..], last[32..]);
    assert!(
        e.cache
            .iter()
            .all(|c| c.as_ref().is_some_and(|c| c.level == level))
    );
}

#[test]
fn table_sizes() {
    assert_eq!(vlc::short_codes(), 47);
    let mut w = BitWriter::default();
    vlc::put_increment(&mut w, 34);
    vlc::put_increment(&mut w, 33);
    w.align();
    // escape (0000 0001 000) + 1, then 0000 0011 000
    assert_eq!(w.buf, [0b0000_0001, 0b0001_0000, 0b0011_0000]);
}

#[test]
#[ignore]
fn trace() {
    for (rate, still) in [(1e6, true), (1e6, false)] {
        let mut e = Encoder::new(config(352, 288, rate, false));
        for n in 0..40 {
            let r = e.encode(&noisy(352, 288, if still { 3 } else { n }));
            eprintln!(
                "{n}: level {} bits {} rep {} backlog {:.0}",
                r.level,
                r.data.len() * 8,
                r.repeated,
                e.backlog
            );
        }
    }
}
