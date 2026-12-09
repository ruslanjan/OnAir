// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn code_corrects_two_errors() {
    let v = encode(0x7FFF, 123, -45, 678);
    assert_eq!(syndrome(v), 0);
    let d = decode_vector(v, 0);
    assert_eq!((d.cyc, d.h, d.n, d.w), (0x7FFF, 123, -45, 678));
    for (a, b) in [(0, 5), (13, 63), (40, 41), (2, 2)] {
        let mut e = v ^ (1u64 << a) ^ (1u64 << b);
        let r = correct(&mut e);
        assert_eq!(e, v, "bits {a} {b}");
        assert!(r.is_some());
    }
    // bit 27 (counted from the first sent, bit 36 of the word) is outside the code
    let mut x = v ^ (1u64 << 36);
    assert_eq!(correct(&mut x), Some(0));
    // three errors: either refused or repaired to another code word, never left with a syndrome
    let mut y = v ^ 0b10101;
    if correct(&mut y).is_some() {
        assert_eq!(syndrome(y), 0);
    }
    assert_eq!(sign_mag(0x805), -5);
}

#[test]
fn decoder_follows_blocks_in_either_polarity() {
    for inv in [false, true] {
        let mut d = HxvDecoder::new();
        for _ in 0..5 {
            d.push_bit(1);
        }
        for vi in 0..40u64 {
            let pos = vi % 18;
            let cyc = match pos {
                0 => 0x7FFF,
                1 => (2 << 12) | 340,
                _ => {
                    let g = ((pos - 2) / 4) as u16;
                    let k = (pos - 2) % 4;
                    if k == 0 { ((8 + g) << 8) | 40 } else { 0x1234 }
                }
            };
            let v = encode(cyc, (vi % 7) as i32 * 10 - 30, 5, -5);
            for i in (0..64).rev() {
                let b = ((v >> i) & 1) as u8;
                d.push_bit(if inv { b ^ 1 } else { b });
            }
        }
        assert!(d.locked());
        assert_eq!(d.inverted(), inv);
        assert!(d.blocks >= 2, "{}", d.blocks);
        assert!(d.system().have[2] && !d.system().have[1]);
        assert!(d.spectrum()[8].valid && d.spectrum()[11].valid);
        let done = d.take_done();
        assert!(!done.is_empty() && done[0].block == 2 && done[0].spec == vec![8, 9, 10, 11]);
    }
}
