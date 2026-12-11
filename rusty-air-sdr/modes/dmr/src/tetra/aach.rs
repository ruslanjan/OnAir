// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Soft decoding of the access assignment channel: the 30 soft bits are compared with all 16384 code words of the
//! (30,14) Reed-Muller code and the likeliest is taken when it is likely enough against all the others together. The
//! algebraic decoder (`phy::rm3014_decode`) corrects three wrong bits and does not know which bits were weak; this one
//! reads about 1.5 dB lower and is wrong less often.

use super::phy::{descramble, rm3014_encode};
use std::sync::OnceLock;

/// The probability that the chosen code word must have.
const SURE: f32 = 0.98;

fn words() -> &'static [u32] {
    static W: OnceLock<Vec<u32>> = OnceLock::new();
    W.get_or_init(|| (0..1u16 << 14).map(rm3014_encode).collect())
}

/// The 14 bits of the access assignment from the 30 soft bits (> 0 is a 1, log-likelihood ratios) of the broadcast
/// block.
pub(super) fn decode_aach_soft(llr30: &[f32], scr: u32) -> Option<u16> {
    let mut l = [0f32; 30];
    l.copy_from_slice(&llr30[..30]);
    descramble(&mut l, scr);
    // the metric of every value of each 10 bits of a code word (the first sent bit is bit 29)
    let mut part = [[0f32; 1024]; 3];
    for (c, t) in part.iter_mut().enumerate() {
        for (v, m) in t.iter_mut().enumerate() {
            let mut a = 0.0;
            for b in 0..10 {
                let x = 0.5 * l[10 * c + b].clamp(-30.0, 30.0);
                a += if (v >> (9 - b)) & 1 != 0 { x } else { -x };
            }
            *m = a;
        }
    }
    let metric = |w: u32| {
        part[0][(w >> 20) as usize]
            + part[1][((w >> 10) & 1023) as usize]
            + part[2][(w & 1023) as usize]
    };
    let (mut best, mut top) = (0u32, f32::MIN);
    for &w in words() {
        let m = metric(w);
        if m > top {
            top = m;
            best = w;
        }
    }
    // the others together, as a share of the best (those far below it do not count)
    let mut rest = 0f32;
    for &w in words() {
        let d = metric(w) - top;
        if d > -9.0 && w != best {
            rest += d.exp();
        }
    }
    (1.0 / (1.0 + rest) >= SURE).then_some((best >> 16) as u16)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::Rng;
    use crate::tetra::phy::{decode_aach, encode_aach, scrambler_init};

    #[test]
    fn weak_wrong_bits() {
        let scr = scrambler_init(901, 16, 5);
        let aa = 0x2B41 & 0x3FFF;
        let mut l: Vec<f32> = encode_aach(aa, scr)
            .iter()
            .map(|&b| if b != 0 { 6.0 } else { -6.0 })
            .collect();
        // five bits wrong but weak: too many for the algebraic decoder
        for i in [1, 8, 13, 22, 27] {
            l[i] = -0.1 * l[i];
        }
        assert_ne!(decode_aach(&l, scr), Some(aa));
        assert_eq!(decode_aach_soft(&l, scr), Some(aa));
    }

    #[test]
    fn noise_gives_nothing() {
        let scr = scrambler_init(901, 16, 5);
        let mut rng = Rng::new(2);
        let mut read = 0;
        for _ in 0..300 {
            let l: Vec<f32> = (0..30).map(|_| 2.0 * rng.gauss()).collect();
            read += usize::from(decode_aach_soft(&l, scr).is_some());
        }
        assert!(read <= 3, "{read} of 300");
    }
}
