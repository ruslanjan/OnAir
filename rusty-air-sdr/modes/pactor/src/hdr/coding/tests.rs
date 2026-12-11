// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn coding_roundtrip_and_tables() {
    let mut rng = rusty_air_sdr_mode_hfutil::common::Rng::new(3);
    for (bps, frames) in [(3200, 1), (4800, 3), (9600, 1), (8000, 9), (12800, 1)] {
        let k = input_bits(bps, frames);
        let inp: Vec<u8> = (0..k).map(|_| (rng.next_u64() & 1) as u8).collect();
        let e = encode_block(&inp, bps, frames);
        assert_eq!(e.len(), interleaver_bits(bps, frames));
        let mut s: Vec<f32> = e.iter().map(|&b| if b != 0 { -1.0 } else { 1.0 }).collect();
        if bps != 12800 {
            s[17] = -s[17];
        }
        assert_eq!(decode_block(&s, bps, frames), inp, "{bps} {frames}");
        assert_eq!(from_d(d_values(bps, frames)), Some((bps, frames)));
    }
    assert_eq!(bits_per_symbol(6400), 4);
    assert!(!valid(12800, 3));
}
