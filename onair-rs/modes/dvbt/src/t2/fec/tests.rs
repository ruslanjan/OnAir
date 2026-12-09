// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn interleavers_invert() {
    for f in [
        PlpFec {
            short: false,
            rate: 2,
            modulation: 2,
            rotation: true,
        },
        PlpFec {
            short: true,
            rate: 3,
            modulation: 3,
            rotation: false,
        },
        PlpFec {
            short: false,
            rate: 1,
            modulation: 1,
            rotation: false,
        },
    ] {
        let d = dims(&f).unwrap();
        let map = bit_map(&f);
        let mut seen = vec![false; d.n_ldpc];
        for &m in map.iter() {
            assert!(!seen[m as usize]);
            seen[m as usize] = true;
        }
        for ti in [0usize, 1, 3] {
            let blocks = 7;
            let input: Vec<u32> = (0..(blocks * d.cells_per_block) as u32).collect();
            let mut il = Vec::new();
            cell_interleave(&f, blocks, ti, &input, &mut il);
            let mut back = Vec::new();
            let mut buf = Vec::new();
            cell_deinterleave(&f, blocks, ti, &il, &mut back, &mut buf);
            assert_eq!(back, input, "{f:?} ti {ti}");
        }
    }
}

#[test]
fn demap_signs() {
    for m in 0..4u8 {
        for rot in [false, true] {
            let f = PlpFec {
                short: true,
                rate: 0,
                modulation: m,
                rotation: rot,
            };
            let bits = 2 * (m as usize + 1);
            let n = 1usize << bits;
            let labels: Vec<u16> = (0..n as u16).collect();
            let mut cells = Vec::new();
            qam_map_block(&f, &labels, &mut cells);
            let n0 = vec![0.01f32; n];
            let mut llr = vec![0f32; n * bits];
            qam_demap_block(&f, &cells, &n0, &mut llr, None);
            for (c, &l) in labels.iter().enumerate() {
                for b in 0..bits {
                    let bit = (l >> (bits - 1 - b)) & 1;
                    let v = llr[c * bits + b];
                    assert!(
                        if bit == 0 { v > 0.0 } else { v < 0.0 },
                        "m {m} rot {rot} label {l} bit {b}"
                    );
                }
            }
        }
    }
}
