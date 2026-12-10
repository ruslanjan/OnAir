// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn interleaver_is_a_permutation() {
    for (fft, cred) in [(8192, 0), (16384, 2), (32768, 4)] {
        let nd = num_carriers(fft, cred) - 300;
        for l in 0..3 {
            let h = frequency_interleaver(fft, nd, l);
            assert_eq!(h.len(), nd);
            let mut s: Vec<u32> = h.to_vec();
            s.sort_unstable();
            assert!(s.iter().enumerate().all(|(i, &v)| v as usize == i));
        }
    }
}

#[test]
fn preamble_symbol_round_trip() {
    let p = preamble_params(10).expect("params");
    assert_eq!(
        (p.fft_size, p.guard, p.dx, p.l1_basic_mode),
        (8192, 512, 6, 1)
    );
    let nd = preamble_data_carriers(&p, 4);
    let cells: Vec<C32> = (0..nd)
        .map(|i| {
            let s = std::f32::consts::FRAC_1_SQRT_2;
            c32(
                if i % 3 == 0 { s } else { -s },
                if i % 7 < 3 { s } else { -s },
            )
        })
        .collect();
    let x = modulate_preamble_symbol(&p, 4, 0, &cells);
    let r = demodulate_preamble_symbol(&p, 4, 0, &x).expect("demod");
    let err: f32 = r
        .cells
        .iter()
        .zip(&cells)
        .map(|(a, b)| (a - b).norm_sqr())
        .sum::<f32>()
        / nd as f32;
    assert!(err < 1e-6, "{err}");
}
