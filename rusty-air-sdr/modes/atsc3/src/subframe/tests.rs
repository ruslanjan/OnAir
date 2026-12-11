// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn symbols_round_trip() {
    for (sp, sbs) in [(4usize, true), (1, false), (11, true)] {
        let s = SubframeParams {
            sp_pattern: sp,
            sbs_first: sbs,
            sbs_last: sbs,
            num_symbols: 6,
            sbs_null_cells: 16,
            guard: 1024,
            fi_offset: 1,
            ..Default::default()
        };
        let n = total_cells(&s, 0);
        let cells: Vec<C32> = (0..n)
            .map(|i| {
                c32(
                    if i % 3 == 0 { 0.7 } else { -0.7 },
                    if i % 5 < 2 { 0.7 } else { -0.7 },
                )
            })
            .collect();
        let x = modulate_subframe(&s, &cells);
        let r = demodulate_subframe(&s, &x).expect("demod");
        assert_eq!(r.cells.len(), n);
        let err: f32 = r
            .cells
            .iter()
            .zip(&cells)
            .map(|(a, b)| (a - b).norm_sqr())
            .sum::<f32>()
            / n as f32;
        assert!(err < 1e-6, "sp {sp}: {err}");
    }
}
