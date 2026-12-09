// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn rm_roundtrip() {
    for info in [0u16, 1, 0x1234, 0xFFFF, 0x8001, 0x5A5A] {
        for hem in [false, true] {
            let cells = encode_header(info, hem);
            let n0 = vec![0.05f32; cells.len()];
            let (v, m) = decode_header(&cells, &n0, hem);
            assert_eq!(v, info);
            assert!(m > 31.0);
            let hc = header_correlation(&cells, hem);
            assert!(hc > 0.5, "{info} {hem} {hc}");
        }
    }
}

#[test]
fn preamble_cells_cover_block() {
    let mut seen = vec![false; L1_DATA_CELLS];
    for kk in 0..L1_CARRIERS {
        if kk % 6 != 0 {
            seen[preamble_cell_index(kk)] = true;
        }
    }
    assert!(seen.iter().all(|&s| s));
}
