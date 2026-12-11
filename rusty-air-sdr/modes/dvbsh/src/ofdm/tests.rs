// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn tps_roundtrip_and_permutation() {
    for m in 0..4u8 {
        let h = symbol_permutation(m);
        assert_eq!(h.len(), data_carriers(m));
        let mut s: Vec<u32> = h.to_vec();
        s.sort();
        assert!(s.iter().enumerate().all(|(i, &v)| v as usize == i));
    }
    let p = Params {
        mode: MODE_1K,
        modulation: QAM16,
        hier: 2,
        pat_hp: 8,
        pat_lp: 3,
        cell_id: 0x1234,
        ti: TiConfig {
            common_multiplier: 5,
            late_taps: 24,
            slices: 3,
            slice_distance: 7,
            non_late_increment: 9,
        },
        ..Default::default()
    };
    let mut f = [TpsFrame::default(); 4];
    for (i, t) in f.iter_mut().enumerate() {
        let mut b = tps_bits(&p, i, 2);
        b[20] ^= 1;
        *t = tps_decode(&b, 2).unwrap();
    }
    let (q, sf) = tps_combine(&f).unwrap();
    assert_eq!(sf, 2);
    assert!(q.same_layout(&p));
    assert_eq!(q.cell_id, 0x1234);
}
