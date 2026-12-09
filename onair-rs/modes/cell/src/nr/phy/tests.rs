// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn pbch_round_trip_and_raster() {
    for (lmax, idx, hrf) in [(8, 5, false), (4, 2, true), (4, 1, false)] {
        let m = Mib {
            sfn: 517,
            scs30: true,
            k_ssb: 19,
            dmrs_type_a_pos: 3,
            coreset0: 10,
            ss0: 3,
            barred: true,
            intra_freq_resel: false,
            hrf,
            ssb_idx: idx,
            lmax,
        };
        let e = pbch_encode(&m, 345);
        let llr: Vec<f32> = e.iter().map(|&b| if b != 0 { -1.0 } else { 1.0 }).collect();
        let issb = if lmax == 4 {
            idx + 4 * hrf as usize
        } else {
            idx
        };
        let r = pbch_decode(&llr, 345, issb, 8).expect("decode");
        let want_lmax = if lmax == 4 && hrf { 4 } else { 8 };
        assert_eq!(
            r,
            Mib {
                lmax: want_lmax,
                ..m
            }
        );
    }
    assert_eq!(hz_to_gscn(3541.44e6), 7875);
    assert_eq!(gscn_to_hz(7875), 3541.44e6);
    assert_eq!(band_of_gscn(7875, 30), 78);
    let g = hz_to_gscn(2139.85e6);
    assert!((gscn_to_hz(g) - 2139.85e6).abs() < 1.0);
    assert_eq!(band_of_gscn(g, 15), 1);
    let nm = Numerology {
        scs_khz: 30,
        nfft: 256,
    };
    assert_eq!(nm.sym_start(14), 3840);
    assert_eq!(nm.half_len(), 38400);
}
