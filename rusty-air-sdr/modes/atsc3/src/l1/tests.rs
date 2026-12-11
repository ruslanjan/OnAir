// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::Noise;

fn sample() -> (L1Basic, L1Detail) {
    let b = L1Basic {
        first_sub_fft_size: 0,
        first_sub_guard_interval: 5,
        first_sub_num_ofdm_symbols: 60,
        first_sub_sp_pattern: 4,
        first_sub_sbs_first: 1,
        first_sub_sbs_last: 1,
        time_info_flag: 1,
        ..Default::default()
    };
    let d = L1Detail {
        time_sec: 123456,
        time_msec: 789,
        subframes: vec![L1DetailSubframe {
            frequency_interleaver: 1,
            sbs_null_cells: 16,
            plps: vec![
                L1DetailPlp {
                    id: 0,
                    start: 100,
                    size: 32400,
                    fec_type: 1,
                    modulation: 0,
                    cod: 6,
                    ..Default::default()
                },
                L1DetailPlp {
                    id: 1,
                    start: 40000,
                    size: 64800,
                    fec_type: 1,
                    modulation: 2,
                    cod: 9,
                    ti_mode: 1,
                    cti_depth: 2,
                    cti_start_row: 33,
                    ..Default::default()
                },
            ],
            ..Default::default()
        }],
        bsid: 0x1234,
        ..Default::default()
    };
    (b, d)
}

#[test]
fn detail_syntax_round_trip() {
    let (b, d) = sample();
    let bits = pack_l1_detail(&b, &d, 0);
    assert_eq!(unpack_l1_detail(&b, &bits), Some(d));
}

#[test]
fn protection_round_trip_with_noise() {
    let (mut b, d) = sample();
    let bits = pack_l1_detail(&b, &d, 0);
    b.l1_detail_size_bytes = (bits.len() / 8) as u32;
    let mut nz = Noise::new(3);
    for mode in 1..=5 {
        let mut c = encode_l1_basic(&b, mode).expect("basic");
        assert_eq!(c.len(), l1_basic_cells(mode));
        let s = 0.08;
        for v in c.iter_mut() {
            *v += c32(s * nz.gauss(), s * nz.gauss());
        }
        assert_eq!(
            decode_l1_basic(&c, 2.0 * s * s, mode, &[]),
            Some(b.clone()),
            "basic mode {mode}"
        );
    }
    for mode in 1..=7 {
        let mut c = encode_l1_detail(&bits, mode).expect("detail");
        assert_eq!(c.len(), l1_detail_cells(bits.len() / 8, mode));
        let s = if mode >= 6 { 0.01 } else { 0.02 };
        for v in c.iter_mut() {
            *v += c32(s * nz.gauss(), s * nz.gauss());
        }
        let got = decode_l1_detail(&c, 2.0 * s * s, mode, bits.len() / 8, &[]);
        assert_eq!(got.as_deref(), Some(&bits[..]), "detail mode {mode}");
    }
}
