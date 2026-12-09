// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn tmcc_code_and_correction() {
    let p = Params {
        partial: true,
        layer: [
            Layer::new(1, QPSK, R23, 2),
            Layer::new(12, QAM64, R34, 1),
            Layer::default(),
        ],
        ..Params::default()
    };
    let info = tmcc_pack(&tmcc_from_params(&p));
    let fb = tmcc_frame_bits(&info, true, false);
    let mut w = [0u8; 184];
    w.copy_from_slice(&fb[20..]);
    assert!(tmcc_valid(&w));
    let t = tmcc_unpack(&w[..102]);
    assert_eq!(
        params_from_tmcc(&t, &Params::default()).unwrap(),
        Params { ..p }
    );
    // four errors on the least reliable bits are corrected
    let mut rel = [1.0f32; 184];
    for &k in &[3usize, 50, 120, 170] {
        w[k] ^= 1;
        rel[k] = 0.1;
    }
    assert!(!tmcc_valid(&w));
    assert!(tmcc_correct(&mut w, &rel));
    assert_eq!(&w[..], &fb[20..]);
}

#[test]
fn demap_signs() {
    for m in [QPSK, QAM16, QAM64] {
        let n = bits_per_cell(m);
        for lab in 0..(1u32 << n) {
            let z = map_label(m, lab);
            let mut l = vec![0f32; n];
            demap_cells(m, &[z], &[0.01], &mut l);
            for (i, v) in l.iter().enumerate() {
                let bit = (lab >> (n - 1 - i)) & 1;
                assert_eq!(*v < 0.0, bit == 1, "mod {m} label {lab} bit {i}");
            }
        }
    }
}

#[test]
fn layouts() {
    let p = Params {
        partial: true,
        layer: [
            Layer::new(1, QPSK, R23, 2),
            Layer::new(12, QAM64, R34, 1),
            Layer::default(),
        ],
        ..Params::default()
    };
    assert!(p.valid());
    assert_eq!(
        packets_per_frame(3, &p.layer[1]),
        12 * 384 * 204 * 6 * 3 / 4 / 1632
    );
    assert_eq!(prbs_w(3, 0).len(), 432);
}
