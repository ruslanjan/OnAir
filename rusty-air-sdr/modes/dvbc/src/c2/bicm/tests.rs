// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use rusty_air_sdr_mode_dvbt::t2::fec::qam_point;

#[test]
fn constellations_match_t2() {
    for m in 0..4u8 {
        for l in 0..(1u32 << (2 * (m + 1))) {
            let a = cell_point(m, l);
            let b = qam_point(m, false, l as usize);
            assert!((a - b).norm() < 1e-5, "mod {m} label {l}: {a} {b}");
        }
    }
    for m in 4..6u8 {
        let n = 1u32 << (2 * (m + 1));
        let e: f32 = (0..n).map(|l| cell_point(m, l).norm_sqr()).sum::<f32>() / n as f32;
        assert!((e - 1.0).abs() < 1e-3);
    }
}

#[test]
fn blocks_roundtrip_every_modcod() {
    for fec_type in [0u8, 1] {
        for m in 1..=5u8 {
            for cod in 1..=5u8 {
                let f = Fec {
                    fec_type,
                    modulation: m,
                    cod,
                };
                if !mod_cod_valid(&f) {
                    continue;
                }
                let d = dims(&f).unwrap();
                let map = bit_map(&f);
                let mut seen = vec![false; d.n_ldpc];
                for &v in map.iter() {
                    seen[v as usize] = true;
                }
                assert!(seen.iter().all(|&s| s), "{f:?} map");
                let bb: Vec<u8> = (0..d.k_bch).map(|i| ((i * 7 + i / 3) % 2) as u8).collect();
                let cells = encode_block(&f, &bb);
                assert_eq!(cells.len(), d.cells);
                let n0 = vec![1e-4f32; d.cells];
                let mut out = Vec::new();
                let r = decode_block(&f, &cells, &n0, &mut out, 30);
                assert!(r.ok, "{f:?}");
                assert_eq!(out, bb, "{f:?}");
            }
        }
    }
}
