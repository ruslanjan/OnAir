// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::Noise;

#[test]
fn constellations_have_unit_power() {
    for eta in [4usize, 6, 8, 10, 12] {
        for r in 2..=13 {
            let p = build_points(eta, r);
            let pw: f32 = p.iter().map(|v| v.norm_sqr()).sum::<f32>() / p.len() as f32;
            assert!((pw - 1.0).abs() < 0.02, "eta {eta} rate {r}: {pw}");
        }
    }
}

#[test]
fn every_modulation_round_trips() {
    let mut nz = Noise::new(9);
    let cases = [
        (64800, 8, 2, 0u8),
        (64800, 6, 4, 0),
        (16200, 10, 6, 0),
        (64800, 9, 8, 1),
        (64800, 11, 10, 2),
        (64800, 12, 12, 0),
        (16200, 3, 2, 0),
        (64800, 4, 4, 0),
    ];
    for (n, r, eta, outer) in cases {
        let b = Bicm::new(BicmConfig {
            n_inner: n,
            rate15: r,
            bits_per_cell: eta,
            outer,
        })
        .unwrap_or_else(|| panic!("{n} {r} {eta}"));
        let payload: Vec<u8> = (0..b.k_payload())
            .map(|_| (nz.next_u64() & 1) as u8)
            .collect();
        let mut cells = b.encode(&payload);
        assert_eq!(cells.len(), b.cells());
        let sigma = 0.02f32;
        for c in cells.iter_mut() {
            *c += c32(sigma * nz.gauss(), sigma * nz.gauss());
        }
        let out = b.decode(&cells, 2.0 * sigma * sigma, &[]);
        assert_eq!(out.as_deref(), Some(&payload[..]), "{n} {r} {eta}");
    }
}
