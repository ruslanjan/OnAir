// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::Rng;

#[test]
fn prbs_start() {
    // Table 26: the first 16 bits
    let mut b = [0u8; 16];
    prbs(&mut b);
    assert_eq!(b, [0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 0]);
}

#[test]
fn crc_values() {
    assert_eq!(crc16_bytes(b"123456789"), 0xD64E);
}

#[test]
fn mlc_round_trip_with_noise() {
    let mut rng = Rng::new(3);
    for (levels, rates) in [
        (1, [r(1, 2); 3]),
        (2, [r(1, 2), r(3, 4), r(1, 2)]),
        (3, [r(1, 3), r(2, 3), r(4, 5)]),
    ] {
        let code = MlcCode::new(&MlcParams {
            levels,
            rate: rates,
            n2: 600,
            fac: false,
        });
        let u: Vec<u8> = (0..code.info_bits())
            .map(|_| (rng.next_u64() & 1) as u8)
            .collect();
        let mut cells = vec![Complex32::default(); 600];
        code.encode(&u, &mut cells);
        let sig = 0.12 / levels as f32;
        for c in cells.iter_mut() {
            *c += Complex32::new(rng.gauss() as f32 * sig, rng.gauss() as f32 * sig);
        }
        let mut d = vec![0u8; code.info_bits()];
        code.decode(&cells, &vec![1.0; 600], &mut d, 2);
        assert_eq!(u, d, "levels {levels}");
    }
}
