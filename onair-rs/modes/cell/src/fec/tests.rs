// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn codes_round_trip() {
    let mut rng = crate::util::Rng::new(4);
    let bits: Bits = (0..40).map(|_| (rng.next_u32() & 1) as u8).collect();
    let e = conv_rate_match(&conv_encode(&bits), 120);
    let soft: Vec<f32> = e.iter().map(|&b| if b != 0 { -1.0 } else { 1.0 }).collect();
    assert_eq!(viterbi_tb(&conv_rate_recover(&soft, 40), 40), bits);
    let mut b: Bits = (0..96).map(|_| (rng.next_u32() & 1) as u8).collect();
    append_crc(&mut b, CRC24A, 24, 0);
    assert!(check_crc(&b, CRC24A, 24, 0));
    let k = turbo_size_for(b.len());
    let f = k - b.len();
    let mut c = vec![0u8; f];
    c.extend_from_slice(&b);
    let e = turbo_rate_match(&turbo_encode(&c), k, f, 400, 0);
    let soft: Vec<f32> = e.iter().map(|&x| if x != 0 { -2.0 } else { 2.0 }).collect();
    let mut d = Vec::new();
    turbo_rate_recover(&soft, k, f, 0, &mut d);
    let chk = |o: &[u8]| check_crc(&o[f..], CRC24A, 24, 0);
    assert_eq!(turbo_decode(&d, k, f, 8, Some(&chk)).unwrap()[f..], b[..]);
}
