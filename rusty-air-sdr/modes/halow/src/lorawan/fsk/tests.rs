// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn coding_roundtrip() {
    let phy: Vec<u8> = (0..30u8).collect();
    let e = encode(&phy);
    let (p, ok) = decode(&e).unwrap();
    assert!(ok);
    assert_eq!(p, phy);
    let mut bad = e.clone();
    bad[5] ^= 1;
    assert!(!decode(&bad).unwrap().1);
    assert!(decode(&[]).is_none());
    assert!((gauss_pulse(0.0, 1.0) - 0.98).abs() < 0.03);
}
