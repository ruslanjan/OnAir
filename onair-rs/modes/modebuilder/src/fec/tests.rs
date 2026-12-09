// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn reed_solomon_corrects() {
    let rs = ReedSolomon::new(8, 0x11D, 255, 223, 0, 1);
    assert!(rs.valid());
    let data: Vec<u32> = (0..40).map(|i| (i * 37 + 5) & 255).collect();
    let cw = rs.encode(&data);
    let mut bad = cw.clone();
    for i in 0..16 {
        bad[i * 4] ^= 0x5A;
    }
    assert_eq!(rs.decode(&mut bad), Some(16));
    assert_eq!(bad, cw);
    for i in 0..17 {
        bad[i * 3] ^= 0x33;
    }
    assert_ne!(rs.decode(&mut bad).map(|_| bad.clone()), Some(cw.clone()));
    // CCSDS-like parameters (fcr 112, prim 11), GF(16)
    let rs = ReedSolomon::new(8, 0x187, 255, 223, 112, 11);
    assert!(rs.valid());
    let rs4 = ReedSolomon::new(4, 0x13, 15, 9, 1, 1);
    let cw = rs4.encode(&[1, 2, 3, 4, 5, 6, 7, 8, 9]);
    let mut b = cw.clone();
    b[0] ^= 3;
    b[10] ^= 9;
    b[14] ^= 1;
    assert_eq!(rs4.decode(&mut b), Some(3));
    assert_eq!(b, cw);
    assert!(!ReedSolomon::new(8, 0x100, 255, 223, 0, 1).valid());
}
