// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Each frame follows the layout documented in the rtl_433 file (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>),
// or the other source, named beside its decoder. Port of core/src/ism/ism_gen.cpp.

//! Encoders of the tyre pressure sensors and remotes.

use super::*;

/// The pulse train of `Tx::Schrader`.
pub(super) fn enc_schrader(k: i32) -> Train {
    let (id, flags) = (0x1A2B3C4u32, 0x0Bu8);
    let mut b = [
        0xF0 | (flags >> 4),
        ((flags & 0xf) << 4) | (id >> 24) as u8,
        (id >> 16) as u8,
        (id >> 8) as u8,
        id as u8,
        (92 + (k % 2)) as u8,
        75,
        0,
    ];
    b[7] = crc8(&b[..7], 0x07, 0xf0);
    let mut raw = Bitv::new();
    put_str(&mut raw, "0111");
    put_bytes(&mut raw, &b);
    mc_zero(&raw, 120.0)
}

/// The pulse train of `Tx::Ev1527`.
pub(super) fn enc_ev1527(_k: i32) -> Train {
    let code: u32 = 0x5A3C81;
    let mut w = Vec::new();
    for r in 0..6 {
        for i in (0..24).rev() {
            w.push(if (code >> i) & 1 != 0 {
                (1404.0, 464.0)
            } else {
                (464.0, 1404.0)
            });
        }
        w.push((464.0, if r == 5 { 30000.0 } else { 14000.0 }));
    }
    ook(&w)
}

/// The pulse train of `Tx::Toyota`.
pub(super) fn enc_toyota(k: i32) -> Train {
    let id: u32 = 0xA1B2C3D4;
    let pr = 156 + (k % 2) as u32;
    let te = 62u32;
    let mut b = [
        (id >> 24) as u8,
        (id >> 16) as u8,
        (id >> 8) as u8,
        id as u8,
        (pr >> 1) as u8,
        (((pr & 1) << 7) | (te >> 1)) as u8,
        ((te & 1) << 7) as u8,
        (pr ^ 0xff) as u8,
        0,
        0,
    ];
    b[8] = crc8(&b[..8], 0x07, 0x80);
    let mut raw = Bitv::new();
    put_str(&mut raw, "01010101001111");
    diff_mc(&mut raw, &b, 76, 1);
    nrz(&raw, 52.0, true, 150.0)
}

/// The pulse train of `Tx::Renault`.
pub(super) fn enc_renault(k: i32) -> Train {
    let pr = 333 + (k % 2);
    let mut b = [
        ((0x34 << 2) | (pr >> 8)) as u8,
        (pr & 0xff) as u8,
        48,
        0xEE,
        0xFF,
        0xC0,
        0xff,
        0xff,
        0,
    ];
    b[8] = crc8(&b[..8], 0x07, 0x00);
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xaa, 0xaa, 0xaa, 0xa9]);
    mc_pairs(&mut v, &b, 72);
    put_bytes(&mut v, &[0xaa]);
    nrz(&inv(&v), 52.0, true, 150.0)
}

/// The pulse train of `Tx::Ford`.
pub(super) fn enc_ford(k: i32) -> Train {
    let mut b = [0x12, 0xAB, 0x34, 0xCD, (140 + (k % 2)) as u8, 76, 0x05, 0];
    b[7] = b[..7].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xaa, 0xaa, 0xaa, 0xa9]);
    mc_pairs(&mut v, &b, 64);
    put_bytes(&mut v, &[0xaa]);
    nrz(&inv(&v), 52.0, true, 150.0)
}
