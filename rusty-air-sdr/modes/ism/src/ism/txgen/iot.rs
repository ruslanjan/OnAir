// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Each frame follows the layout documented in the rtl_433 file (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>),
// or the other source, named beside its decoder. Port of core/src/ism/ism_gen.cpp.

//! Encoders of the smart-home protocols: KNX RF, HomeMatic, EnOcean, DASH7 and Z-Wave.

use super::*;

/// The pulse train of `Tx::KnxRf`.
pub(super) fn enc_knx_rf(k: i32) -> Train {
    let mut f = [0u8; 25];
    f[..10].copy_from_slice(&[20, 0x44, 0xFF, 0x03, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05]);
    let blk = [
        0x29,
        0x11,
        0x03,
        0x0A,
        0x07,
        0x80 | 0x30 | 3,
        0x00,
        0x80,
        (k & 0xff) as u8,
        0x12,
        0x34,
    ];
    let c = !crc16(&f[..10], 0x3D65, 0);
    f[10] = (c >> 8) as u8;
    f[11] = c as u8;
    f[12..23].copy_from_slice(&blk);
    let c = !crc16(&f[12..23], 0x3D65, 0);
    f[23] = (c >> 8) as u8;
    f[24] = c as u8;
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0x55, 0x55, 0x55, 0x55, 0x54, 0x76, 0x96]);
    mc_pairs(&mut v, &f, 25 * 8);
    nrz(&v, 30.52, true, 120.0)
}

/// The pulse train of `Tx::HomeMatic`.
pub(super) fn enc_home_matic(k: i32) -> Train {
    let t = 195 + (k % 2);
    let m = [
        14,
        0x40 + (k & 0x3f) as u8,
        0x84,
        0x70,
        0x1A,
        0x2B,
        0x3C,
        0,
        0,
        0,
        (t >> 8) as u8,
        t as u8,
        56,
        0,
        0,
    ];
    let mut e = hm_scramble(&m);
    let c = crc16(&e, 0x8005, 0xFFFF);
    e.push((c >> 8) as u8);
    e.push(c as u8);
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xAA, 0xAA, 0xAA, 0xAA, 0xE9, 0xCA]);
    put_bytes(&mut v, &e);
    nrz(&v, 100.08, true, 200.0)
}

/// The pulse train of `Tx::EnOcean`.
pub(super) fn enc_en_ocean(k: i32) -> Train {
    let mut t = [
        0xA5,
        0x00,
        0x80 + (k % 2) as u8,
        100 + (k % 4) as u8,
        0x08,
        0x01,
        0x80,
        0x12,
        0x34,
        0x01,
        0,
    ];
    t[10] = crc8(&t[..10], 0x07, 0);
    let mut v: Bitv = vec![
        0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 0, 1,
    ];
    for (j, &x) in t.iter().enumerate() {
        let b = |i: u32| (x >> i) & 1;
        v.extend_from_slice(&[
            b(7),
            b(6),
            b(5),
            1 - b(5),
            b(4),
            b(3),
            b(2),
            1 - b(2),
            b(1),
            b(0),
        ]);
        if j < 10 {
            v.extend_from_slice(&[0, 1]);
        } else {
            v.extend_from_slice(&[1, 0]);
        }
    }
    v.extend_from_slice(&[0, 0, 0, 0]);
    nrz(&inv(&v), 8.0, false, 150.0)
}

/// The pulse train of `Tx::Dash7`.
pub(super) fn enc_dash7(k: i32) -> Train {
    let mut f = vec![
        0,
        0xFF,
        (3 << 6) | (10 + 32),
        0xAB,
        0xCD,
        2 << 4,
        0x01,
        0x40,
        0x41,
        0x42,
        0x43,
        0x44,
        0x45,
        0x46,
        0x47,
        0x01,
        0x02,
        0x03,
        k as u8,
        0x34,
        0x56,
    ];
    let n = f.len();
    f[0] = (n + 2 - 1) as u8;
    let c = crc16(&f, 0x1021, 0xFFFF);
    f.push((c >> 8) as u8);
    f.push(c as u8);
    pn9(&mut f);
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x0B, 0x67]);
    put_bytes(&mut v, &f);
    put_str(&mut v, "0000");
    nrz(&v, 18.0, true, 100.0)
}

/// The pulse train of `Tx::ZwaveR2`.
pub(super) fn enc_zwave_r2(k: i32) -> Train {
    let t = 215 + (k % 2);
    zw_frame(
        2,
        0xDEADBEEF,
        7,
        1,
        &[0x31, 0x05, 0x01, 0x22, (t >> 8) as u8, t as u8],
        k,
    )
}

/// The pulse train of `Tx::ZwaveR3`.
pub(super) fn enc_zwave_r3(k: i32) -> Train {
    let w = 12345 + (k % 2);
    zw_frame(
        3,
        0x12345678,
        9,
        1,
        &[0x32, 0x02, 0x01, 0x32, (w >> 8) as u8, w as u8],
        k,
    )
}
