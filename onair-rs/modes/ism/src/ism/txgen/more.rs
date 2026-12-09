// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Each frame follows the layout documented in the rtl_433 file (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>),
// or the other source, named beside its decoder. Port of core/src/ism/ism_gen.cpp.

//! Encoders of more devices: X10, Insteon, inFactory, WH31E, Nissan and GM TPMS, Efergy optical, EMT7110, SCM+ and Davis.

use super::*;

/// The pulse train of `Tx::X10Rf`.
pub(super) fn enc_x10_rf(k: i32) -> Train {
    let (house, u) = (2i32, 5 - 1);
    let h3 = house & 1;
    let h1 = i32::from((house >> 2) & 1 == 0);
    let h2 = ((house >> 1) & 1) ^ h1;
    let h0 = h1 ^ i32::from((house >> 3) & 1 == 0);
    let b0 = ((h0 << 7) | (h1 << 6) | (h2 << 5) | (h3 << 4) | (((u >> 3) & 1) << 2)) as u8;
    let b2 = ((((u >> 2) & 1) << 6)
        | (((u >> 1) & 1) << 3)
        | ((u & 1) << 4)
        | if k % 2 != 0 { 0x20 } else { 0 }) as u8;
    let b = [b0, !b0, b2, !b2];
    let mut w = Vec::new();
    for r in 0..3 {
        w.push((9000.0, 4500.0));
        for i in 0..32 {
            w.push((562.5, if bit(&b, i) { 1687.5 } else { 562.5 }));
        }
        w.push((562.5, if r == 2 { 50000.0 } else { 40000.0 }));
    }
    ook(&w)
}

/// The pulse train of `Tx::Insteon`.
pub(super) fn enc_insteon(k: i32) -> Train {
    let mut m = [
        0x0F,
        0x3F,
        0x6B,
        0x22,
        0x11,
        0x78,
        0x2B,
        0x11 + 2 * (k % 2) as u8,
        if k % 2 != 0 { 0x00 } else { 0xFF },
        0,
    ];
    m[9] = insteon_check(&m, false);
    let mut v = Bitv::new();
    for _ in 0..12 {
        v.extend_from_slice(&[1, 0]);
    }
    put_str(&mut v, "1100111");
    for (j, &x) in m.iter().enumerate() {
        let idx: u8 = if j == 0 { 31 } else { 9 - j as u8 };
        for i in 0..5 {
            let d = (idx >> i) & 1;
            v.extend_from_slice(&[1 - d, d]);
        }
        for i in 0..8 {
            let d = (x >> i) & 1;
            v.extend_from_slice(&[1 - d, d]);
        }
        if j < 9 {
            put_str(&mut v, "11");
        }
    }
    put_str(&mut v, "11000000");
    nrz(&inv(&v), 109.6, true, 300.0)
}

/// The pulse train of `Tx::Infactory`.
pub(super) fn enc_infactory(k: i32) -> Train {
    let traw = ((70.2 + 0.1 * (k % 2) as f64) * 10.0).round() as i32 + 900;
    let (hum, ch) = (55, 2);
    let mut b = [
        0x5C,
        0,
        (traw >> 4) as u8,
        (((traw & 0x0f) << 4) | (hum / 10)) as u8,
        (((hum % 10) << 4) | ch) as u8,
    ];
    let m = [b[0], (b[1] & 0x0F) | ((b[4] & 0x0F) << 4), b[2], b[3], b[4]];
    b[1] = ((crc4(&m[..4], 0x13, 0) ^ (b[4] >> 4)) << 4) | (b[1] & 0x0F);
    let mut w = Vec::new();
    for _ in 0..2 {
        for _ in 0..4 {
            w.push((1000.0, 1000.0));
        }
        w.push((500.0, 8000.0));
        for i in 0..40 {
            w.push((500.0, if bit(&b, i) { 4000.0 } else { 2000.0 }));
        }
        w.push((500.0, 16000.0));
    }
    ook(&w)
}

/// The pulse train of `Tx::Wh31e`.
pub(super) fn enc_wh31e(k: i32) -> Train {
    let traw = 469 + (k % 2);
    let mut b = [
        0x30,
        0xC3,
        0x80 | (traw >> 8) as u8,
        traw as u8,
        0x5C,
        0,
        0,
        0x08,
        0x35,
        0x44,
        0x2C,
    ];
    b[5] = crc8(&b[..5], 0x31, 0x00);
    b[6] = b[..6].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0x2d, 0xd4]);
    put_bytes(&mut v, &b);
    put_bytes(&mut v, &[0x00]);
    let mut t = nrz(&v, 56.0, true, 112.0);
    t.p.insert(
        0,
        super::super::slice::Pulse {
            pulse_us: 1336.0,
            gap_us: 1996.0,
        },
    );
    t
}

/// The pulse train of `Tx::Nissan`.
pub(super) fn enc_nissan(k: i32) -> Train {
    let praw = ((32.0 + 0.25 * (k % 2) as f64 + 3.0) * 4.0).round() as u64;
    let id: u64 = 0xABC123;
    let mut d = [0u8; 5];
    for u in 0..4u64 {
        let v = (1u64 << 34) | (id << 10) | (praw << 2) | u;
        d = [0; 5];
        for i in 0..37 {
            if (v >> (36 - i)) & 1 != 0 {
                d[i >> 3] |= 0x80 >> (i & 7);
            }
        }
        if !nissan_sum(&d) & 3 == 0 {
            break;
        }
    }
    let mut v = Bitv::new();
    put_str(&mut v, "111101010101010101010101010101011110");
    for i in 0..37 {
        let x = u8::from(bit(&d, i));
        v.extend_from_slice(&[x, 1 - x]);
    }
    put_str(&mut v, "1010");
    nrz(&v, 120.0, true, 250.0)
}

/// The pulse train of `Tx::GmTpms`.
pub(super) fn enc_gm_tpms(k: i32) -> Train {
    let mut b = [
        0,
        0,
        0,
        0,
        0,
        0,
        0x4c,
        0x90,
        0x00,
        0x78,
        0x49,
        0x17,
        0x66,
        0x00,
        0x53 + (k % 2) as u8,
        0,
        0,
    ];
    b[15] = b[6..15].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    let mut raw = Bitv::new();
    put(&mut raw, &b, 130);
    mc_zero(&raw, 120.0)
}

/// The pulse train of `Tx::EfergyOptical`.
pub(super) fn enc_efergy_optical(k: i32) -> Train {
    let mut b = [
        0x00,
        0x1A,
        0x2B,
        0x50,
        0,
        0,
        0,
        0,
        12 + (k % 2) as u8,
        15,
        0,
        0,
    ];
    let c = crc16(&b[..10], 0x1021, 0);
    b[10] = (c >> 8) as u8;
    b[11] = c as u8;
    fsk_pwm(&b, 96)
}

/// The pulse train of `Tx::Emt7110`.
pub(super) fn enc_emt7110(k: i32) -> Train {
    let pw = 461 + (k % 2);
    let (cur, en) = (1234, 1234);
    let mut b = [
        0x12,
        0x34,
        0x56,
        0x78,
        0x40 | (pw >> 8) as u8,
        pw as u8,
        (cur >> 8) as u8,
        cur as u8,
        204,
        (en >> 8) as u8,
        en as u8,
        0,
    ];
    let s = b[..11].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    b[11] = 0u8.wrapping_sub(s);
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xaa, 0xaa, 0x2d, 0xd4]);
    put_bytes(&mut v, &b);
    put_str(&mut v, "0");
    nrz(&v, 104.4, true, 30.0)
}

/// The pulse train of `Tx::ScmPlus`.
pub(super) fn enc_scm_plus(k: i32) -> Train {
    let id: u32 = 68211547;
    let cons: u32 = 6883 + (k % 2) as u32;
    let mut b = [
        0x16, 0xA3, 0x1E, 0xAB, 0, 0, 0, 0, 0, 0, 0, 0, 0x49, 0x00, 0, 0,
    ];
    b[4..8].copy_from_slice(&id.to_be_bytes());
    b[8..12].copy_from_slice(&cons.to_be_bytes());
    let c = crc16(&b[2..14], 0x1021, 0x0971);
    b[14] = (c >> 8) as u8;
    b[15] = c as u8;
    let mut raw = Bitv::new();
    put_bytes(&mut raw, &b);
    mc_zero(&raw, 30.0)
}

/// The pulse train of `Tx::Davis`.
pub(super) fn enc_davis(k: i32) -> Train {
    let traw = 721 + (k % 2);
    let mut b = [
        0x82,
        12,
        128,
        ((traw * 16) >> 8) as u8,
        (traw * 16) as u8,
        0,
        0,
        0,
        0xFF,
        0xFF,
    ];
    let c = crc16(&b[..6], 0x1021, 0);
    b[6] = (c >> 8) as u8;
    b[7] = c as u8;
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xAA, 0xAA, 0xAA, 0xAA, 0xCB, 0x89]);
    let r: Vec<u8> = b.iter().map(|x| x.reverse_bits()).collect();
    put_bytes(&mut v, &r);
    put_str(&mut v, "0");
    nrz(&v, 52.083, true, 300.0)
}
