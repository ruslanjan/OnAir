// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Each frame follows the layout documented in the rtl_433 file (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>),
// or the other source, named beside its decoder. Port of core/src/ism/ism_gen.cpp.

//! Encoders of the weather stations and thermometers.

use super::*;

/// The pulse train of `Tx::Nexus`.
pub(super) fn enc_nexus(k: i32) -> Train {
    let t = ((nexus_t(k) * 10.0).round() as i32) & 0xfff;
    let hum = 45;
    let b = [
        0x5A,
        0x90 | (t >> 8) as u8,
        (t & 0xff) as u8,
        0xF0 | (hum >> 4) as u8,
        ((hum & 0xf) << 4) as u8,
    ];
    let mut w = Vec::new();
    for r in 0..12 {
        for i in 0..36 {
            w.push((500.0, if bit(&b, i) { 2000.0 } else { 1000.0 }));
        }
        w.push((500.0, if r == 11 { 30000.0 } else { 4000.0 }));
    }
    ook(&w)
}

/// The pulse train of `Tx::Tx141th`.
pub(super) fn enc_tx141th(k: i32) -> Train {
    let t = (tx141_t(k) * 10.0).round() as i32 + 500;
    let mut b = [0x3C, 0x10 | (t >> 8) as u8, (t & 0xff) as u8, 62, 0];
    b[4] = lfsr_digest8_reflect(&b[..4], 0x31, 0xf4);
    let mut w = Vec::new();
    for _ in 0..12 {
        for _ in 0..4 {
            w.push((833.0, 833.0));
        }
        for i in 0..40 {
            w.push(if bit(&b, i) {
                (417.0, 208.0)
            } else {
                (208.0, 417.0)
            });
        }
    }
    if let Some(l) = w.last_mut() {
        l.1 = 30000.0;
    }
    ook(&w)
}

/// The pulse train of `Tx::AcuriteTower`.
pub(super) fn enc_acurite_tower(k: i32) -> Train {
    let (id, hum) = (0x1234, 55u8);
    let t = (acu_t(k) * 10.0).round() as i32 + 1000;
    let par = |v: u8| v | (((v & 0x7f).count_ones() as u8 & 1) << 7);
    let mut b = [
        0xC0 | (id >> 8) as u8,
        (id & 0xff) as u8,
        par(0x44),
        par(hum),
        par(((t >> 7) & 0x7f) as u8),
        par((t & 0x7f) as u8),
        0,
    ];
    b[6] = b[..6].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    let mut w = Vec::new();
    for r in 0..3 {
        for _ in 0..4 {
            w.push((620.0, 596.0));
        }
        for i in 0..56 {
            w.push(if bit(&b, i) {
                (408.0, 204.0)
            } else {
                (220.0, 392.0)
            });
        }
        if let Some(l) = w.last_mut() {
            l.1 = if r == 2 { 30000.0 } else { 2192.0 };
        }
    }
    ook(&w)
}

/// The pulse train of `Tx::Wh1080`.
pub(super) fn enc_wh1080(k: i32) -> Train {
    let id = 0x7B;
    let t = (wh1080_t(k) * 10.0).round() as i32 + 400;
    let mut b = [
        0xff,
        0xA0 | (id >> 4) as u8,
        (((id & 0xf) << 4) | ((t >> 8) & 0x03)) as u8,
        (t & 0xff) as u8,
        71,
        3,
        7,
        0x01,
        0x23,
        0x04,
        0,
    ];
    b[10] = crc8(&b[..10], 0x31, 0xff);
    let mut w: Vec<(f32, f32)> = (0..88)
        .map(|i| (if bit(&b, i) { 544.0 } else { 1524.0 }, 1036.0))
        .collect();
    if let Some(l) = w.last_mut() {
        l.1 = 30000.0;
    }
    ook(&w)
}

/// The pulse train of `Tx::F007th`.
pub(super) fn enc_f007th(k: i32) -> Train {
    let t = (f007_f(k) * 10.0).round() as i32 + 400;
    let mut b = [
        0x45,
        0x9C,
        ((2 << 4) | ((t >> 8) & 0x0f)) as u8,
        (t & 0xff) as u8,
        40,
        0,
    ];
    b[5] = lfsr_digest8(&b[..5], 0x98, 0x3e) ^ 0x64;
    let mut raw = Bitv::new();
    put_bytes(&mut raw, &[0x00, 0x01]);
    put_bytes(&mut raw, &b);
    mc_zero(&raw, 500.0)
}

/// The pulse train of `Tx::OregonV3`.
pub(super) fn enc_oregon_v3(k: i32) -> Train {
    let mut m = [0xF8, 0x24, 0x15, 0xA0, 0, 0, 0x25, 0x00, 0x00];
    os_temp(&mut m, os3_t(k));
    os_checksum15(&mut m);
    let mut raw = Bitv::new();
    put_bytes(&mut raw, &[0x00, 0x00, 0x00, 0x05]);
    let m: Vec<u8> = m.iter().map(|&v| reflect4(v)).collect();
    put_bytes(&mut raw, &m);
    mc_zero(&raw, 488.0)
}

/// The pulse train of `Tx::OregonV21`.
pub(super) fn enc_oregon_v21(k: i32) -> Train {
    let mut m = [0x1D, 0x20, 0x1E, 0x30, 0, 0, 0x08, 0x00, 0x00];
    os_temp(&mut m, os21_t(k));
    os_checksum15(&mut m);
    let m: Vec<u8> = m.iter().map(|&v| reflect4(v)).collect();
    let mut raw = Bitv::new();
    put_bytes(&mut raw, &[0x55, 0x55, 0x55, 0x55, 0x99]);
    mc_pairs(&mut raw, &m, 68);
    mc_zero(&raw, 488.0)
}

/// The pulse train of `Tx::Bresser6in1`.
pub(super) fn enc_bresser6in1(k: i32) -> Train {
    let t = ((15.6 + 0.1 * (k % 3) as f64) * 10.0).round() as i32;
    let mut m = [
        0,
        0,
        0x12,
        0x34,
        0x56,
        0x78,
        0x18,
        0xFC,
        0xBE,
        0xFD,
        0x22,
        0x50,
        bcd2(t / 10),
        (((t % 10) << 4) | 0x02) as u8,
        0x67,
        0xFC,
        0xD0,
        0,
    ];
    let s: u32 = m[2..17].iter().map(|&x| x as u32).sum();
    m[17] = (0xff - (s & 0xff)) as u8;
    let d = lfsr_digest16(&m[2..17], 0x8810, 0x5412);
    m[0] = (d >> 8) as u8;
    m[1] = d as u8;
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xaa, 0xaa, 0xaa, 0xaa, 0x2d, 0xd4]);
    put_bytes(&mut v, &m);
    put_bytes(&mut v, &[0x00]);
    nrz(&v, 124.0, true, 248.0)
}

/// The pulse train of `Tx::Bresser5in1`.
pub(super) fn enc_bresser5in1(k: i32) -> Train {
    let t = ((8.7 + 0.1 * (k % 2) as f64) * 10.0).round() as i32;
    let mut hi = [
        0x00,
        0x6C,
        0x80,
        0x34,
        0x40,
        0x31,
        0x00,
        bcd2(t % 100),
        ((t / 100) % 10) as u8,
        0x81,
        0x23,
        0x01,
        0x00,
    ];
    hi[0] = hi[1..].iter().map(|x| x.count_ones()).sum::<u32>() as u8;
    let mut m = [0u8; 26];
    for i in 0..13 {
        m[13 + i] = hi[i];
        m[i] = !hi[i];
    }
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0x2d, 0xd4]);
    put_bytes(&mut v, &m);
    put_bytes(&mut v, &[0x00]);
    nrz(&v, 124.0, true, 248.0)
}

/// The pulse train of `Tx::Tx29`.
pub(super) fn enc_tx29(k: i32) -> Train {
    let id = 43;
    let t = ((21.7 + 0.1 * (k % 2) as f64 + 40.0) * 10.0).round() as i32;
    let mut b = [
        (0x90 | (id >> 2)) as u8,
        (((id & 3) << 6) | (t / 100)) as u8,
        bcd2(t % 100),
        0x6a,
        0,
    ];
    b[4] = crc8(&b[..4], 0x31, 0x00);
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xaa, 0xaa, 0xaa, 0x2d, 0xd4]);
    put_bytes(&mut v, &b);
    put_bytes(&mut v, &[0x00]);
    nrz(&v, 55.0, true, 110.0)
}

/// The pulse train of `Tx::Wh24`.
pub(super) fn enc_wh24(k: i32) -> Train {
    let t = ((11.8 + 0.1 * (k % 2) as f64) * 10.0).round() as i32 + 400;
    let mut b = [
        0x24,
        0xBF,
        0x0A,
        0x80 | (t >> 8) as u8,
        (t & 0xff) as u8,
        78,
        8,
        2,
        0x00,
        0x4A,
        0x00,
        0x00,
        0x00,
        0x00,
        0x64,
        0,
        0,
    ];
    b[15] = crc8(&b[..15], 0x31, 0x00);
    b[16] = b[..16].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0x2d, 0xd4]);
    put_bytes(&mut v, &b);
    put_str(&mut v, "000");
    nrz(&v, 58.0, true, 116.0)
}
