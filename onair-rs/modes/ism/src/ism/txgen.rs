// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ISM sensors test signal: an encoder for 36 devices (each frame follows the layout documented in the rtl_433 file, or the other
//! source, named beside its decoder), the expected reading of each, and an RF scene of OOK / FSK bursts in white noise.
//! Port of core/src/ism/ism_gen.cpp.

use super::bits::{crc4, crc8, crc16, lfsr_digest8, lfsr_digest8_reflect, lfsr_digest16};
use super::dec_39::{insteon_check, nissan_sum};
use super::dec_iot::{hm_scramble, pn9};
use super::proto::Reading;
use super::slice::Train;
use crate::util::{Bitv, Rng, put, put_bytes, put_str};
use onair_core::Complex32;
use std::f64::consts::PI;

/// The devices the generator can send.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tx {
    Nexus,
    Tx141th,
    AcuriteTower,
    Wh1080,
    F007th,
    OregonV3,
    OregonV21,
    Schrader,
    Ev1527,
    Toyota,
    Renault,
    Ford,
    Efergy,
    CurrentCost,
    Bresser6in1,
    Bresser5in1,
    Tx29,
    Wh24,
    MbusT,
    ZwaveR1,
    ZwaveR2,
    ZwaveR3,
    KnxRf,
    HomeMatic,
    EnOcean,
    Dash7,
    X10Rf,
    Insteon,
    Infactory,
    Wh31e,
    Nissan,
    GmTpms,
    EfergyOptical,
    Emt7110,
    ScmPlus,
    Davis,
}

pub const ALL_TX: [Tx; 36] = [
    Tx::Nexus,
    Tx::Tx141th,
    Tx::AcuriteTower,
    Tx::Wh1080,
    Tx::F007th,
    Tx::OregonV3,
    Tx::OregonV21,
    Tx::Schrader,
    Tx::Ev1527,
    Tx::Toyota,
    Tx::Renault,
    Tx::Ford,
    Tx::Efergy,
    Tx::CurrentCost,
    Tx::Bresser6in1,
    Tx::Bresser5in1,
    Tx::Tx29,
    Tx::Wh24,
    Tx::MbusT,
    Tx::ZwaveR1,
    Tx::ZwaveR2,
    Tx::ZwaveR3,
    Tx::KnxRf,
    Tx::HomeMatic,
    Tx::EnOcean,
    Tx::Dash7,
    Tx::X10Rf,
    Tx::Insteon,
    Tx::Infactory,
    Tx::Wh31e,
    Tx::Nissan,
    Tx::GmTpms,
    Tx::EfergyOptical,
    Tx::Emt7110,
    Tx::ScmPlus,
    Tx::Davis,
];

/// NRZ: a run of ones is a mark, a run of zeros a space (the train starts at the first mark).
fn nrz(b: &[u8], t: f32, fsk: bool, tail_us: f32) -> Train {
    let mut tr = Train { fsk, p: Vec::new() };
    let mut i = 0;
    while i < b.len() && b[i] == 0 {
        i += 1;
    }
    while i < b.len() {
        let a = i;
        while i < b.len() && b[i] != 0 {
            i += 1;
        }
        let p = (i - a) as f32 * t;
        let a = i;
        while i < b.len() && b[i] == 0 {
            i += 1;
        }
        let g = if i < b.len() {
            (i - a) as f32 * t
        } else {
            (i - a) as f32 * t + tail_us
        };
        tr.push(p, g);
    }
    tr
}

/// Manchester as rtl_433's OOK_PULSE_MANCHESTER_ZEROBIT reads it: 1 = high then low, 0 = low then high; the first bit must be 0.
fn mc_zero(raw: &[u8], s: f32) -> Train {
    let mut h: Bitv = raw.iter().flat_map(|&b| [b, 1 - b]).collect();
    if !h.is_empty() {
        h.remove(0);
    }
    nrz(&h, s, false, 50000.0)
}

/// Manchester pairs for the decoders' Manchester step (the second bit of each pair is the data bit).
fn mc_pairs(v: &mut Bitv, b: &[u8], nbits: usize) {
    for i in 0..nbits {
        let d = (b[i >> 3] >> (7 - (i & 7))) & 1;
        v.push(1 - d);
        v.push(d);
    }
}

/// Differential Manchester: a transition at every bit start, 1 = no transition in the middle.
fn diff_mc(v: &mut Bitv, b: &[u8], nbits: usize, mut prev: u8) {
    for i in 0..nbits {
        let d = (b[i >> 3] >> (7 - (i & 7))) & 1;
        let h1 = 1 - prev;
        let h2 = if d != 0 { h1 } else { 1 - h1 };
        v.push(h1);
        v.push(h2);
        prev = h2;
    }
}

fn inv(v: &[u8]) -> Bitv {
    v.iter().map(|b| 1 - b).collect()
}

fn reflect4(x: u8) -> u8 {
    let x = ((x & 0xCC) >> 2) | ((x & 0x33) << 2);
    ((x & 0xAA) >> 1) | ((x & 0x55) << 1)
}

fn bcd2(v: i32) -> u8 {
    ((((v / 10) % 10) << 4) | (v % 10)) as u8
}

fn os_temp(m: &mut [u8], tc: f64) {
    let t = (tc.abs() * 10.0).round() as i32;
    m[4] = (((t % 10) << 4) | ((t / 10) % 10)) as u8;
    m[5] = ((((t / 100) % 10) << 4) | if tc < 0.0 { 0x08 } else { 0 }) as u8;
}

fn os_checksum15(m: &mut [u8]) {
    let mut s: u32 = 0;
    for &x in &m[..7] {
        s += (x >> 4) as u32 + (x & 0x0f) as u32;
    }
    s += (m[7] >> 4) as u32;
    s &= 0xff;
    m[7] = (m[7] & 0xf0) | (s & 0x0f) as u8;
    m[8] = (m[8] & 0x0f) | (s & 0xf0) as u8;
}

fn bit(b: &[u8], i: usize) -> bool {
    (b[i >> 3] >> (7 - (i & 7))) & 1 != 0
}

fn ook(p: &[(f32, f32)]) -> Train {
    let mut t = Train::default();
    for &(a, b) in p {
        t.push(a, b);
    }
    t
}

fn nexus_t(k: i32) -> f64 {
    21.3 + 0.1 * (k % 4) as f64
}
fn tx141_t(k: i32) -> f64 {
    18.7 + 0.1 * (k % 3) as f64
}
fn acu_t(k: i32) -> f64 {
    22.5 + 0.1 * (k % 3) as f64
}
fn wh1080_t(k: i32) -> f64 {
    12.4 + 0.1 * (k % 3) as f64
}
fn f007_f(k: i32) -> f64 {
    68.5 + 0.1 * (k % 3) as f64
}
fn os3_t(k: i32) -> f64 {
    19.6 + 0.1 * (k % 2) as f64
}
fn os21_t(k: i32) -> f64 {
    5.2 + 0.1 * (k % 2) as f64
}

/// Z-Wave (G.9959): preamble 0x55, SOF 0xF0, HomeID Src FC(2) Len Dst payload, then 0xFF ^ XOR (R1, R2) or CRC-16 (R3).
pub fn zw_mpdu(rate: i32, home: u32, src: u8, dst: u8, payload: &[u8], k: i32) -> Vec<u8> {
    let mut m = vec![
        (home >> 24) as u8,
        (home >> 16) as u8,
        (home >> 8) as u8,
        home as u8,
        src,
        0x41,
        (k & 0x0F) as u8,
        0,
        dst,
    ];
    m.extend_from_slice(payload);
    m[7] = (m.len() + if rate == 3 { 2 } else { 1 }) as u8;
    if rate == 3 {
        let c = crc16(&m, 0x1021, 0x1D0F);
        m.push((c >> 8) as u8);
        m.push(c as u8);
    } else {
        let x = m.iter().fold(0xFFu8, |a, &b| a ^ b);
        m.push(x);
    }
    m
}

fn zw_frame(rate: i32, home: u32, src: u8, dst: u8, payload: &[u8], k: i32) -> Train {
    let m = zw_mpdu(rate, home, src, dst, payload, k);
    let mut raw = Bitv::new();
    for _ in 0..(if rate == 3 { 10 } else { 12 }) {
        put_bytes(&mut raw, &[0x55]);
    }
    put_bytes(&mut raw, &[0xF0]);
    put_bytes(&mut raw, &m);
    put_bytes(&mut raw, &[0x00]);
    if rate != 1 {
        return nrz(
            &raw,
            if rate == 2 { 25.0 } else { 10.0 },
            true,
            if rate == 2 { 60.0 } else { 40.0 },
        );
    }
    let h: Bitv = raw.iter().flat_map(|&b| [b, 1 - b]).collect();
    nrz(&h, 1e6 / 9600.0 / 2.0, true, 200.0)
}

/// The pulse train of device `p`, its `k`-th transmission (the values change a little with `k`).
pub fn encode(p: Tx, k: i32) -> Train {
    match p {
        Tx::Nexus => {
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
        Tx::Tx141th => {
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
        Tx::AcuriteTower => {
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
        Tx::Wh1080 => {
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
        Tx::F007th => {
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
        Tx::OregonV3 => {
            let mut m = [0xF8, 0x24, 0x15, 0xA0, 0, 0, 0x25, 0x00, 0x00];
            os_temp(&mut m, os3_t(k));
            os_checksum15(&mut m);
            let mut raw = Bitv::new();
            put_bytes(&mut raw, &[0x00, 0x00, 0x00, 0x05]);
            let m: Vec<u8> = m.iter().map(|&v| reflect4(v)).collect();
            put_bytes(&mut raw, &m);
            mc_zero(&raw, 488.0)
        }
        Tx::OregonV21 => {
            let mut m = [0x1D, 0x20, 0x1E, 0x30, 0, 0, 0x08, 0x00, 0x00];
            os_temp(&mut m, os21_t(k));
            os_checksum15(&mut m);
            let m: Vec<u8> = m.iter().map(|&v| reflect4(v)).collect();
            let mut raw = Bitv::new();
            put_bytes(&mut raw, &[0x55, 0x55, 0x55, 0x55, 0x99]);
            mc_pairs(&mut raw, &m, 68);
            mc_zero(&raw, 488.0)
        }
        Tx::Schrader => {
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
        Tx::Ev1527 => {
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
        Tx::Toyota => {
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
        Tx::Renault => {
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
        Tx::Ford => {
            let mut b = [0x12, 0xAB, 0x34, 0xCD, (140 + (k % 2)) as u8, 76, 0x05, 0];
            b[7] = b[..7].iter().fold(0u8, |a, &x| a.wrapping_add(x));
            let mut v = Bitv::new();
            put_bytes(&mut v, &[0xaa, 0xaa, 0xaa, 0xa9]);
            mc_pairs(&mut v, &b, 64);
            put_bytes(&mut v, &[0xaa]);
            nrz(&inv(&v), 52.0, true, 150.0)
        }
        Tx::Efergy => {
            let mut b = [
                0x00,
                0xD2,
                0x04,
                0x50,
                (0x58 + (k % 2)) as u8,
                0x00,
                0x03,
                0,
            ];
            b[7] = b[..7].iter().fold(0u8, |a, &x| a.wrapping_add(x));
            fsk_pwm(&b, 64)
        }
        Tx::CurrentCost => {
            let w0 = 1234 + (k % 2);
            let b = [
                0x07,
                0xA5,
                0x80 | (w0 >> 8) as u8,
                (w0 & 0xff) as u8,
                0,
                0,
                0,
                0,
            ];
            const PAT: [u8; 6] = [0xcc, 0xcc, 0xcc, 0xce, 0x91, 0x5d];
            let mut v = Bitv::new();
            put_bytes(&mut v, &[0xcc]);
            put(&mut v, &PAT, 45);
            mc_pairs(&mut v, &b, 64);
            nrz(&inv(&v), 250.0, true, 500.0)
        }
        Tx::Bresser6in1 => {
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
        Tx::Bresser5in1 => {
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
        Tx::Tx29 => {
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
        Tx::Wh24 => {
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
        Tx::MbusT => {
            let mut f = [
                0x0F,
                0x44,
                0x2D,
                0x2C,
                0x78,
                0x56,
                0x34,
                0x12,
                0x1B,
                0x16,
                0,
                0,
                0x7A,
                (k & 0xff) as u8,
                0,
                0,
                0,
                0,
                0,
                0,
            ];
            let c = !crc16(&f[..10], 0x3D65, 0);
            f[10] = (c >> 8) as u8;
            f[11] = c as u8;
            let c = !crc16(&f[12..18], 0x3D65, 0);
            f[18] = (c >> 8) as u8;
            f[19] = c as u8;
            let mut v = Bitv::new();
            put_bytes(&mut v, &[0x55, 0x55, 0x55, 0x55, 0x54, 0x3D]);
            put_3of6(&mut v, &f);
            put_str(&mut v, "0101");
            nrz(&v, 10.0, true, 40.0)
        }
        Tx::KnxRf => {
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
        Tx::HomeMatic => {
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
        Tx::EnOcean => {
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
        Tx::Dash7 => {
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
        Tx::ZwaveR1 => zw_frame(
            1,
            0xC0FFEE01,
            2,
            1,
            &[0x25, 0x03, if k % 2 != 0 { 0xFF } else { 0x00 }],
            k,
        ),
        Tx::ZwaveR2 => {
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
        Tx::ZwaveR3 => {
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
        Tx::X10Rf => {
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
        Tx::Insteon => {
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
        Tx::Infactory => {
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
        Tx::Wh31e => {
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
                super::slice::Pulse {
                    pulse_us: 1336.0,
                    gap_us: 1996.0,
                },
            );
            t
        }
        Tx::Nissan => {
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
        Tx::GmTpms => {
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
        Tx::EfergyOptical => {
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
        Tx::Emt7110 => {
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
        Tx::ScmPlus => {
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
        Tx::Davis => {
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
    }
}

/// Wireless M-Bus mode T 3-of-6 code, the high nibble first.
pub fn put_3of6(v: &mut Bitv, f: &[u8]) {
    const ENC: [u8; 16] = [
        22, 13, 14, 11, 28, 25, 26, 19, 44, 37, 38, 35, 52, 49, 50, 41,
    ];
    for &x in f {
        for c in [ENC[(x >> 4) as usize], ENC[(x & 0xf) as usize]] {
            for i in (0..6).rev() {
                v.push((c >> i) & 1);
            }
        }
    }
}

/// FSK PWM (64 us = 1, 136 us = 0) after a 500 us sync (the Efergy units).
fn fsk_pwm(b: &[u8], nbits: usize) -> Train {
    let mut t = Train {
        fsk: true,
        p: Vec::new(),
    };
    t.push(500.0, 136.0);
    for i in 0..nbits {
        if bit(b, i) {
            t.push(64.0, 136.0);
        } else {
            t.push(136.0, 64.0);
        }
    }
    if let Some(l) = t.p.last_mut() {
        l.gap_us = 100.0;
    }
    t
}

/// What the receiver must read from transmission `k` of a device: model, id, one field and its tolerance.
pub struct Truth {
    pub model: &'static str,
    pub id: &'static str,
    pub field: &'static str,
    pub value: f64,
    pub tol: f64,
}

pub fn truth(p: Tx, k: i32) -> Truth {
    let kf = (k % 2) as f64;
    let t = |model, id, field, value, tol| Truth {
        model,
        id,
        field,
        value,
        tol,
    };
    match p {
        Tx::Nexus => t("Nexus-TH", "90", "Temperature", nexus_t(k), 0.05),
        Tx::Tx141th => t("LaCrosse-TX141THBv2", "3c", "Temperature", tx141_t(k), 0.05),
        Tx::AcuriteTower => t("Acurite-Tower", "4660", "Temperature", acu_t(k), 0.05),
        Tx::Wh1080 => t("Fineoffset-WHx080", "123", "Temperature", wh1080_t(k), 0.05),
        Tx::F007th => t(
            "Ambientweather-F007TH",
            "156",
            "Temperature",
            f007_f(k),
            0.05,
        ),
        Tx::OregonV3 => t("Oregon-THGR810", "165", "Temperature", os3_t(k), 0.05),
        Tx::OregonV21 => t("Oregon-THGR228N", "62", "Temperature", os21_t(k), 0.05),
        Tx::Schrader => t("Schrader", "1A2B3C4", "Pressure", (92.0 + kf) * 2.5, 0.01),
        Tx::Ev1527 => t("Generic-Remote", "23100", "Command", 129.0, 0.01),
        Tx::Toyota => t(
            "Toyota",
            "a1b2c3d4",
            "Pressure",
            (156.0 + kf) * 0.25 - 7.0,
            0.01,
        ),
        Tx::Renault => t("Renault", "c0ffee", "Pressure", (333.0 + kf) * 0.75, 0.01),
        Tx::Ford => t("Ford", "12ab34cd", "Pressure", (140.0 + kf) * 0.25, 0.01),
        Tx::Efergy => t(
            "Efergy-e2CT",
            "1234",
            "Current",
            (((0x58 + (k % 2)) << 8) as f64) / 4096.0,
            0.001,
        ),
        Tx::CurrentCost => t("CurrentCost-TX", "1957", "Power 0", 1234.0 + kf, 0.01),
        Tx::Bresser6in1 => t(
            "Bresser-6in1",
            "12345678",
            "Temperature",
            15.6 + 0.1 * (k % 3) as f64,
            0.05,
        ),
        Tx::Bresser5in1 => t("Bresser-5in1", "108", "Temperature", 8.7 + 0.1 * kf, 0.05),
        Tx::Tx29 => t(
            "LaCrosse-TX29IT",
            "43",
            "Temperature",
            21.7 + 0.1 * kf,
            0.05,
        ),
        Tx::Wh24 => t(
            "Fineoffset-WH24",
            "191",
            "Temperature",
            11.8 + 0.1 * kf,
            0.05,
        ),
        Tx::MbusT => t("Wireless-MBus", "12345678", "Version", 27.0, 0.01),
        Tx::KnxRf => t("KNX-RF", "000102030405", "Hop count", 3.0, 0.01),
        Tx::HomeMatic => t(
            "HomeMatic-BidCoS",
            "1A2B3C",
            "Temperature",
            19.5 + 0.1 * kf,
            0.05,
        ),
        Tx::EnOcean => t("EnOcean-ERP1", "01801234", "Repeaters", 1.0, 0.01),
        Tx::Dash7 => t("DASH7", "4041424344454647", "EIRP", 10.0, 0.01),
        Tx::ZwaveR1 => t(
            "Z-Wave-R1",
            "C0FFEE01:2",
            "Command Class",
            0x25 as f64,
            0.01,
        ),
        Tx::ZwaveR2 => t(
            "Z-Wave-R2",
            "DEADBEEF:7",
            "Temperature",
            21.5 + 0.1 * kf,
            0.05,
        ),
        Tx::ZwaveR3 => t("Z-Wave-R3", "12345678:9", "Power", 1234.5 + 0.1 * kf, 0.05),
        Tx::X10Rf => t(
            "X10-RF",
            "5",
            "Command code",
            if k % 2 != 0 { 96.0 } else { 64.0 },
            0.01,
        ),
        Tx::Insteon => t("Insteon", "2B7811", "Cmd1", 0x11 as f64 + 2.0 * kf, 0.01),
        Tx::Infactory => t(
            "inFactory-TH",
            "92",
            "Temperature",
            (70.2 + 0.1 * kf - 32.0) / 1.8,
            0.05,
        ),
        Tx::Wh31e => t(
            "AmbientWeather-WH31E",
            "195",
            "Temperature",
            6.9 + 0.1 * kf,
            0.05,
        ),
        Tx::Nissan => t("Nissan", "abc123", "Pressure", 32.0 + 0.25 * kf, 0.01),
        Tx::GmTpms => t(
            "GM-Aftermarket",
            "2018056038",
            "Temperature",
            23.0 + kf,
            0.01,
        ),
        Tx::EfergyOptical => t("Efergy-Optical", "6699", "Pulse count", 12.0 + kf, 0.01),
        Tx::Emt7110 => t("ESIC-EMT7110", "12345678", "Power", 230.5 + 0.5 * kf, 0.01),
        Tx::ScmPlus => t("SCMplus", "68211547", "Consumption", 6883.0 + kf, 0.01),
        Tx::Davis => t(
            "Davis-VantagePro2",
            "3",
            "Temperature",
            ((721.0 + kf) / 10.0 - 32.0) / 1.8,
            0.05,
        ),
    }
}

/// True when `r` is the reading the generator sent as transmission `k` of `p`.
pub fn truth_matches(r: &Reading, p: Tx, k: i32) -> bool {
    let t = truth(p, k);
    r.model == t.model
        && r.id == t.id
        && r.fields
            .iter()
            .any(|f| f.name == t.field && (f.value - t.value).abs() <= t.tol)
}

/// The usual FSK deviation of a device.
fn default_dev(p: Tx) -> f64 {
    match p {
        Tx::Davis => 5e3,
        Tx::MbusT | Tx::KnxRf | Tx::Dash7 => 50e3,
        Tx::ZwaveR1 | Tx::ZwaveR2 | Tx::HomeMatic | Tx::Efergy | Tx::CurrentCost => 20e3,
        Tx::ZwaveR3 => 29e3,
        Tx::Bresser6in1 | Tx::Bresser5in1 => 40e3,
        _ => 30e3,
    }
}

/// One device of a scene.
#[derive(Clone, Debug)]
pub struct GenDevice {
    pub proto: Tx,
    /// From the centre of the samples, Hz.
    pub offset_hz: f64,
    /// Relative to the 0 dB device.
    pub level_db: f64,
    /// FSK deviation (0: the protocol's usual).
    pub dev_hz: f64,
    /// First sent at `phase` seconds, then every `period` seconds.
    pub period: f64,
    pub phase: f64,
}

impl GenDevice {
    pub fn new(proto: Tx, offset_hz: f64, phase: f64, period: f64) -> GenDevice {
        GenDevice {
            proto,
            offset_hz,
            level_db: 0.0,
            dev_hz: 0.0,
            period,
            phase,
        }
    }
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    /// Carrier to noise of a 0 dB device in 100 kHz; >= 99: no noise.
    pub snr_db: f64,
    /// Added to every device's frequency, Hz.
    pub cfo_hz: f64,
    /// The transmitters' clock error: every duration is longer by this factor (1.0: exact).
    pub clock: f64,
    /// Carrier amplitude of a 0 dB device.
    pub amp: f64,
    pub seed: u64,
    pub devs: Vec<GenDevice>,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: 2e6,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock: 1.0,
            amp: 0.1,
            seed: 1,
            devs: Vec::new(),
        }
    }
}

struct Seg {
    len: u64,
    /// 0 off, 1 mark, 2 space.
    level: u8,
}

struct Burst {
    dev: usize,
    segs: Vec<Seg>,
    si: usize,
    pos: u64,
    ph: f64,
    amp: f64,
    amp_s: f64,
    f_s: f64,
    fsk: bool,
}

/// The RF scene: each device sends its bursts on its own schedule; OOK keys the carrier, FSK moves it by the deviation.
pub struct SceneGen {
    c: GenConfig,
    rng: Rng,
    sigma: f64,
    n: u64,
    active: Vec<Burst>,
    count: Vec<i32>,
    next: Vec<f64>,
}

impl SceneGen {
    pub fn new(c: GenConfig) -> SceneGen {
        let sigma = if c.snr_db >= 99.0 {
            0.0
        } else {
            (c.amp * c.amp * c.rate / (2.0 * 1e5 * 10f64.powf(c.snr_db / 10.0))).sqrt()
        };
        let next = c.devs.iter().map(|d| d.phase).collect();
        let count = vec![0; c.devs.len()];
        SceneGen {
            rng: Rng::new(c.seed),
            c,
            sigma,
            n: 0,
            active: Vec::new(),
            count,
            next,
        }
    }

    /// Bursts started so far by device `i`.
    pub fn sent(&self, i: usize) -> i32 {
        self.count.get(i).copied().unwrap_or(0)
    }

    pub fn time_sec(&self) -> f64 {
        self.n as f64 / self.c.rate
    }

    fn start(&mut self, di: usize) {
        let d = &self.c.devs[di];
        let t = encode(d.proto, self.count[di]);
        self.count[di] += 1;
        let sp = self.c.rate / 1e6 * self.c.clock;
        let mut segs = Vec::new();
        if t.fsk {
            segs.push(Seg {
                len: (100.0 * sp) as u64,
                level: 2,
            });
        }
        for (i, q) in t.p.iter().enumerate() {
            segs.push(Seg {
                len: (q.pulse_us as f64 * sp).round() as u64,
                level: 1,
            });
            if t.fsk || i + 1 < t.p.len() {
                segs.push(Seg {
                    len: (q.gap_us as f64 * sp).round() as u64,
                    level: if t.fsk { 2 } else { 0 },
                });
            }
        }
        let ph = self.rng.uniform() * 2.0 * PI;
        self.active.push(Burst {
            dev: di,
            segs,
            si: 0,
            pos: 0,
            ph,
            amp: self.c.amp * 10f64.powf(d.level_db / 20.0),
            amp_s: 0.0,
            f_s: 0.0,
            fsk: t.fsk,
        });
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let rate = self.c.rate;
        let k_edge = 1.0 - (-1.0 / (1.5e-6 * rate)).exp();
        let k_f = 1.0 - (-1.0 / (3e-6 * rate)).exp();
        for o in out.iter_mut() {
            let ts = self.n as f64 / rate;
            for di in 0..self.c.devs.len() {
                if ts >= self.next[di] {
                    self.start(di);
                    self.next[di] += self.c.devs[di].period.max(1e-3);
                }
            }
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for b in self.active.iter_mut() {
                let d = &self.c.devs[b.dev];
                let mut lvl = 0;
                while b.si < b.segs.len() && b.pos >= b.segs[b.si].len {
                    b.pos = 0;
                    b.si += 1;
                }
                if b.si < b.segs.len() {
                    lvl = b.segs[b.si].level;
                    b.pos += 1;
                }
                let dev = if d.dev_hz > 0.0 {
                    d.dev_hz
                } else {
                    default_dev(d.proto)
                };
                let target_a = if lvl == 0 { 0.0 } else { b.amp };
                let target_f = if b.fsk {
                    if lvl == 1 { dev } else { -dev }
                } else {
                    0.0
                };
                b.amp_s += k_edge * (target_a - b.amp_s);
                b.f_s += k_f * (target_f - b.f_s);
                let f = d.offset_hz + self.c.cfo_hz + b.f_s;
                b.ph += 2.0 * PI * f / rate;
                if b.ph > PI {
                    b.ph -= 2.0 * PI;
                } else if b.ph < -PI {
                    b.ph += 2.0 * PI;
                }
                re += b.amp_s * b.ph.cos();
                im += b.amp_s * b.ph.sin();
            }
            self.active
                .retain(|b| !(b.si >= b.segs.len() && b.amp_s < 1e-6));
            let nz = self.rng.noise(self.sigma);
            *o = Complex32::new(re as f32 + nz.re, im as f32 + nz.im);
            self.n += 1;
        }
    }
}

/// The C++ test scenes. 0: 433.92 MHz weather stations, TPMS, remotes and energy meters; 1: 868.3 MHz FSK stations and
/// wM-Bus; 2: Z-Wave R1 / R2 / R3; 3: KNX RF, HomeMatic, EnOcean, DASH7; 4: the 3.9 devices; 5: Davis. Offsets from the dial.
pub fn scene(n: i32) -> Vec<GenDevice> {
    let g = GenDevice::new;
    match n {
        1 => vec![
            g(Tx::Bresser6in1, 0.0, 0.3, 5.0),
            g(Tx::Bresser5in1, 20e3, 1.2, 5.0),
            g(Tx::Tx29, -15e3, 2.1, 5.0),
            g(Tx::Wh24, 30e3, 3.0, 5.0),
            g(Tx::MbusT, 650e3, 3.9, 5.0),
        ],
        2 => vec![
            g(Tx::ZwaveR1, -20e3, 0.3, 5.0),
            g(Tx::ZwaveR2, 20e3, 1.5, 5.0),
            g(Tx::ZwaveR3, 0.0, 2.7, 5.0),
        ],
        3 => vec![
            g(Tx::KnxRf, -25e3, 0.4, 5.0),
            g(Tx::HomeMatic, 30e3, 2.2, 5.0),
            g(Tx::EnOcean, 70e3, 3.6, 5.0),
            g(Tx::Dash7, -80e3, 1.3, 5.0),
        ],
        4 => vec![
            g(Tx::X10Rf, -60e3, 0.2, 6.0),
            g(Tx::Insteon, 40e3, 1.0, 6.0),
            g(Tx::Infactory, -20e3, 1.6, 6.0),
            g(Tx::Wh31e, 70e3, 2.6, 6.0),
            g(Tx::Nissan, -40e3, 3.0, 6.0),
            g(Tx::GmTpms, 10e3, 3.4, 6.0),
            g(Tx::EfergyOptical, -80e3, 3.8, 6.0),
            g(Tx::Emt7110, 25e3, 4.2, 6.0),
            g(Tx::ScmPlus, -5e3, 4.6, 6.0),
        ],
        5 => vec![g(Tx::Davis, -233.3e3, 0.3, 2.5625)],
        _ => vec![
            g(Tx::Nexus, -30e3, 0.20, 10.0),
            g(Tx::Tx141th, 40e3, 1.30, 10.0),
            g(Tx::AcuriteTower, -50e3, 1.90, 10.0),
            g(Tx::Wh1080, 15e3, 2.20, 10.0),
            g(Tx::F007th, 48e3, 2.50, 10.0),
            g(Tx::OregonV3, -10e3, 2.80, 10.0),
            g(Tx::OregonV21, 25e3, 3.10, 10.0),
            g(Tx::Schrader, -45e3, 3.40, 10.0),
            g(Tx::Ev1527, 0.0, 3.60, 10.0),
            g(Tx::Toyota, 20e3, 4.20, 10.0),
            g(Tx::Renault, -35e3, 4.40, 10.0),
            g(Tx::Ford, 45e3, 4.60, 10.0),
            g(Tx::Efergy, -370e3, 4.80, 10.0),
            g(Tx::CurrentCost, 5e3, 5.00, 10.0),
        ],
    }
}
