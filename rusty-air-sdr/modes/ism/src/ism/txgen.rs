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
use rusty_air_sdr_core::Complex32;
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
        Tx::Nexus => enc_nexus(k),
        Tx::Tx141th => enc_tx141th(k),
        Tx::AcuriteTower => enc_acurite_tower(k),
        Tx::Wh1080 => enc_wh1080(k),
        Tx::F007th => enc_f007th(k),
        Tx::OregonV3 => enc_oregon_v3(k),
        Tx::OregonV21 => enc_oregon_v21(k),
        Tx::Schrader => enc_schrader(k),
        Tx::Ev1527 => enc_ev1527(k),
        Tx::Toyota => enc_toyota(k),
        Tx::Renault => enc_renault(k),
        Tx::Ford => enc_ford(k),
        Tx::Efergy => enc_efergy(k),
        Tx::CurrentCost => enc_current_cost(k),
        Tx::Bresser6in1 => enc_bresser6in1(k),
        Tx::Bresser5in1 => enc_bresser5in1(k),
        Tx::Tx29 => enc_tx29(k),
        Tx::Wh24 => enc_wh24(k),
        Tx::MbusT => enc_mbus_t(k),
        Tx::KnxRf => enc_knx_rf(k),
        Tx::HomeMatic => enc_home_matic(k),
        Tx::EnOcean => enc_en_ocean(k),
        Tx::Dash7 => enc_dash7(k),
        Tx::ZwaveR1 => zw_frame(
            1,
            0xC0FFEE01,
            2,
            1,
            &[0x25, 0x03, if k % 2 != 0 { 0xFF } else { 0x00 }],
            k,
        ),
        Tx::ZwaveR2 => enc_zwave_r2(k),
        Tx::ZwaveR3 => enc_zwave_r3(k),
        Tx::X10Rf => enc_x10_rf(k),
        Tx::Insteon => enc_insteon(k),
        Tx::Infactory => enc_infactory(k),
        Tx::Wh31e => enc_wh31e(k),
        Tx::Nissan => enc_nissan(k),
        Tx::GmTpms => enc_gm_tpms(k),
        Tx::EfergyOptical => enc_efergy_optical(k),
        Tx::Emt7110 => enc_emt7110(k),
        Tx::ScmPlus => enc_scm_plus(k),
        Tx::Davis => enc_davis(k),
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

mod energy;
mod iot;
mod more;
mod scene;
mod tpms_remotes;
mod truth;
mod weather;
use energy::*;
use iot::*;
use more::*;
pub use scene::*;
use tpms_remotes::*;
pub use truth::*;
use weather::*;
