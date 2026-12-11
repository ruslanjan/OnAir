// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The OGN tracker radio protocol (the FLARM air format with its own sync word and an LDPC code): 868.2 and 868.4 MHz,
//! 100 kchip/s Manchester 2-FSK, sync 0x0AF3656C (chips AA66 55A5 9699 965A), a 26 byte packet: 20 bytes of data (the
//! position words scrambled with TEA) and 6 bytes of (208,160) LDPC parity. Packet layout and value coding follow OGN-Tracker
//! (Pawel Jalocha) as carried in SoftRF (ogn.h), GPL-3.0; the LDPC tables are copied (`ogn_ldpc`). Receive only.

use super::ogn_ldpc::{PARITY_CHECK, PARITY_GEN};
use super::{Dec, Facts, Sink};
use crate::util::lowpass;
use rusty_air_sdr_core::{Complex32, TableOut};
use rusty_air_sdr_dsp::{ComplexFir, Resampler};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::LazyLock;

mod ogn_dec;
mod ogn_impl;

pub use ogn_dec::*;
pub use ogn_impl::*;

static MAPPING: LazyLock<Vec<Vec<usize>>> = LazyLock::new(|| {
    (0..48)
        .map(|r| {
            let mut v = Vec::new();
            for b in 0..26 {
                for k in 0..8 {
                    if (chk_byte(r, b) >> k) & 1 != 0 {
                        v.push(b * 8 + (7 - k));
                    }
                }
            }
            v
        })
        .collect()
});

/// A parsed packet.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OgnPacket {
    pub address: u32,
    pub addr_type: u32,
    pub other: bool,
    pub encrypted: bool,
    pub emergency: bool,
    pub relay: u32,
    pub addr_parity_ok: bool,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: i32,
    pub speed_ms: f32,
    pub heading_deg: f32,
    pub climb_ms: f32,
    pub turn_deg_s: f32,
    pub acft_type: u32,
    pub fix_quality: u32,
    pub second: u32,
    pub stealth: bool,
}

// ---------------------------------------------------------------- receiver

const SPS: usize = 4;
const CHIPS: usize = 416;
const SYNC: u64 = 0xAA6655A59699965A;
const MAX_SYNC_ERR: u32 = 7;
const CH: [f64; 2] = [868.2e6, 868.4e6];
const NOMINAL: f64 = 868.3e6;
const WORK: f64 = 100e3 * SPS as f64;

#[derive(Clone)]
struct Ph {
    reg: u64,
    ema: f32,
    left: usize,
    inv: bool,
    soft: [f32; CHIPS],
}

struct Chan {
    hz: f64,
    on: bool,
    phase: f64,
    lp: ComplexFir,
    rs: Resampler,
    mix: Vec<Complex32>,
    f1: Vec<Complex32>,
    y: Vec<Complex32>,
    prev: Complex32,
    buf: [f32; SPS],
    n: u64,
    integ: f32,
    ph: Vec<Ph>,
}

pub struct Ogn {
    fs: f64,
    freq: f64,
    ch: [Chan; 2],
    packets: u64,
    repaired: u64,
    encrypted: u64,
    syncs: u64,
    seen: BTreeMap<u32, (u32, String)>,
    work_n: u64,
    last_n: u64,
    last_key: [u8; 26],
}
