// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ADS-L receiver: traffic, status and ground uplink on 868.2, 868.4 MHz (M-band) and 869.525 MHz (O-band LDR and HDR), every channel
//! inside the capture at once.
//!
//! Per channel (as the C++ receiver): mix, resample to a whole number of samples per chip, low-pass; the chip value is integrated over one
//! chip at every sampling phase (the FM discriminator for the O-band, the energy at +50 kHz minus that at -50 kHz for the M-band); the
//! sync word is hunted at every phase. Manchester needs no threshold (a pair of chips is a bit); the O-band thresholds against the mean of
//! the last 32 chips. The best phase of a group of sync hits is read: the parity (CRC-24 or Reed-Solomon), a repair of the four weakest
//! bits plus one free bit for Traffic packets, then the packet.

use super::proto::*;
use crate::common::Channelizer;
use rusty_air_sdr_core::{Complex32, Decode, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::ComplexFir;
use rusty_air_sdr_dsp::fir::{Window, lowpass_taps_with};
use std::collections::{HashMap, VecDeque};

mod adsl_rx;
mod adsl_rx_receiver;
mod chan;

use chan::*;

pub const RATE: f64 = 2_000_000.0;
pub const DEFAULT_CENTER: f64 = 868.875e6;
const MAX_SPS: usize = 8;
/// Chips kept; a 255 byte Manchester packet is 4096.
const RING: usize = 8192;
const DC_CHIPS: i64 = 32;
const MAX_AIRCRAFT: usize = 500;

#[derive(Clone, Copy, Debug, Default)]
struct Cand {
    p: usize,
    k0: i64,
    inv: bool,
    err: u32,
    score: f32,
    dc: f32,
    need: usize,
}

struct Chan {
    band: Band,
    on: bool,
    sps: usize,
    work_rate: f64,
    kd: f32,
    chz: Channelizer,
    lp: ComplexFir,
    buf: Vec<Complex32>,
    buf2: Vec<Complex32>,
    prev: Complex32,
    n: i64,
    dring: [f32; MAX_SPS],
    t1: [Complex32; MAX_SPS],
    t0: [Complex32; MAX_SPS],
    b1: Complex32,
    b0: Complex32,
    s: f32,
    soft: Vec<f32>,
    pw: Vec<f32>,
    pw_acc: f32,
    reg: [[u32; 2]; MAX_SPS],
    dc_sum: [f32; MAX_SPS],
    blk_sum: f64,
    blk_n: usize,
    blocks: VecDeque<f64>,
    nf: f64,
    grp_open: bool,
    grp_n0: i64,
    best: Cand,
    jobs: VecDeque<Cand>,
    done_k0: VecDeque<i64>,
}

/// A good packet as found by a channel.
struct Found {
    t: f64,
    band: Band,
    snr: f64,
    fixed: usize,
    parsed: Parsed,
}

#[derive(Clone, Debug, Default)]
struct Aircraft {
    amt: u8,
    addr: u32,
    last: Traffic,
    band: Option<Band>,
    via_uplink: bool,
    status: Option<Status>,
    packets: u32,
    snr: f64,
    first: f64,
    seen: f64,
}

pub struct AdslRx {
    center: f64,
    offset: f64,
    ch: Vec<Chan>,
    samples: u64,
    aircraft: HashMap<u32, Aircraft>,
    expiry: f64,
    next_table: u64,
    decodes: u64,
    bad: u64,
    last_good: f64,
    last_snr: f32,
    counts: [u64; 4],
    rebuild: bool,
}
