// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The SSDV receiver (port of C++ core/src/ssdv/ssdv_rx.cpp): an FM front end, then plain FSK at 1200 - 19200 baud
//! (sync word 0x55 0x66 / 0x67, MSB first) and RTTY-framed bytes at 300 - 1200 baud (start bit, 8 data bits LSB
//! first, stop bits), both polarities, all tried at the same time. Every 256-byte packet is checked (CRC-32, else
//! Reed-Solomon then CRC-32) and added to its picture; the JPEG is rebuilt as packets arrive.

use super::codec::{Info, PKT_SIZE, check, header};
use super::{Assembler, decode_jpeg, fill_gaps};
use crate::fm::{FmFront, MID_RATE};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("ssdv_pictures");
/// The receiver's input rate.
pub const RATE: f64 = MID_RATE;

const SYNC_BAUDS: [u32; 5] = [1200, 2400, 4800, 9600, 19200];
const ASYNC_BAUDS: [u32; 3] = [300, 600, 1200];
const PACKETS_MAX: usize = 200;
const IMAGES_MAX: usize = 20;

#[derive(Clone)]
struct Cap {
    pkt: [u8; PKT_SIZE],
    nbytes: usize,
    nbits: u32,
    cur: u8,
    exact: bool,
}

struct Chain {
    baud: u32,
    asyn: bool,
    inv: bool,
    narrow: bool,
    sps: f64,
    bx: Vec<f32>,
    bpos: usize,
    bsum: f64,
    hi: f32,
    lo: f32,
    init: bool,
    ph: f32,
    prev_lev: bool,
    sr: u32,
    astate: u8,
    abit: u32,
    acur: u8,
    b1: u8,
    b0: u8,
    caps: Vec<Cap>,
}

impl Chain {
    fn new(baud: u32, asyn: bool, inv: bool) -> Chain {
        let sps = MID_RATE / baud as f64;
        let mut c = Chain {
            baud,
            asyn,
            inv,
            narrow: baud <= 2400,
            sps,
            // integrate over most of a bit: the best noise figure with the clock loop below
            bx: vec![0.0; (sps * 0.8).round().max(1.0) as usize],
            bpos: 0,
            bsum: 0.0,
            hi: 0.0,
            lo: 0.0,
            init: false,
            ph: -0.5,
            prev_lev: false,
            sr: 0,
            astate: 0,
            abit: 0,
            acur: 0,
            b1: 0,
            b0: 0,
            caps: Vec::new(),
        };
        c.reset();
        c
    }
    fn reset(&mut self) {
        self.bx.iter_mut().for_each(|v| *v = 0.0);
        self.bpos = 0;
        self.bsum = 0.0;
        self.hi = 0.0;
        self.lo = 0.0;
        self.init = false;
        self.ph = -0.5;
        self.prev_lev = false;
        self.sr = 0;
        self.astate = 0;
        self.abit = 0;
        self.acur = 0;
        self.b1 = 0;
        self.b0 = 0;
        self.caps.clear();
    }
    fn start_cap(&mut self, typ: u8, exact: bool) {
        if self.caps.len() >= 6 {
            self.caps.remove(0);
        }
        let mut pkt = [0u8; PKT_SIZE];
        pkt[0] = 0x55;
        pkt[1] = typ;
        self.caps.push(Cap {
            pkt,
            nbytes: 2,
            nbits: 0,
            cur: 0,
            exact,
        });
    }
}

/// A packet that passed the check.
struct Got {
    pkt: [u8; PKT_SIZE],
    rs: usize,
    baud: u32,
    asyn: bool,
    inv: bool,
}

/// One line of the packet log.
#[derive(Clone, Debug)]
pub struct PacketLog {
    pub time_sec: f64,
    pub info: Info,
    pub rs_errors: usize,
    pub baud: u32,
    pub asyn: bool,
    pub inverted: bool,
    pub snr_db: f32,
}

/// A picture under way.
pub struct Picture {
    pub call: String,
    pub image_id: u8,
    pub asm: Assembler,
    pub last_sec: f64,
    rev: u64,
    built_rev: u64,
    pub jpeg: Vec<u8>,
    reported: bool,
    saved_rev: u64,
}

pub struct SsdvRx {
    fe: FmFront,
    chains: Vec<Chain>,
    fixed_baud: u32,
    got: Vec<Got>,
    packets: VecDeque<PacketLog>,
    images: VecDeque<Picture>,
    ok: u64,
    bad: u64,
    corrected: u64,
    done: u64,
    last_good_sec: f64,
    last_baud: u32,
    last_async: bool,
    next_report: i64,
    save_dir: String,
    pending: Vec<Decode>,
}

impl Default for SsdvRx {
    fn default() -> Self {
        Self::new()
    }
}

fn pop16(v: u32) -> u32 {
    (v & 0xFFFF).count_ones()
}

mod ssdv_rx;
mod ssdv_rx_impl;
