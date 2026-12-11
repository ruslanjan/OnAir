// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The decoding logic is adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the
// transfer frame and PDU parsing from src/frame.c, the SIS messages from src/pids.c, the ID3, SIG and LOT handling from src/output.c.
// Port of `core/src/hdr/hdr_l2.cpp`, `hdr_l2_aas.cpp` and the decoder half of `hdr_l2_enc.cpp`.

use super::*;

pub(super) fn unescape(d: &mut Vec<u8>) -> usize {
    let mut o = 0;
    let mut i = 0;
    while i < d.len() {
        if d[i] == 0x7D && i + 1 < d.len() {
            i += 1;
            d[o] = d[i] | 0x20;
        } else {
            d[o] = d[i];
        }
        o += 1;
        i += 1;
    }
    d.truncate(o);
    o
}

// ---------------------------------------------------------------- decoder state

#[derive(Clone, Copy)]
pub(super) struct Asd {
    pub(super) access: i32,
    pub(super) ptype: i32,
    pub(super) sound: i32,
}

#[derive(Clone, Copy, PartialEq)]
pub(super) struct Dsd {
    pub(super) access: i32,
    pub(super) dtype: i32,
    pub(super) mime: i32,
}

pub(super) struct Sis {
    pub(super) country: String,
    pub(super) facility: i32,
    pub(super) short_name: String,
    pub(super) long_name: [u8; 57],
    pub(super) long_have: [bool; 8],
    pub(super) long_seq: i32,
    pub(super) long_done: bool,
    pub(super) lat: f64,
    pub(super) lon: f64,
    pub(super) alt: i32,
    pub(super) msg: [u8; 264],
    pub(super) msg_have: [bool; 32],
    pub(super) msg_seq: i32,
    pub(super) msg_len: i32,
    pub(super) msg_enc: i32,
    pub(super) msg_ck: i32,
    pub(super) msg_done: bool,
    pub(super) uname: [u8; 16],
    pub(super) uname_have: [bool; 16],
    pub(super) uname_len: i32,
    pub(super) uname_enc: i32,
    pub(super) uname_append: i32,
    pub(super) uname_done: bool,
    pub(super) slogan: [u8; 128],
    pub(super) slogan_have: [bool; 16],
    pub(super) slogan_len: i32,
    pub(super) slogan_enc: i32,
    pub(super) slogan_done: bool,
    pub(super) alert: [u8; 512],
    pub(super) alert_have: [bool; 64],
    pub(super) alert_seq: i32,
    pub(super) alert_len: i32,
    pub(super) alert_enc: i32,
    pub(super) alert_crc: i32,
    pub(super) alert_cnt: i32,
    pub(super) alert_done: bool,
    pub(super) alert_timeout: i32,
    pub(super) asd: [Asd; 64],
    pub(super) dsd: Vec<Dsd>,
}

impl Sis {
    pub(super) fn new() -> Self {
        Sis {
            country: String::new(),
            facility: -1,
            short_name: String::new(),
            long_name: [0; 57],
            long_have: [false; 8],
            long_seq: -1,
            long_done: false,
            lat: f64::NAN,
            lon: f64::NAN,
            alt: 0,
            msg: [0; 264],
            msg_have: [false; 32],
            msg_seq: -1,
            msg_len: 0,
            msg_enc: 0,
            msg_ck: 0,
            msg_done: false,
            uname: [0; 16],
            uname_have: [false; 16],
            uname_len: -1,
            uname_enc: 0,
            uname_append: 0,
            uname_done: false,
            slogan: [0; 128],
            slogan_have: [false; 16],
            slogan_len: -1,
            slogan_enc: 0,
            slogan_done: false,
            alert: [0; 512],
            alert_have: [false; 64],
            alert_seq: -1,
            alert_len: -1,
            alert_enc: 0,
            alert_crc: 0,
            alert_cnt: 0,
            alert_done: false,
            alert_timeout: 0,
            asd: [Asd {
                access: -1,
                ptype: -1,
                sound: -1,
            }; 64],
            dsd: Vec::new(),
        }
    }
}

pub(super) struct Prog {
    pub(super) p: HdrProgram,
    pub(super) psd: Vec<u8>,
    pub(super) psd_open: bool,
    pub(super) rate: [f64; 3],
    pub(super) rate_init: [bool; 3],
    pub(super) bytes_now: [u64; 3],
}

#[derive(Default)]
pub(super) struct Sub {
    pub(super) length: usize,
    pub(super) blocks: Vec<u8>,
    pub(super) acc: Vec<u8>,
    pub(super) open: bool,
}

#[derive(Default)]
pub(super) struct Fixed {
    pub(super) sync_width: usize,
    pub(super) sync_count: i32,
    pub(super) ccc: Vec<u8>,
    pub(super) ccc_open: bool,
    pub(super) ready: bool,
    pub(super) sub: [Sub; 4],
}

/// A component of a SIG service.
#[derive(Debug, Clone, PartialEq)]
pub struct SigComp {
    pub audio: bool,
    pub id: i32,
    pub port: i32,
    pub ctype: i32,
    pub mime: u32,
    pub sd_type: i32,
}

/// A service of the station information guide.
#[derive(Debug, Clone, PartialEq)]
pub struct SigService {
    pub audio: bool,
    pub number: i32,
    pub name: String,
    pub comps: Vec<SigComp>,
}

pub(super) struct Lot {
    pub(super) info: HdrLotInfo,
    pub(super) frags: Vec<Vec<u8>>,
    pub(super) stored: usize,
    pub(super) bytes: Vec<u8>,
}

/// What happened, for the receiver to report.
#[derive(Debug, Clone, PartialEq)]
pub enum L2Event {
    Log(String),
    /// A program's PSD (ID3) tag changed: the program number.
    Psd(i32),
    /// A LOT file completed: port, lot id.
    LotDone(i32, i32),
    Alert,
    Sig,
}

pub(super) enum HdlcKind {
    Psd,
    Sub,
    Ccc,
}

/// The decoder of everything above L1.
pub struct L2Decoder {
    pub(super) now: f64,
    pub(super) sis: Box<Sis>,
    pub(super) progs: BTreeMap<i32, Prog>,
    pub(super) sig_services: Vec<SigService>,
    pub(super) sig_raw: Vec<u8>,
    pub(super) lots: BTreeMap<(i32, i32), Lot>,
    pub(super) lot_version: u64,
    pub(super) port_count: BTreeMap<i32, (u64, u64)>,
    pub(super) fixed: [Fixed; 3],
    pub(super) pci_ok: [u64; 3],
    pub(super) pci_bad: [u64; 3],
    pub(super) pdus: u64,
    pub(super) aas_ok: u64,
    pub(super) aas_bad: u64,
    pub(super) pids_ok: u64,
    pub(super) pids_bad: u64,
    pub(super) last_psd: f64,
    pub(super) last_data: f64,
    pub events: Vec<L2Event>,
}

impl Default for L2Decoder {
    fn default() -> Self {
        Self::new()
    }
}

pub(super) fn chan(c: usize) -> usize {
    c.min(2)
}
