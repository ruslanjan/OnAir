// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat-C TDM packets (port of inmc_pkt.cpp and inmc_egc.cpp): a decoded 640-byte frame -> bulletin board, signalling
//! channel and EGC (SafetyNET / FleetNET) messages assembled across packets and frames, with the NAVAREA / METAREA, subject and
//! warning number read from the text; and the builders of the test signal. The EGC address bytes are shown as hex, not decoded
//! (their layout is not in a public specification).

use super::code::{FRAME_BYTES, FRAME_SECONDS, packet_check_ok, packet_check_set};
use std::collections::BTreeMap;

mod classify_egc;
mod frame_parser;

pub use classify_egc::*;
pub use frame_parser::*;

const LTRS: [u8; 32] = [
    0, b'E', b'\n', b'A', b' ', b'S', b'I', b'U', b'\r', b'D', b'R', b'J', b'N', b'F', b'C', b'K',
    b'T', b'Z', b'L', b'W', b'H', b'Y', b'P', b'Q', b'O', b'B', b'G', 0, b'M', b'X', b'V', 0,
];
const FIGS: [u8; 32] = [
    0, b'3', b'\n', b'-', b' ', b'\'', b'8', b'7', b'\r', 0, b'4', 0, b',', b'!', b':', b'(', b'5',
    b'+', b')', b'2', b'$', b'6', b'0', b'1', b'9', b'?', b'&', 0, b'.', b'/', b';', 0,
];

#[derive(Clone, Debug, Default, PartialEq)]
pub struct EgcInfo {
    pub area: String,
    pub subject: String,
    pub ident: String,
}

// ---- builders ----

#[derive(Clone, Debug)]
pub struct BulletinBoard {
    pub network_version: u8,
    pub frame_no: u16,
    pub signalling_channel: u8,
    pub count: u8,
    pub channel_type: u8,
    pub local: u8,
    pub sat: u8,
    pub les: u8,
    pub status: u8,
    pub services: u16,
    pub random_interval: u8,
}

#[derive(Clone, Debug)]
pub struct EgcPacket {
    pub desc: u8,
    pub service: u8,
    pub continuation: bool,
    pub priority: u8,
    pub repetition: u8,
    pub msg_id: u16,
    pub packet_no: u8,
    pub presentation: u8,
    pub address: Vec<u8>,
    pub payload: Vec<u8>,
}

// ---- parser ----

#[derive(Clone, Debug, Default)]
pub struct NcsInfo {
    pub valid: bool,
    pub network_version: u8,
    pub frame_no: u32,
    pub signalling_channel: u8,
    pub channel_type: u8,
    pub channel_type_name: &'static str,
    pub sat: i32,
    pub les_id: i32,
    pub status_text: String,
    pub services: u16,
    pub signalling_uplink_mhz: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Message {
    pub id: u16,
    pub service: u8,
    pub priority: u8,
    pub repetition: u8,
    pub presentation: u8,
    pub area_hex: String,
    pub sat: i32,
    pub les_id: i32,
    pub packets: usize,
    pub complete: bool,
    pub seen: u32,
    pub frame_no: u32,
    pub text: String,
    pub info: EgcInfo,
}

struct Slot {
    msg: Message,
    parts: BTreeMap<u32, Vec<u8>>,
    last_key: Option<u32>,
    pass_keys: Vec<u32>,
    counted: bool,
    order: u64,
    /// the decode of this broadcast went out
    reported: bool,
}

pub const MAX_SLOTS: usize = 150;

#[derive(Default)]
pub struct FrameParser {
    pub ncs: NcsInfo,
    slots: Vec<Slot>,
    pub pkt_ok: BTreeMap<u8, u64>,
    pub pkt_bad: BTreeMap<u8, u64>,
    pub packets_ok: u64,
    pub packets_bad: u64,
    pub message_count: u64,
    mfp: Vec<u8>,
    mfp_total: usize,
    cur_frame: u32,
    order: u64,
}

#[cfg(test)]
mod tests;
