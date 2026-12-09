// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ADS-L 4 SRD-860 (EASA, Issue 2): the air format of the European light-aviation iConspicuity link.
//!
//! * M-band 868.2 / 868.4 MHz: GFSK BT 0.5, +-50 kHz, 100 kchip/s, Manchester (1 = chips 01) over sync and packet.
//! * O-band LDR 869.525 MHz: GFSK BT 1.0, +-12.5 kHz, 38.4 kchip/s, a fixed legacy header, the packet, CRC-8.
//! * O-band HDR 869.525 MHz: GMSK BT 0.5, 200 kchip/s.
//!
//! Packet = length, network header (version, signature flag, key index, parity type), ADS-L data, parity. The data is XXTEA scrambled
//! with the published all-zero key (key index 0) or sent clear (3); 1 and 2 are reserved. Integers are little endian, bit offsets count
//! from the least significant bit; the CRC-24 goes on air most significant byte first.

use crate::rs::Rs;
use std::sync::OnceLock;

mod pack_traffic;
mod parse_network;

pub use pack_traffic::*;
pub use parse_network::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Band {
    M0 = 0,
    M1 = 1,
    Ldr = 2,
    Hdr = 3,
}

pub const BANDS: [Band; 4] = [Band::M0, Band::M1, Band::Ldr, Band::Hdr];

/// Four preamble 1s, the 0101 of the "1001 1001" tail, sync 0x72 0x4B.
pub const SYNC_M: u32 = 0xF5724B;
/// Eight preamble chips, sync 0xB4 0x2B.
pub const SYNC_LDR: u32 = 0xAAB42B;
/// Eight preamble chips, sync 0x2D 0xD4.
pub const SYNC_HDR: u32 = 0xAA2DD4;
pub const SYNC_BITS: u32 = 24;
pub const LDR_HEADER: [u8; 6] = [0x00, 0x00, 0x00, 0x00, 0x18, 0x71];
pub const TRAFFIC_NET_BYTES: usize = 24;
pub const STATUS_NET_BYTES: usize = 16;
pub const MAX_TARGETS: usize = 10;
pub const RS_PARITY: usize = 32;

pub const TYPE_TRAFFIC: u8 = 2;
pub const TYPE_STATUS: u8 = 3;
pub const TYPE_UPLINK: u8 = 4;
pub const TYPE_FISB: u8 = 5;
pub const TYPE_REMOTE_ID: u8 = 6;

pub const AMT_RANDOM: u8 = 0;
pub const AMT_ICAO: u8 = 5;
pub const AMT_FLARM: u8 = 6;
pub const AMT_OGN: u8 = 7;
pub const AMT_FANET: u8 = 8;

const DELTA: u32 = 0x9e37_79b9;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Traffic {
    pub amt: u8,
    pub addr: u32,
    pub relay: bool,
    /// Quarter seconds, 0 - 59.
    pub time_q: u32,
    /// 0 undefined, 1 ground, 2 airborne.
    pub flight_state: u32,
    pub category: u32,
    pub emergency: u32,
    pub pos: Option<(f64, f64)>,
    /// Metres above the WGS-84 ellipsoid.
    pub alt_m: Option<i32>,
    pub speed_ms: Option<f64>,
    pub climb_ms: Option<f64>,
    pub track_deg: Option<f64>,
    pub sil: u32,
    pub design: u32,
    pub nic: u32,
    pub h_acc: u32,
    pub v_acc: u32,
    pub vel_acc: u32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Status {
    pub max_version: u32,
    pub m_rx: u32,
    pub ldr_rx: u32,
    pub hdr_rx: u32,
    pub mobile: u32,
    pub econ_rx: u32,
    pub econ_tx: u32,
    pub xpdr: u32,
    pub traffic_client: bool,
    pub fis_client: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Kind {
    Bad,
    Reserved,
    Encrypted,
    Traffic,
    Status,
    Uplink,
    Other,
}

#[derive(Clone, Debug)]
pub struct Parsed {
    pub kind: Kind,
    pub version: u8,
    pub key_index: u8,
    pub typ: u8,
    pub signature: bool,
    pub fec: bool,
    pub relay: bool,
    pub amt: u8,
    pub addr: u32,
    pub targets: Vec<Traffic>,
    pub status: Status,
}

#[cfg(test)]
mod tests;
