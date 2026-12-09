// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// IEEE 802.15.4 / Zigbee frame layers, receive only (no decryption, no keys): the 2.4 GHz spreading table, channel numbers, the MAC
// header (frame type, security, PAN IDs, short and extended addresses, sequence number, frame version), MAC commands, the Zigbee
// beacon payload, the Zigbee NWK header and the APS header where the NWK payload is not encrypted, the vendor of an extended
// address. Port of core/src/zigbee/zigbee_proto.cpp, with the frame builders used by the test signal.

use super::*;

// ------------------------------------------------------------------ builders

/// A MAC frame to build (test signal and tests).
#[derive(Clone, Debug)]
pub struct MacBuild {
    pub ftype: i32,
    pub version: i32,
    pub secured: bool,
    pub ack_req: bool,
    pub pending: bool,
    pub pan_compress: bool,
    pub dest_mode: i32,
    pub src_mode: i32,
    pub seq: u8,
    pub dest_pan: u16,
    pub src_pan: u16,
    pub dest_short: u16,
    pub src_short: u16,
    pub dest_ext: u64,
    pub src_ext: u64,
    pub payload: Vec<u8>,
}

impl Default for MacBuild {
    fn default() -> Self {
        MacBuild {
            ftype: DATA,
            version: 0,
            secured: false,
            ack_req: false,
            pending: false,
            pan_compress: true,
            dest_mode: 2,
            src_mode: 2,
            seq: 0,
            dest_pan: 0x1A62,
            src_pan: 0x1A62,
            dest_short: 0,
            src_short: 0,
            dest_ext: 0,
            src_ext: 0,
            payload: Vec::new(),
        }
    }
}

/// The MAC header and payload (the payload holds any auxiliary security header), FCS added.
pub fn build_mac(b: &MacBuild) -> Vec<u8> {
    let mut v = Vec::new();
    let mut fc = b.ftype & 7;
    if b.secured {
        fc |= 1 << 3;
    }
    if b.pending {
        fc |= 1 << 4;
    }
    if b.ack_req {
        fc |= 1 << 5;
    }
    let comp = b.pan_compress && b.dest_mode != 0 && b.src_mode != 0;
    if comp {
        fc |= 1 << 6;
    }
    fc |= (b.dest_mode & 3) << 10 | (b.version & 3) << 12 | (b.src_mode & 3) << 14;
    v.extend_from_slice(&(fc as u16).to_le_bytes());
    v.push(b.seq);
    if b.dest_mode != 0 {
        v.extend_from_slice(&b.dest_pan.to_le_bytes());
    }
    if b.dest_mode == 2 {
        v.extend_from_slice(&b.dest_short.to_le_bytes());
    } else if b.dest_mode == 3 {
        v.extend_from_slice(&b.dest_ext.to_le_bytes());
    }
    if b.src_mode != 0 && !comp {
        v.extend_from_slice(&b.src_pan.to_le_bytes());
    }
    if b.src_mode == 2 {
        v.extend_from_slice(&b.src_short.to_le_bytes());
    } else if b.src_mode == 3 {
        v.extend_from_slice(&b.src_ext.to_le_bytes());
    }
    v.extend_from_slice(&b.payload);
    let c = crc16_kermit(&v);
    v.extend_from_slice(&c.to_le_bytes());
    v
}

/// A Zigbee beacon payload (15 bytes).
pub fn zb_beacon_payload(
    sp: i32,
    ver: i32,
    router: bool,
    end_dev: bool,
    depth: i32,
    ext_pan: u64,
    upd: i32,
) -> Vec<u8> {
    let mut v = vec![
        0,
        ((sp & 15) | (ver & 15) << 4) as u8,
        ((if router { 4 } else { 0 }) | (depth & 15) << 3 | if end_dev { 0x80 } else { 0 }) as u8,
    ];
    v.extend_from_slice(&ext_pan.to_le_bytes());
    v.extend_from_slice(&[0xFF, 0xFF, 0xFF, upd as u8]);
    v
}

/// A Zigbee NWK frame to build.
#[derive(Clone, Debug)]
pub struct NwkBuild {
    pub ntype: i32,
    pub protocol: i32,
    pub radius: i32,
    pub seq: i32,
    pub secured: bool,
    pub route: bool,
    pub dest: u16,
    pub src: u16,
    pub dest_ext: Option<u64>,
    pub src_ext: Option<u64>,
    pub relays: Vec<u16>,
    pub relay_index: i32,
    pub payload: Vec<u8>,
}

impl Default for NwkBuild {
    fn default() -> Self {
        NwkBuild {
            ntype: 0,
            protocol: 2,
            radius: 30,
            seq: 0,
            secured: false,
            route: true,
            dest: 0,
            src: 0,
            dest_ext: None,
            src_ext: None,
            relays: Vec::new(),
            relay_index: 0,
            payload: Vec::new(),
        }
    }
}

pub fn build_nwk(b: &NwkBuild) -> Vec<u8> {
    let mut v = Vec::new();
    let mut fc = (b.ntype & 3) | (b.protocol & 15) << 2 | if b.route { 1 << 6 } else { 0 };
    if b.secured {
        fc |= 1 << 9;
    }
    if b.dest_ext.is_some() {
        fc |= 1 << 11;
    }
    if b.src_ext.is_some() {
        fc |= 1 << 12;
    }
    if !b.relays.is_empty() {
        fc |= 1 << 10;
    }
    v.extend_from_slice(&(fc as u16).to_le_bytes());
    v.extend_from_slice(&b.dest.to_le_bytes());
    v.extend_from_slice(&b.src.to_le_bytes());
    v.push(b.radius as u8);
    v.push(b.seq as u8);
    if let Some(e) = b.dest_ext {
        v.extend_from_slice(&e.to_le_bytes());
    }
    if let Some(e) = b.src_ext {
        v.extend_from_slice(&e.to_le_bytes());
    }
    if !b.relays.is_empty() {
        v.push(b.relays.len() as u8);
        v.push(b.relay_index as u8);
        for r in &b.relays {
            v.extend_from_slice(&r.to_le_bytes());
        }
    }
    v.extend_from_slice(&b.payload);
    v
}
