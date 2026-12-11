// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Thread on top of IEEE 802.15.4, receive only: what a sniffer can show without the network key. Thread beacons (protocol id 3:
//! network name, extended PAN ID, version); for frames without MAC security the 6LoWPAN headers (mesh header, fragment headers, IPHC
//! with inline addresses, UDP ports, next header) and what the UDP port says (MLE 19788, CoAP 5683, Thread Management 61631,
//! Joiner 1000, Matter 5540 with its clear message header). Link-layer encrypted frames are reported as encrypted. Port of
//! core/src/thread/thread_proto.cpp and matter_header.h (the Matter header layout follows connectedhomeip, Apache-2.0,
//! Copyright 2020-2021 Project CHIP Authors). Nothing is decrypted.

use super::mac::{self, BEACON, DATA};
use crate::util::hex;

mod analysis;

pub use analysis::*;

pub const MLE_PORT: i32 = 19788;
pub const COAP_PORT: i32 = 5683;
pub const TMF_PORT: i32 = 61631;
pub const JOINER_PORT: i32 = 1000;
pub const MATTER_PORT: i32 = 5540;

pub fn mle_command_name(c: i32) -> &'static str {
    match c {
        0 => "Link Request",
        1 => "Link Accept",
        2 => "Link Accept and Request",
        3 => "Link Reject",
        4 => "Advertisement",
        7 => "Data Request",
        8 => "Data Response",
        9 => "Parent Request",
        10 => "Parent Response",
        11 => "Child ID Request",
        12 => "Child ID Response",
        13 => "Child Update Request",
        14 => "Child Update Response",
        15 => "Announce",
        16 => "Discovery Request",
        17 => "Discovery Response",
        _ => "",
    }
}

pub fn service_of_port(p: i32) -> &'static str {
    match p {
        MLE_PORT => "MLE",
        COAP_PORT => "CoAP",
        TMF_PORT => "Thread Management (CoAP)",
        JOINER_PORT => "Joiner",
        MATTER_PORT => "Matter",
        _ => "",
    }
}

/// The clear header of a Matter message (Matter core spec 4.4).
#[derive(Clone, Debug, Default)]
pub struct MatterHeader {
    pub session_id: u16,
    pub counter: u32,
    pub src_node: Option<u64>,
    pub dst_node: Option<u64>,
    pub dst_group: Option<u16>,
    pub control: bool,
    pub session_type: i32,
    pub payload_len: usize,
}

impl MatterHeader {
    pub fn secured(&self) -> bool {
        !(self.session_type == 0 && self.session_id == 0)
    }
}

pub fn parse_matter_header(p: &[u8]) -> Option<MatterHeader> {
    let n = p.len();
    if n < 8 {
        return None;
    }
    let (f, s) = (p[0], p[3]);
    if f >> 4 != 0 {
        return None;
    }
    let node = f & 1 != 0;
    let group = f & 2 != 0;
    if node && group {
        return None;
    }
    let st = (s & 3) as i32;
    if st > 1 || (group && st != 1) {
        return None;
    }
    let le = |at: usize, len: usize| (0..len).fold(0u64, |v, k| v | (p[at + k] as u64) << (8 * k));
    let mut h = MatterHeader {
        session_type: st,
        control: s & 0x40 != 0,
        session_id: le(1, 2) as u16,
        counter: le(4, 4) as u32,
        ..MatterHeader::default()
    };
    let mut o = 8;
    if f & 4 != 0 {
        if n < o + 8 {
            return None;
        }
        h.src_node = Some(le(o, 8));
        o += 8;
    }
    if node {
        if n < o + 8 {
            return None;
        }
        h.dst_node = Some(le(o, 8));
        o += 8;
    }
    if group {
        if n < o + 2 {
            return None;
        }
        h.dst_group = Some(le(o, 2) as u16);
        o += 2;
    }
    if s & 0x20 != 0 {
        if n < o + 2 {
            return None;
        }
        let mx = le(o, 2) as usize;
        o += 2;
        if mx > n - o {
            return None;
        }
        o += mx;
    }
    h.payload_len = n - o;
    Some(h)
}

fn matter_summary(h: &MatterHeader) -> String {
    let mut s = format!(
        "Matter message: session {}, counter {}",
        h.session_id, h.counter
    );
    if let Some(v) = h.src_node {
        s += &format!(", from node 0x{v:016X}");
    }
    if let Some(v) = h.dst_node {
        s += &format!(", to node 0x{v:016X}");
    }
    if let Some(v) = h.dst_group {
        s += &format!(", to group 0x{v:04X}");
    }
    if h.control {
        s += ", control message";
    }
    if h.secured() {
        s += &format!(", payload encrypted, {} bytes", h.payload_len);
    } else {
        s += &format!(
            ", unsecured session, payload not encrypted, {} bytes (not decoded)",
            h.payload_len
        );
    }
    s
}

/// What Thread puts in an 802.15.4 frame.
#[derive(Clone, Debug, Default)]
pub struct ThreadFrame {
    pub beacon: bool,
    pub network_name: String,
    pub ext_pan: u64,
    pub version: i32,
    pub encrypted: bool,
    pub lowpan: bool,
    pub mesh: bool,
    pub frag: bool,
    pub iphc: bool,
    pub mesh_hops: i32,
    pub mesh_orig: String,
    pub mesh_final: String,
    pub frag_size: i32,
    pub frag_tag: i32,
    pub frag_offset: i32,
    pub udp: bool,
    pub src_port: i32,
    pub dst_port: i32,
    pub next_header: i32,
    pub service: String,
    pub mle: bool,
    pub mle_secured: bool,
    pub mle_command: i32,
    pub coap: bool,
    pub matter: Option<MatterHeader>,
    pub info: String,
}

/// A Thread beacon payload (after the superframe, GTS and pending fields): protocol 3, version, name, extended PAN ID.
pub fn beacon_payload(name: &str, ext_pan: u64, version: u8, joinable: bool) -> Vec<u8> {
    let mut v = vec![3u8, version << 4 | if joinable { 1 } else { 0 }];
    let mut nm = [0u8; 16];
    for (d, s) in nm.iter_mut().zip(name.bytes()) {
        *d = s;
    }
    v.extend_from_slice(&nm);
    v.extend_from_slice(&ext_pan.to_be_bytes());
    v
}
