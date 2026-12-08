// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! WirelessHART DLPDU and network header reader, and the builders of the test signal. Port of core/src/whart/whart_proto.cpp.
//! A DLPDU is an 802.15.4 data frame (0x41, short / long addresses, PAN ID compression) whose first payload byte is the DL
//! specifier (priority, network key flag, packet type), followed by the DL payload, a 4-byte MIC and the FCS. The MIC is
//! shown, never checked (it needs the keys); the network layer payload stays encrypted.

use crate::ieee154::mac::{addr_text, short_text};
use crate::util::{crc16_kermit, le16, le64};

pub const ACK: i32 = 0;
pub const ADVERTISE: i32 = 1;
pub const KEEP_ALIVE: i32 = 2;
pub const DISCONNECT: i32 = 3;
pub const DATA: i32 = 7;

pub const ALARM: i32 = 0;
pub const NORMAL: i32 = 1;
pub const PROCESS_DATA: i32 = 2;
pub const COMMAND: i32 = 3;

const MIC: usize = 4;
const FCS: usize = 2;

pub fn type_name(t: i32) -> &'static str {
    match t {
        ACK => "ACK",
        ADVERTISE => "Advertise",
        KEEP_ALIVE => "Keep-Alive",
        DISCONNECT => "Disconnect",
        DATA => "Data",
        _ => "?",
    }
}

pub fn priority_name(p: i32) -> &'static str {
    match p {
        ALARM => "alarm",
        NORMAL => "normal",
        PROCESS_DATA => "process data",
        COMMAND => "command",
        _ => "?",
    }
}

/// A WirelessHART DLPDU as far as it can be read without keys.
#[derive(Clone, Debug, Default)]
pub struct Dlpdu {
    pub ok: bool,
    pub seq: u8,
    pub network_id: u16,
    pub dest_long: bool,
    pub src_long: bool,
    pub dest_short: u16,
    pub src_short: u16,
    pub dest_ext: u64,
    pub src_ext: u64,
    pub broadcast: bool,
    pub specifier: u8,
    pub priority: i32,
    pub network_key: bool,
    pub ptype: i32,
    pub payload_at: usize,
    pub payload_len: usize,
    pub mic: u32,
    // advertise
    pub asn: u64,
    pub join_control: u8,
    pub channel_map: u16,
    pub map_channels: i32,
    // network header of data
    pub npdu: bool,
    pub net_control: u8,
    pub ttl: u8,
    pub asn_snippet: u16,
    pub graph_id: u16,
    pub net_dest_long: bool,
    pub net_src_long: bool,
    pub net_dest_short: u16,
    pub net_src_short: u16,
    pub net_dest_ext: u64,
    pub net_src_ext: u64,
    pub proxy_route: bool,
    pub proxy: u16,
    pub source_route: bool,
    pub route: Vec<u16>,
    pub info: String,
}

pub fn src_text(d: &Dlpdu) -> String {
    if d.src_long {
        addr_text(d.src_ext)
    } else {
        short_text(d.src_short)
    }
}

pub fn dst_text(d: &Dlpdu) -> String {
    if d.dest_long {
        addr_text(d.dest_ext)
    } else if d.dest_short == 0xFFFF {
        "broadcast".into()
    } else {
        short_text(d.dest_short)
    }
}

pub fn net_src_text(d: &Dlpdu) -> String {
    if !d.npdu {
        src_text(d)
    } else if d.net_src_long {
        addr_text(d.net_src_ext)
    } else {
        short_text(d.net_src_short)
    }
}

pub fn net_dst_text(d: &Dlpdu) -> String {
    if !d.npdu {
        dst_text(d)
    } else if d.net_dest_long {
        addr_text(d.net_dest_ext)
    } else {
        short_text(d.net_dest_short)
    }
}

/// Read a PSDU (with its FCS, already checked); `None` when it is not a WirelessHART DLPDU.
pub fn analyse(p: &[u8]) -> Option<Dlpdu> {
    let n = p.len();
    if n < 16 || p[0] != 0x41 {
        return None;
    }
    let a = p[1];
    if !matches!(a, 0x88 | 0x8C | 0xC8 | 0xCC) {
        return None;
    }
    let mut d = Dlpdu {
        dest_long: a & 0x04 != 0,
        src_long: a & 0x40 != 0,
        ..Dlpdu::default()
    };
    let dl = if d.dest_long { 8 } else { 2 };
    let sl = if d.src_long { 8 } else { 2 };
    let hdr = 5 + dl + sl;
    if n < hdr + 1 + MIC + FCS {
        return None;
    }
    d.seq = p[2];
    d.network_id = le16(p, 3);
    if d.dest_long {
        d.dest_ext = le64(p, 5);
    } else {
        d.dest_short = le16(p, 5);
    }
    if d.src_long {
        d.src_ext = le64(p, 5 + dl);
    } else {
        d.src_short = le16(p, 5 + dl);
    }
    d.broadcast = !d.dest_long && d.dest_short == 0xFFFF;
    d.specifier = p[hdr];
    if d.specifier & 0xC0 != 0 {
        return None;
    }
    d.priority = (d.specifier >> 4 & 3) as i32;
    d.network_key = d.specifier & 8 != 0;
    d.ptype = (d.specifier & 7) as i32;
    d.payload_at = hdr + 1;
    d.payload_len = n - FCS - MIC - d.payload_at;
    d.mic = u32::from_le_bytes([p[n - 6], p[n - 5], p[n - 4], p[n - 3]]);
    let pl = &p[d.payload_at..d.payload_at + d.payload_len];
    let info = match d.ptype {
        ACK => {
            if d.payload_len > 4 {
                return None;
            }
            format!("ACK to {}", dst_text(&d))
        }
        KEEP_ALIVE => {
            if d.payload_len != 0 {
                return None;
            }
            format!("Keep-Alive {} > {}", src_text(&d), dst_text(&d))
        }
        DISCONNECT => {
            if d.payload_len != 0 {
                return None;
            }
            format!("Disconnect from {}", src_text(&d))
        }
        ADVERTISE => {
            // ASN (5), join control (1), channel map size in bits (1), the map, then the graph ID and superframes (not read)
            if !d.broadcast || d.payload_len < 8 {
                return None;
            }
            let asn = (0..5).rev().fold(0u64, |v, i| v << 8 | pl[i] as u64);
            let map_bits = pl[6] as usize;
            let map_bytes = map_bits.div_ceil(8);
            if !(1..=16).contains(&map_bits) || d.payload_len < 7 + map_bytes {
                return None;
            }
            let map = if map_bytes == 1 {
                pl[7] as u16
            } else {
                le16(pl, 7)
            };
            // the sequence number is the low byte of the ASN of the slot the advertisement is sent in
            let diff = (asn.wrapping_sub(d.seq as u64)) & 0xFF;
            if !(diff == 0 || diff == 1 || diff == 0xFF) {
                return None;
            }
            if asn >> 36 != 0 || map == 0 || map & 0x8000 != 0 {
                return None;
            }
            d.asn = asn;
            d.join_control = pl[5];
            d.channel_map = map;
            d.map_channels = map.count_ones() as i32;
            format!(
                "Advertise: ASN {asn}, join control 0x{:02X}, {} channels in the map, from {}",
                d.join_control,
                d.map_channels,
                src_text(&d)
            )
        }
        DATA => {
            if d.payload_len >= 10 {
                let c = pl[0];
                let mut at = 6usize;
                d.net_control = c;
                d.ttl = pl[1];
                d.asn_snippet = le16(pl, 2);
                d.graph_id = le16(pl, 4);
                d.net_dest_long = c & 0x80 != 0;
                d.net_src_long = c & 0x40 != 0;
                let nd = if d.net_dest_long { 8 } else { 2 };
                let ns = if d.net_src_long { 8 } else { 2 };
                let mut good = at + nd + ns <= d.payload_len;
                if good {
                    if d.net_dest_long {
                        d.net_dest_ext = le64(pl, at);
                    } else {
                        d.net_dest_short = le16(pl, at);
                    }
                    at += nd;
                    if d.net_src_long {
                        d.net_src_ext = le64(pl, at);
                    } else {
                        d.net_src_short = le16(pl, at);
                    }
                    at += ns;
                    if c & 0x20 != 0 {
                        if at + 2 <= d.payload_len {
                            d.proxy_route = true;
                            d.proxy = le16(pl, at);
                            at += 2;
                        } else {
                            good = false;
                        }
                    }
                }
                if good && c & 0x10 != 0 {
                    let cnt = if at < d.payload_len {
                        pl[at] as usize
                    } else {
                        99
                    };
                    if cnt <= 15 && at + 1 + 2 * cnt <= d.payload_len {
                        d.source_route = true;
                        d.route = (0..cnt).map(|i| le16(pl, at + 1 + 2 * i)).collect();
                    } else {
                        good = false;
                    }
                }
                d.npdu = good;
            }
            if d.npdu {
                format!(
                    "Data ({}) {} > {}, graph {}, TTL {}{}{}, encrypted",
                    priority_name(d.priority),
                    net_src_text(&d),
                    net_dst_text(&d),
                    d.graph_id,
                    d.ttl,
                    if d.source_route {
                        format!(", source route {} hops", d.route.len())
                    } else {
                        String::new()
                    },
                    if d.proxy_route { ", proxy route" } else { "" }
                )
            } else {
                format!(
                    "Data ({}) {} > {}, network header not readable",
                    priority_name(d.priority),
                    src_text(&d),
                    dst_text(&d)
                )
            }
        }
        _ => return None,
    };
    d.info = info;
    d.ok = true;
    Some(d)
}

/// A DLPDU to build.
#[derive(Clone, Debug, Default)]
pub struct DlBuild {
    pub network_id: u16,
    pub seq: u8,
    pub ptype: i32,
    pub priority: i32,
    pub network_key: bool,
    pub dest_long: bool,
    pub src_long: bool,
    pub dest_short: u16,
    pub src_short: u16,
    pub dest_ext: u64,
    pub src_ext: u64,
    pub payload: Vec<u8>,
    pub mic: u32,
}

pub fn build(b: &DlBuild) -> Vec<u8> {
    let mut v = vec![
        0x41,
        0x88 | if b.src_long { 0x40 } else { 0 } | if b.dest_long { 0x04 } else { 0 },
        b.seq,
    ];
    v.extend_from_slice(&b.network_id.to_le_bytes());
    if b.dest_long {
        v.extend_from_slice(&b.dest_ext.to_le_bytes());
    } else {
        v.extend_from_slice(&b.dest_short.to_le_bytes());
    }
    if b.src_long {
        v.extend_from_slice(&b.src_ext.to_le_bytes());
    } else {
        v.extend_from_slice(&b.src_short.to_le_bytes());
    }
    v.push(((b.priority & 3) << 4 | if b.network_key { 8 } else { 0 } | (b.ptype & 7)) as u8);
    v.extend_from_slice(&b.payload);
    v.extend_from_slice(&b.mic.to_le_bytes());
    let fcs = crc16_kermit(&v);
    v.extend_from_slice(&fcs.to_le_bytes());
    v
}

pub fn build_advertise(asn: u64, join_control: u8, channel_map: u16) -> Vec<u8> {
    let mut v: Vec<u8> = (0..5).map(|i| (asn >> (8 * i)) as u8).collect();
    v.push(join_control);
    v.push(16);
    v.extend_from_slice(&channel_map.to_le_bytes());
    v.extend_from_slice(&1u16.to_le_bytes());
    v
}

/// A network header to build.
#[derive(Clone, Debug, Default)]
pub struct NpduBuild {
    pub ttl: u8,
    pub asn_snippet: u16,
    pub graph_id: u16,
    pub dest_long: bool,
    pub src_long: bool,
    pub dest_short: u16,
    pub src_short: u16,
    pub dest_ext: u64,
    pub src_ext: u64,
    pub proxy: Option<u16>,
    pub route: Option<Vec<u16>>,
    pub secured: Vec<u8>,
}

pub fn build_npdu(b: &NpduBuild) -> Vec<u8> {
    let c = if b.dest_long { 0x80 } else { 0 }
        | if b.src_long { 0x40 } else { 0 }
        | if b.proxy.is_some() { 0x20 } else { 0 }
        | if b.route.is_some() { 0x10 } else { 0 };
    let mut v = vec![c, b.ttl];
    v.extend_from_slice(&b.asn_snippet.to_le_bytes());
    v.extend_from_slice(&b.graph_id.to_le_bytes());
    if b.dest_long {
        v.extend_from_slice(&b.dest_ext.to_le_bytes());
    } else {
        v.extend_from_slice(&b.dest_short.to_le_bytes());
    }
    if b.src_long {
        v.extend_from_slice(&b.src_ext.to_le_bytes());
    } else {
        v.extend_from_slice(&b.src_short.to_le_bytes());
    }
    if let Some(p) = b.proxy {
        v.extend_from_slice(&p.to_le_bytes());
    }
    if let Some(r) = &b.route {
        v.push(r.len() as u8);
        for x in r {
            v.extend_from_slice(&x.to_le_bytes());
        }
    }
    v.extend_from_slice(&b.secured);
    v
}
