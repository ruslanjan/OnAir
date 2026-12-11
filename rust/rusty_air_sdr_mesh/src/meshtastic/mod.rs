// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meshtastic packets after decryption: the 16 byte radio header and the `Data` protobuf (portnum first) with the port payloads Text, Position, NodeInfo,
//! Telemetry, Routing, Traceroute and NeighborInfo turned into one detail line plus at most one node update or text message. Sources: meshtastic/firmware
//! src/mesh/RadioInterface.h (PacketHeader, flag masks) and meshtastic/protobufs mesh.proto (Data, Position, User, Routing, RouteDiscovery, NeighborInfo),
//! portnums.proto, telemetry.proto, config.proto. The AES-CTR decryption and the channel table stay in C++ (they need keys).
use crate::abi::{Message, Node, S2048, S64};
use crate::names::{self, Entry, HW_MODELS, PORT_NUMS, ROUTING_ERRORS};
use crate::pb::Reader;
use rusty_air_sdr_common::text::Buf;

mod node;
mod routing;
mod telemetry;

use node::{map_report, nodeinfo, position, waypoint};
use routing::{neighbors, store_forward, traceroute};
use telemetry::{paxcount, telemetry};

/// The 16 byte header in front of the payload (RadioInterface.h PacketHeader): destination, sender, packet id (little endian), flags, channel hash, next
/// hop, relay node.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Header {
    pub to: u32,
    pub from: u32,
    pub id: u32,
    /// Bits 0..2 hop limit, 3 want-ack, 4 via MQTT, 5..7 hop start.
    pub flags: u8,
    pub channel: u8,
    pub next_hop: u8,
    pub relay: u8,
}

/// Reads the header; `None` when fewer than 16 bytes.
pub fn parse_header(p: &[u8]) -> Option<Header> {
    if p.len() < 16 {
        return None;
    }
    let le = |i: usize| u32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
    Some(Header { to: le(0), from: le(4), id: le(8), flags: p[12], channel: p[13], next_hop: p[14], relay: p[15] })
}

/// The Data protobuf of a packet (mesh.proto Data), payload is a slice of the decrypted bytes.
#[derive(Default)]
pub struct Data<'a> {
    pub portnum: i32,
    pub payload: &'a [u8],
    pub want_response: bool,
    pub dest: u32,
    pub source: u32,
    pub request_id: u32,
    pub reply_id: u32,
    /// Data.emoji (field 8): 1 marks a reaction to the message it names.
    pub emoji: u32,
}

/// The firmware accepts any Data that parses and has a portnum; to avoid taking random bytes from a wrong key for a message the portnum must also come
/// first (nanopb writes fields in order and the portnum is never zero for real traffic, at most 511 here). Fields above 10 are not part of Data.
pub fn parse_data(p: &[u8]) -> Option<Data<'_>> {
    let mut r = Reader::new(p);
    let mut d = Data::default();
    let mut first = true;
    while let Some(f) = r.next() {
        if f.num > 10 {
            return None;
        }
        if first {
            if f.num != 1 || f.wire != 0 || f.value == 0 || f.value > 511 {
                return None;
            }
            first = false;
        }
        match f.num {
            1 if f.wire == 0 => d.portnum = f.value as i32,
            2 if f.wire == 2 => d.payload = f.data,
            3 => d.want_response = f.value != 0,
            4 => d.dest = f.value as u32,
            5 => d.source = f.value as u32,
            6 => d.request_id = f.value as u32,
            7 => d.reply_id = f.value as u32,
            8 if f.wire == 5 => d.emoji = f.value as u32,
            _ => {}
        }
    }
    if r.ok() && !first {
        Some(d)
    } else {
        None
    }
}

/// `!%08x` of a node number.
pub fn node_id(w: &mut Buf, n: u32) {
    w.byte(b'!');
    w.hex(n as u64, 8, false);
}

/// `^all` for the broadcast address, else the node id text.
fn node_str(w: &mut Buf, n: u32) {
    if n == 0xFFFF_FFFF {
        w.str("^all");
    } else {
        node_id(w, n);
    }
}

/// Hardware model name, or `HW_<n>`.
pub fn hw_model_name(w: &mut Buf, hw: i32) {
    match names::name(&HW_MODELS, hw) {
        Some(n) => w.str(n),
        None => {
            w.str("HW_");
            w.idec(hw as i64);
        }
    }
}

/// Port name, or `PORT_<n>`.
pub fn port_name(w: &mut Buf, port: i32) {
    match names::name(&PORT_NUMS, port) {
        Some(n) => w.str(n),
        None => {
            w.str("PORT_");
            w.idec(port as i64);
        }
    }
}

/// Text with control characters (except newline) replaced by blanks; other bytes, UTF-8 included, are kept.
fn clean_text(w: &mut Buf, p: &[u8]) {
    for &c in p {
        w.byte(if c < 0x20 && c != b'\n' { b' ' } else { c });
    }
}

/// `s` if at most `n` bytes, else its first `n` bytes and "...", cut before a UTF-8 character that would not fit whole.
fn clip(w: &mut Buf, s: &[u8], n: usize) {
    if s.len() <= n {
        w.bytes(s);
    } else {
        let mut k = n;
        while k > 0 && s[k] & 0xC0 == 0x80 {
            k -= 1;
        }
        w.bytes(&s[..k]);
        w.str("...");
    }
}

/// What the packet is known for after decoding a port: the detail line and a node update or a text message.
#[derive(Default)]
pub struct Decoded {
    pub detail: S2048,
    pub node: Option<Node>,
    pub message: Option<Message>,
}

/// Context of the packet around the Data: sender, destination and the hop / id fields of the header.
pub struct Ctx {
    pub from: u32,
    pub to: u32,
    pub hop_start: i32,
    pub hop_limit: i32,
    pub packet_id: u32,
}

/// Decodes the payload of the port in `d` (the port payload formats of mesh.proto / telemetry.proto) into a detail line and the records.
pub fn decode_port(d: &Data, c: &Ctx) -> Decoded {
    let mut out = Decoded::default();
    let mut from_id = S64::default();
    from_id.write(|w| node_id(w, c.from));
    match d.portnum {
        1 => {
            let mut m = Message::default();
            m.from.set(from_id.as_bytes());
            m.to.write(|w| node_str(w, c.to));
            m.text.write(|w| clean_text(w, d.payload));
            m.hops = if c.hop_start > 0 { c.hop_start - c.hop_limit } else { -1 };
            m.packet_id = c.packet_id;
            m.reply_id = d.reply_id;
            out.detail.write(|w| {
                if d.emoji != 0 {
                    w.str("reaction: ");
                }
                clip(w, m.text.as_bytes(), 80);
                if d.reply_id != 0 {
                    w.str(" (reply)");
                }
            });
            out.message = Some(m);
        }
        3 => position(d, &from_id, &mut out),
        8 => waypoint(d, &mut out),
        10 | 11 | 32 | 66 => {
            // plain text ports: detection sensor, alert, reply, range test
            let label: &str = match d.portnum {
                10 => "sensor: ",
                11 => "ALERT: ",
                32 => "reply: ",
                _ => "range test: ",
            };
            out.detail.write(|w| {
                w.str(label);
                clip(w, d.payload, 120);
            });
        }
        34 => paxcount(d, &mut out),
        65 => store_forward(d, &mut out),
        73 => map_report(d, &mut out),
        4 => nodeinfo(d, &from_id, &mut out),
        67 => telemetry(d, &mut out),
        5 => {
            let mut r = Reader::new(d.payload);
            let mut err = 0i32;
            let mut has_route = false;
            while let Some(f) = r.next() {
                if f.num == 3 && f.wire == 0 {
                    err = f.value as i32;
                } else if (f.num == 1 || f.num == 2) && f.wire == 2 {
                    has_route = true;
                }
            }
            out.detail.write(|w| {
                if has_route {
                    w.str("route discovery");
                } else if err == 0 {
                    w.str("ack of ");
                    w.hex(d.request_id as u64, 8, false);
                } else {
                    w.str("error ");
                    w.str(names::name(&ROUTING_ERRORS, err).unwrap_or("?"));
                    w.str(" for ");
                    w.hex(d.request_id as u64, 8, false);
                }
            });
        }
        70 => traceroute(d, c, &from_id, &mut out),
        71 => neighbors(d, &mut out),
        _ => out.detail.write(|w| {
            w.udec(d.payload.len() as u64);
            w.str(" bytes");
        }),
    }
    out
}

/// Public key bytes as lower case hex; MAC address bytes as colon separated pairs.
fn hex_bytes(w: &mut Buf, p: &[u8]) {
    for b in p {
        w.hex(u64::from(*b), 2, false);
    }
}

fn mac_text(w: &mut Buf, p: &[u8]) {
    for (i, b) in p.iter().enumerate() {
        if i > 0 {
            w.byte(b':');
        }
        w.hex(u64::from(*b), 2, false);
    }
}

/// The name of enum value `v` in `t`, or `prefix` and the number.
fn enum_name(w: &mut Buf, t: &[Entry], prefix: &str, v: u64) {
    match names::name(t, v as i32) {
        Some(n) => w.str(n),
        None => {
            w.str(prefix);
            w.udec(v);
        }
    }
}
