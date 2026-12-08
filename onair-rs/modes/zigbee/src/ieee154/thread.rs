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

fn coap_code(c: u8) -> String {
    let mut s = format!("{}.{:02}", c >> 5, c & 31);
    s += match c {
        0x01 => " GET",
        0x02 => " POST",
        0x03 => " PUT",
        0x04 => " DELETE",
        0x41 => " Created",
        0x44 => " Changed",
        0x45 => " Content",
        _ => "",
    };
    s
}

/// Reads an 802.15.4 frame (already parsed by `mac::parse`) for what Thread puts in it.
pub fn analyse(zf: &mac::Frame, psdu: &[u8]) -> ThreadFrame {
    let mut t = ThreadFrame {
        version: -1,
        mesh_hops: -1,
        frag_offset: -1,
        src_port: -1,
        dst_port: -1,
        next_header: -1,
        mle_command: -1,
        encrypted: zf.encrypted,
        ..ThreadFrame::default()
    };
    if !zf.ok || zf.payload_at + zf.payload_len > psdu.len() {
        return t;
    }
    let p = &psdu[zf.payload_at..zf.payload_at + zf.payload_len];
    let pl = p.len();
    if zf.ftype == BEACON && !zf.encrypted && pl >= 26 && p[pl - 26] == 3 {
        let q = &p[pl - 26..];
        t.beacon = true;
        t.version = (q[1] >> 4) as i32;
        t.network_name = q[2..18]
            .iter()
            .take_while(|&&c| c != 0)
            .map(|&c| {
                if (32..127).contains(&c) {
                    c as char
                } else {
                    '?'
                }
            })
            .collect();
        t.ext_pan = q[18..26].iter().fold(0u64, |v, &b| v << 8 | b as u64);
        t.info = format!(
            "Thread beacon, network \"{}\", ext PAN {}, version {}{}",
            t.network_name,
            hex(&q[18..26], ":"),
            t.version,
            if zf.assoc_permit {
                ", joining open"
            } else {
                ""
            }
        );
        return t;
    }
    if zf.ftype != DATA {
        t.info = zf.info.clone();
        return t;
    }
    if zf.encrypted {
        t.info = format!(
            "Thread data, link-layer AES-CCM encrypted (level {}, key index {}, counter {}), {} bytes: content not readable without the network key",
            zf.sec_level, zf.sec_key_index, zf.frame_counter, pl
        );
        return t;
    }
    let mut i = 0usize;
    let mut what = String::new();
    while i < pl {
        let d0 = p[i];
        if d0 >> 6 == 2 {
            t.lowpan = true;
            t.mesh = true;
            let v = d0 >> 5 & 1 != 0;
            let f = d0 >> 4 & 1 != 0;
            let mut hops = (d0 & 15) as i32;
            let mut k = 1;
            if hops == 15 {
                if pl < i + 2 {
                    break;
                }
                hops = p[i + 1] as i32;
                k = 2;
            }
            t.mesh_hops = hops;
            let a1 = if v { 2 } else { 8 };
            let a2 = if f { 2 } else { 8 };
            if pl < i + k + a1 + a2 {
                break;
            }
            let addr = |at: usize, len: usize| {
                if len == 2 {
                    format!("0x{:02X}{:02X}", p[at], p[at + 1])
                } else {
                    hex(&p[at..at + len], "")
                }
            };
            t.mesh_orig = addr(i + k, a1);
            t.mesh_final = addr(i + k + a1, a2);
            i += k + a1 + a2;
            what += "mesh, ";
            continue;
        }
        if d0 >> 3 == 0x18 || d0 >> 3 == 0x1C {
            let first = d0 >> 3 == 0x18;
            if pl < i + if first { 4 } else { 5 } {
                break;
            }
            t.lowpan = true;
            t.frag = true;
            t.frag_size = ((d0 & 7) as i32) << 8 | p[i + 1] as i32;
            t.frag_tag = (p[i + 2] as i32) << 8 | p[i + 3] as i32;
            t.frag_offset = if first { 0 } else { p[i + 4] as i32 * 8 };
            i += if first { 4 } else { 5 };
            what += &format!(
                "fragment tag {} ({} bytes{}), ",
                t.frag_tag,
                t.frag_size,
                if first { ", first" } else { "" }
            );
            if !first {
                i = pl;
                break;
            }
            continue;
        }
        break;
    }
    if i < pl && p[i] >> 5 == 3 && pl >= i + 2 {
        t.lowpan = true;
        t.iphc = true;
        let (b0, b1) = (p[i], p[i + 1]);
        i += 2;
        let tf = b0 >> 3 & 3;
        let nh = b0 >> 2 & 1 != 0;
        let hlim = b0 & 3;
        let cid = b1 >> 7 & 1 != 0;
        let sac = b1 >> 6 & 1 != 0;
        let sam = b1 >> 4 & 3;
        let m = b1 >> 3 & 1 != 0;
        let dac = b1 >> 2 & 1 != 0;
        let dam = b1 & 3;
        if cid {
            i += 1;
        }
        i += [4, 3, 1, 0][tf as usize];
        if !nh {
            if i < pl {
                t.next_header = p[i] as i32;
            }
            i += 1;
        }
        if hlim == 0 {
            i += 1;
        }
        let addr = |len: usize, tag: &str, i: &mut usize| -> Option<String> {
            if *i + len > pl {
                *i = pl + 1;
                return None;
            }
            let s = if len == 16 {
                format!("{tag} {}", hex(&p[*i..*i + 16], ":"))
            } else if len > 0 {
                format!("{tag} (inline {len} bytes {})", hex(&p[*i..*i + len], ":"))
            } else {
                String::new()
            };
            *i += len;
            Some(s)
        };
        let sl = if sac {
            [0, 8, 2, 0][sam as usize]
        } else {
            [16, 8, 2, 0][sam as usize]
        };
        let src = addr(sl, "src", &mut i).unwrap_or_default();
        let dl = if !m {
            if dac {
                [0, 8, 2, 0][dam as usize]
            } else {
                [16, 8, 2, 0][dam as usize]
            }
        } else if dac {
            if dam == 0 { 6 } else { 0 }
        } else {
            [16, 6, 4, 1][dam as usize]
        };
        let dst = if i <= pl {
            addr(dl, if m { "dst multicast" } else { "dst" }, &mut i).unwrap_or_default()
        } else {
            String::new()
        };
        if i > pl {
            t.info = what + "6LoWPAN IPHC (truncated)";
            return t;
        }
        if nh && i < pl && p[i] & 0xF8 == 0xF0 {
            let c = p[i] >> 2 & 1 != 0;
            let pp = p[i] & 3;
            i += 1;
            t.udp = true;
            let be = |a: usize| (p[a] as i32) << 8 | p[a + 1] as i32;
            if pp == 0 && i + 4 <= pl {
                t.src_port = be(i);
                t.dst_port = be(i + 2);
                i += 4;
            } else if pp == 1 && i + 3 <= pl {
                t.src_port = be(i);
                t.dst_port = 0xF000 | p[i + 2] as i32;
                i += 3;
            } else if pp == 2 && i + 3 <= pl {
                t.src_port = 0xF000 | p[i] as i32;
                t.dst_port = be(i + 1);
                i += 3;
            } else if pp == 3 && i < pl {
                t.src_port = 0xF0B0 | (p[i] >> 4) as i32;
                t.dst_port = 0xF0B0 | (p[i] & 15) as i32;
                i += 1;
            } else {
                t.udp = false;
            }
            if !c {
                i += 2;
            }
        } else if !nh && t.next_header == 17 && i + 8 <= pl {
            t.udp = true;
            t.src_port = (p[i] as i32) << 8 | p[i + 1] as i32;
            t.dst_port = (p[i + 2] as i32) << 8 | p[i + 3] as i32;
            i += 8;
        }
        what += "6LoWPAN IPHC";
        if !src.is_empty() {
            what += ", ";
            what += &src;
        }
        if !dst.is_empty() {
            what += ", ";
            what += &dst;
        }
        if t.udp {
            let sd = service_of_port(t.dst_port);
            t.service = if sd.is_empty() {
                service_of_port(t.src_port)
            } else {
                sd
            }
            .to_string();
            what += &format!(
                ", UDP {} > {}{}{}",
                t.src_port,
                t.dst_port,
                if t.service.is_empty() { "" } else { " " },
                t.service
            );
            if i < pl && (t.src_port == MLE_PORT || t.dst_port == MLE_PORT) {
                t.mle = true;
                if p[i] == 0xFF && i + 1 < pl {
                    t.mle_command = p[i + 1] as i32;
                    let nm = mle_command_name(t.mle_command);
                    let nm = if nm.is_empty() {
                        format!("command {}", t.mle_command)
                    } else {
                        nm.to_string()
                    };
                    what += &format!(", MLE {nm} (not secured)");
                } else if p[i] == 0 {
                    t.mle_secured = true;
                    what += ", MLE secured with AES-CCM (command encrypted)";
                } else {
                    what += ", MLE";
                }
            } else if i + 4 <= pl
                && [COAP_PORT, TMF_PORT]
                    .iter()
                    .any(|&q| t.dst_port == q || t.src_port == q)
                && p[i] >> 6 == 1
            {
                t.coap = true;
                const TYPES: [&str; 4] = ["CON", "NON", "ACK", "RST"];
                what += &format!(
                    ", CoAP {} {}",
                    TYPES[(p[i] >> 4 & 3) as usize],
                    coap_code(p[i + 1])
                );
            }
            if !t.mle
                && !t.coap
                && i < pl
                && (t.src_port == MATTER_PORT || t.dst_port == MATTER_PORT)
                && let Some(h) = parse_matter_header(&p[i..])
            {
                what += ", ";
                what += &matter_summary(&h);
                t.matter = Some(h);
            }
        } else if t.next_header == 58 {
            what += ", ICMPv6";
        } else if nh {
            what += ", compressed next header";
        }
        t.info = what;
        return t;
    }
    if t.lowpan {
        t.info = if what.is_empty() {
            "6LoWPAN".into()
        } else {
            what[..what.len().saturating_sub(2)].to_string()
        };
        return t;
    }
    if pl >= 1 && p[0] == 0x41 {
        t.info = "6LoWPAN uncompressed IPv6 header".into();
        t.lowpan = true;
        return t;
    }
    t.info = format!("Data, {pl} bytes (not 6LoWPAN)");
    t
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
