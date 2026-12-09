// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GSE (ETSI TS 102 606-1) in DVB-S2 BB frames: de-encapsulation and reassembly, the variants seen on real links, the
//! encapsulator for test signals, and the high-efficiency mode (GSE-HEM) deframer.
//!
//! Ported from `core/src/dvbs/dvbs_ip.cpp`, adapted there from DecSAT by Arclamp (CasualArclamp), GPL-3.0-or-later
//! (crate decsat-gse), which credits dontlookup's parsers (MIT) for the two GSE variants. See THIRD_PARTY.md.

use super::{IpInfo, blind_ipv4_search, crc32_mpeg2, crc32_msb, parse_ip};
use std::collections::{BTreeMap, VecDeque};

/// What GSE_LENGTH counts: the bytes after the 2-byte header (the standard), or the header too.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LengthMode {
    Standard,
    HeaderIncluded,
}

/// The fragment id: one 8-bit id (the standard), or a 6-bit id and a 2-bit counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FragMode {
    Plain,
    Split,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Variant {
    pub length: LengthMode,
    pub frag: FragMode,
}

impl Default for Variant {
    fn default() -> Self {
        VARIANTS[0]
    }
}

/// The standard first.
pub const VARIANTS: [Variant; 4] = [
    Variant {
        length: LengthMode::Standard,
        frag: FragMode::Plain,
    },
    Variant {
        length: LengthMode::Standard,
        frag: FragMode::Split,
    },
    Variant {
        length: LengthMode::HeaderIncluded,
        frag: FragMode::Plain,
    },
    Variant {
        length: LengthMode::HeaderIncluded,
        frag: FragMode::Split,
    },
];

impl Variant {
    pub fn label(&self) -> &'static str {
        match (self.length, self.frag) {
            (LengthMode::Standard, FragMode::Plain) => "standard",
            (LengthMode::Standard, FragMode::Split) => "split frag id",
            (LengthMode::HeaderIncluded, FragMode::Plain) => "length incl. header",
            (LengthMode::HeaderIncluded, FragMode::Split) => "length incl. header, split frag id",
        }
    }
    fn gse_length(&self, body: usize) -> usize {
        if self.length == LengthMode::Standard {
            body
        } else {
            body + 2
        }
    }
}

/// A GSE label: 0 six bytes, 1 three bytes, 2 none (broadcast).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Label {
    pub kind: u8,
    pub b: [u8; 6],
}

impl Default for Label {
    fn default() -> Self {
        Label { kind: 2, b: [0; 6] }
    }
}

impl Label {
    pub fn six(b: [u8; 6]) -> Label {
        Label { kind: 0, b }
    }
    pub fn size(&self) -> usize {
        match self.kind {
            0 => 6,
            1 => 3,
            _ => 0,
        }
    }
    /// "00:01:02:03:04:05", "01:02:03" or "broadcast".
    pub fn text(&self) -> String {
        if self.size() == 0 {
            return "broadcast".into();
        }
        self.b[..self.size()]
            .iter()
            .map(|x| format!("{x:02x}"))
            .collect::<Vec<_>>()
            .join(":")
    }
}

/// One reassembled GSE PDU.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Pdu {
    /// An EtherType: 0x0800 IPv4, 0x86DD IPv6, 0x0001 bridged Ethernet, ...
    pub protocol: u16,
    pub label: Label,
    pub data: Vec<u8>,
    pub fragments: u32,
    /// Fragmented PDUs: `Some(true)` the CRC-32 matched; `None` when not fragmented, or vouched for by a frame CRC.
    pub crc_ok: Option<bool>,
}

#[derive(Clone, Debug, Default)]
pub struct GseStats {
    pub packets: u64,
    pub whole: u64,
    pub start: u64,
    pub middle: u64,
    pub end: u64,
    pub padding: u64,
    /// Packets that do not fit their data field.
    pub errors: u64,
    pub reassembled: u64,
    pub orphans: u64,
    pub collisions: u64,
    pub crc_ok: u64,
    pub crc_bad: u64,
    /// Passed on the strength of the frames' own CRC.
    pub vouched: u64,
}

const MAX_PDU: usize = 65535;

struct Partial {
    total_length: usize,
    protocol: u16,
    label: Label,
    data: Vec<u8>,
    crc_input: Vec<u8>,
    fragments: u32,
    verified: bool,
    counter: u8,
}

impl Partial {
    fn follow(&mut self, id: u8, v: bool, split: bool) {
        let c = id & 3;
        let next = !split || c == (self.counter + 1) & 3;
        self.verified = self.verified && v && next;
        self.counter = c;
    }
}

/// One GSE decoder for one variant: data fields in, reassembled PDUs out.
pub struct GseDecoder {
    pub variant: Variant,
    pub stats: GseStats,
    partial: BTreeMap<u8, Partial>,
    verified: bool,
}

fn read_label(b: &[u8], lt: u8, last: &Label) -> Option<(Label, usize)> {
    match lt {
        0 | 1 => {
            let k = if lt == 0 { 6 } else { 3 };
            if b.len() < k {
                return None;
            }
            let mut l = Label {
                kind: lt,
                b: [0; 6],
            };
            l.b[..k].copy_from_slice(&b[..k]);
            Some((l, k))
        }
        2 => Some((Label::default(), 0)),
        _ => Some((*last, 0)), // type 3: the previous packet's label in this field
    }
}

/// An IP packet found in GSE.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IpPacket {
    pub data: Vec<u8>,
    pub info: IpInfo,
}

#[derive(Clone, Debug, Default)]
pub struct LabelStats {
    pub pdus: u64,
    pub bytes: u64,
    pub ip: u64,
    /// Destinations of its IP packets, the first few.
    pub addrs: Vec<([u8; 16], bool)>,
}

const DECAY: f64 = 0.98;
const BLIND_AFTER: u64 = 50;
const MAX_LABELS: usize = 4096;
const MAX_ADDRS: usize = 4;
const MAX_KEPT: usize = 256;
const ENTROPY_BYTES: u64 = 32 * 1024;
const BB_HEADER: usize = 10;

/// The IP packet a PDU carries (also inside bridged Ethernet): (offset into `data`, info).
pub fn ip_of(p: &Pdu) -> Option<(usize, IpInfo)> {
    let d = &p.data;
    let off = match p.protocol {
        0x0800 | 0x86DD => 0,
        0x0001 if d.len() > 14 => {
            let et = u16::from_be_bytes([d[12], d[13]]);
            if et != 0x0800 && et != 0x86DD {
                return None;
            }
            14
        }
        _ => return None,
    };
    parse_ip(&d[off..]).map(|i| (off, i))
}

/// GSE to IP with the variant chosen by the data: every variant decodes every data field, each is scored by the valid IP
/// packets it yields, and the packets of the best one are passed on. When no variant has produced IP for a while, a blind
/// IPv4 search takes over.
pub struct GseIp {
    dec: Vec<GseDecoder>,
    pdus: Vec<Vec<Pdu>>,
    scores: [f64; 4],
    ip_counts: [u64; 4],
    fields: u64,
    fields_since_ip: u64,
    pub blind_packets: u64,
    pub trailers: u64,
    pub other_protocols: BTreeMap<u16, u64>,
    other_bytes: Box<[u64; 256]>,
    labels: BTreeMap<Label, LabelStats>,
    /// Use this variant (an index into [`VARIANTS`]) whatever the scores.
    pub forced: Option<usize>,
    keep_others: bool,
    others: VecDeque<Pdu>,
}

impl Default for GseIp {
    fn default() -> Self {
        Self::new()
    }
}

struct Queued {
    protocol: u16,
    label: Label,
    pdu: Vec<u8>,
    sent: usize,
    frag: bool,
    id: u8,
    counter: u8,
    crc: u32,
}

/// A GSE encapsulator for test signals: PDUs in, data fields of a given length out.
pub struct GseEncapsulator {
    pub variant: Variant,
    queue: VecDeque<Queued>,
    next_id: u8,
}

impl Default for GseEncapsulator {
    fn default() -> Self {
        Self::new(Variant::default())
    }
}

#[derive(Clone, Debug, Default)]
pub struct HemStats {
    pub fields: u64,
    pub packets: u64,
    pub joined: u64,
    pub resyncs: u64,
    pub unsynced: u64,
    pub mismatches: u64,
}

fn hem_packet_len(h: &[u8]) -> usize {
    2 + (u16::from_be_bytes([h[0], h[1]]) & 0x0FFF) as usize
}

fn hem_padding(h: &[u8]) -> bool {
    u16::from_be_bytes([h[0], h[1]]) & 0xF000 == 0 && hem_packet_len(h) == 2
}

/// GSE in high-efficiency mode (EN 302 307-2 clause 5.1.7): GSE packets sliced across BB frames, SYNCD pointing at the
/// first packet that starts in the data field. Whole GSE packets come out as a byte string for [`GseIp::data_field`].
#[derive(Default)]
pub struct HemDeframer {
    partial: Vec<u8>,
    synced: bool,
    pub stats: HemStats,
}

impl HemDeframer {
    pub fn discontinuity(&mut self) {
        self.partial.clear();
        self.synced = false;
    }

    fn resync_at(&mut self, start: Option<usize>, p: &mut usize) {
        self.stats.mismatches += 1;
        self.partial.clear();
        match start {
            Some(s) => {
                *p = s;
                self.stats.resyncs += 1;
            }
            None => self.synced = false,
        }
    }

    /// One data field with the SYNCD of its header (in bits).
    pub fn data_field(&mut self, field: &[u8], syncd: u16, out: &mut Vec<u8>) {
        self.stats.fields += 1;
        let n = field.len();
        let start = (syncd != 0xFFFF && syncd.is_multiple_of(8) && (syncd / 8) as usize <= n)
            .then_some((syncd / 8) as usize);
        let mut p = 0;
        if !self.synced {
            match start {
                Some(s) => {
                    p = s;
                    self.synced = true;
                    self.stats.resyncs += 1;
                }
                None => {
                    self.stats.unsynced += 1;
                    return;
                }
            }
        } else if !self.partial.is_empty() {
            while self.partial.len() < 2 && p < n {
                self.partial.push(field[p]);
                p += 1;
            }
            if self.partial.len() >= 2 {
                let need = hem_packet_len(&self.partial);
                let take = (need - self.partial.len()).min(n - p);
                self.partial.extend_from_slice(&field[p..p + take]);
                p += take;
                if self.partial.len() == need {
                    if start.is_some_and(|s| s != p) {
                        self.resync_at(start, &mut p);
                    } else {
                        out.extend_from_slice(&self.partial);
                        self.stats.packets += 1;
                        self.stats.joined += 1;
                        self.partial.clear();
                    }
                }
            }
            if !self.partial.is_empty() {
                if start.is_some() {
                    self.resync_at(start, &mut p);
                } else {
                    return;
                }
            }
        } else if start.is_some_and(|s| s > 0) {
            self.resync_at(start, &mut p);
        }
        while p < n {
            if n - p < 2 {
                self.partial = field[p..].to_vec();
                break;
            }
            if hem_padding(&field[p..]) {
                break;
            }
            let len = hem_packet_len(&field[p..]);
            if p + len <= n {
                out.extend_from_slice(&field[p..p + len]);
                self.stats.packets += 1;
                p += len;
            } else {
                self.partial = field[p..].to_vec();
                break;
            }
        }
    }
}

mod gse_encapsulator;
mod gse_ip;

#[cfg(test)]
mod tests;
