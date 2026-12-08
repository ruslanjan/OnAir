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

impl GseDecoder {
    pub fn new(variant: Variant) -> Self {
        GseDecoder {
            variant,
            stats: GseStats::default(),
            partial: BTreeMap::new(),
            verified: false,
        }
    }

    /// Forget partial PDUs (after lost frames).
    pub fn discontinuity(&mut self) {
        self.partial.clear();
    }

    /// One data field. `verified`: the caller has checked the field by other means (a CRC over the whole BB frame).
    pub fn data_field(&mut self, field: &[u8], verified: bool, out: &mut Vec<Pdu>) {
        self.verified = verified;
        let n = field.len();
        let mut i = 0;
        let mut last = Label::default();
        while i + 2 <= n {
            let h = u16::from_be_bytes([field[i], field[i + 1]]);
            let s = h & 0x8000 != 0;
            let e = h & 0x4000 != 0;
            let lt = ((h >> 12) & 3) as u8;
            let gl = (h & 0x0FFF) as usize;
            if !s && !e && lt == 0 && gl == 0 {
                self.stats.padding += 1;
                break;
            }
            let body_len = match self.variant.length {
                LengthMode::Standard => gl,
                LengthMode::HeaderIncluded => {
                    if gl < 2 {
                        self.stats.errors += 1;
                        break;
                    }
                    gl - 2
                }
            };
            let bs = i + 2;
            if bs + body_len > n {
                self.stats.errors += 1;
                break;
            }
            let body = &field[bs..bs + body_len];
            i = bs + body_len;
            self.stats.packets += 1;
            let ok = match (s, e) {
                (true, true) => self.whole(body, lt, &mut last, out),
                (true, false) => self.start(body, lt, &mut last),
                (false, false) => self.middle(body),
                (false, true) => self.end(body, out),
            };
            if !ok {
                self.stats.errors += 1;
                break;
            }
        }
    }

    fn frag_key(&self, b: u8) -> u8 {
        if self.variant.frag == FragMode::Plain {
            b
        } else {
            b >> 2
        }
    }

    fn whole(&mut self, b: &[u8], lt: u8, last: &mut Label, out: &mut Vec<Pdu>) -> bool {
        if b.len() < 2 {
            return false;
        }
        let Some((label, used)) = read_label(&b[2..], lt, last) else {
            return false;
        };
        *last = label;
        self.stats.whole += 1;
        out.push(Pdu {
            protocol: u16::from_be_bytes([b[0], b[1]]),
            label,
            data: b[2 + used..].to_vec(),
            fragments: 1,
            crc_ok: None,
        });
        true
    }

    fn start(&mut self, b: &[u8], lt: u8, last: &mut Label) -> bool {
        if b.len() < 5 {
            return false;
        }
        let key = self.frag_key(b[0]);
        let Some((label, used)) = read_label(&b[5..], lt, last) else {
            return false;
        };
        *last = label;
        self.stats.start += 1;
        if self.partial.contains_key(&key) {
            self.stats.collisions += 1;
        }
        self.partial.insert(
            key,
            Partial {
                total_length: u16::from_be_bytes([b[1], b[2]]) as usize,
                protocol: u16::from_be_bytes([b[3], b[4]]),
                label,
                data: b[5 + used..].to_vec(),
                crc_input: b[1..].to_vec(),
                fragments: 1,
                verified: self.verified,
                counter: b[0] & 3,
            },
        );
        true
    }

    fn middle(&mut self, b: &[u8]) -> bool {
        if b.is_empty() {
            return false;
        }
        self.stats.middle += 1;
        let key = self.frag_key(b[0]);
        let (v, split) = (self.verified, self.variant.frag == FragMode::Split);
        let Some(p) = self.partial.get_mut(&key) else {
            self.stats.orphans += 1;
            return true;
        };
        if p.data.len() + b.len() <= MAX_PDU {
            p.data.extend_from_slice(&b[1..]);
            p.crc_input.extend_from_slice(&b[1..]);
            p.fragments += 1;
            p.follow(b[0], v, split);
        } else {
            self.partial.remove(&key);
        }
        true
    }

    fn end(&mut self, b: &[u8], out: &mut Vec<Pdu>) -> bool {
        let n = b.len();
        if n < 5 {
            return false;
        }
        self.stats.end += 1;
        let key = self.frag_key(b[0]);
        let Some(mut p) = self.partial.remove(&key) else {
            self.stats.orphans += 1;
            return true;
        };
        p.follow(b[0], self.verified, self.variant.frag == FragMode::Split);
        p.data.extend_from_slice(&b[1..n - 4]);
        p.crc_input.extend_from_slice(&b[1..n - 4]);
        let sent = u32::from_be_bytes([b[n - 4], b[n - 3], b[n - 2], b[n - 1]]);
        let crc_ok = crc32_mpeg2(&p.crc_input) == sent;
        if crc_ok {
            self.stats.crc_ok += 1;
        } else if p.verified {
            // seen live: a vendor whose total length and CRC-32 follow rules of its own, every BB frame carrying a CRC
            self.stats.vouched += 1;
        } else {
            // the C++ passed such a PDU on when its total length agreed; a PDU with a bad CRC is dropped here
            self.stats.crc_bad += 1;
            return true;
        }
        self.stats.reassembled += 1;
        let _ = p.total_length;
        out.push(Pdu {
            protocol: p.protocol,
            label: p.label,
            data: p.data,
            fragments: p.fragments + 1,
            crc_ok: crc_ok.then_some(true),
        });
        true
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

impl GseIp {
    pub fn new() -> Self {
        GseIp {
            dec: VARIANTS.iter().map(|v| GseDecoder::new(*v)).collect(),
            pdus: vec![Vec::new(); 4],
            scores: [0.0; 4],
            ip_counts: [0; 4],
            fields: 0,
            fields_since_ip: 0,
            blind_packets: 0,
            trailers: 0,
            other_protocols: BTreeMap::new(),
            other_bytes: Box::new([0; 256]),
            labels: BTreeMap::new(),
            forced: None,
            keep_others: false,
            others: VecDeque::new(),
        }
    }

    /// A vendor CRC-32 over the whole BB frame in its last four bytes.
    pub fn frame_trailer(bb: &[u8]) -> bool {
        let n = bb.len();
        n >= BB_HEADER + 4 && crc32_msb(&bb[..n - 4], 0).to_be_bytes() == bb[n - 4..]
    }

    /// A BB frame (header and data field, as `BbFrame::bytes`): a vendor CRC at the end is checked and taken off.
    pub fn bbframe(&mut self, bb: &[u8], out: &mut Vec<IpPacket>) {
        if bb.len() < BB_HEADER {
            return;
        }
        if Self::frame_trailer(bb) {
            self.trailers += 1;
            self.field(&bb[BB_HEADER..bb.len() - 4], true, out);
        } else {
            self.field(&bb[BB_HEADER..], false, out);
        }
    }

    /// A data field alone.
    pub fn data_field(&mut self, field: &[u8], out: &mut Vec<IpPacket>) {
        self.field(field, false, out);
    }

    /// Forget partial PDUs (after lost frames).
    pub fn discontinuity(&mut self) {
        for d in &mut self.dec {
            d.discontinuity();
        }
    }

    /// The variant in use (an index into [`VARIANTS`]); `None` before any IP has been seen.
    pub fn chosen(&self) -> Option<usize> {
        if self.forced.is_some() {
            return self.forced.map(|f| f.min(3));
        }
        let mut k = 0;
        for i in 1..4 {
            if self.scores[i] > self.scores[k] {
                k = i;
            }
        }
        (self.scores[k] > 0.0).then_some(k)
    }

    fn best_fit(&self) -> usize {
        (0..4)
            .min_by_key(|&k| {
                let s = &self.dec[k].stats;
                s.errors + s.orphans + s.collisions
            })
            .unwrap_or(0)
    }

    pub fn stats(&self, k: usize) -> Option<(&GseStats, u64)> {
        Some((&self.dec.get(k)?.stats, self.ip_counts[k]))
    }

    pub fn labels(&self) -> &BTreeMap<Label, LabelStats> {
        &self.labels
    }

    /// Bits per byte of the non-IP PDUs once enough were seen.
    pub fn other_entropy(&self) -> Option<f64> {
        let total: u64 = self.other_bytes.iter().sum();
        if total < ENTROPY_BYTES {
            return None;
        }
        let mut h = 0.0;
        for &v in self.other_bytes.iter() {
            if v > 0 {
                let p = v as f64 / total as f64;
                h -= p * p.log2();
            }
        }
        Some(h)
    }

    pub fn other_encrypted(&self) -> bool {
        self.other_entropy().is_some_and(|h| h > 7.95)
    }

    /// Keep the non-IP PDUs (the last 256) for [`GseIp::take_others`].
    pub fn keep_others(&mut self, on: bool) {
        self.keep_others = on;
        if !on {
            self.others.clear();
        }
    }

    pub fn take_others(&mut self) -> Vec<Pdu> {
        self.others.drain(..).collect()
    }

    fn count_label(&mut self, p: &Pdu) {
        if self.labels.len() >= MAX_LABELS && !self.labels.contains_key(&p.label) {
            return;
        }
        let e = self.labels.entry(p.label).or_default();
        e.pdus += 1;
        e.bytes += p.data.len() as u64;
        if let Some((_, info)) = ip_of(p) {
            e.ip += 1;
            if e.addrs.len() < MAX_ADDRS && !e.addrs.contains(&(info.dst, info.v6)) {
                e.addrs.push((info.dst, info.v6));
            }
        }
    }

    fn other(&mut self, p: &Pdu) {
        if self.other_protocols.len() < 1024 || self.other_protocols.contains_key(&p.protocol) {
            *self.other_protocols.entry(p.protocol).or_default() += 1;
        }
        for &b in &p.data {
            self.other_bytes[b as usize] += 1;
        }
        if self.keep_others {
            if self.others.len() >= MAX_KEPT {
                self.others.pop_front();
            }
            self.others.push_back(p.clone());
        }
    }

    fn field(&mut self, field: &[u8], verified: bool, out: &mut Vec<IpPacket>) {
        self.fields += 1;
        let mut any_ip = false;
        for k in 0..4 {
            self.pdus[k].clear();
            let (d, p) = (&mut self.dec[k], &mut self.pdus[k]);
            d.data_field(field, verified, p);
            let valid = p.iter().filter(|p| ip_of(p).is_some()).count();
            self.scores[k] = self.scores[k] * DECAY + valid as f64;
            self.ip_counts[k] += valid as u64;
            any_ip |= valid > 0;
        }
        self.fields_since_ip = if any_ip { 0 } else { self.fields_since_ip + 1 };
        let ch = self.chosen();
        let k = ch.unwrap_or_else(|| self.best_fit());
        let pdus = std::mem::take(&mut self.pdus[k]);
        for p in &pdus {
            self.count_label(p);
            match (ch, ip_of(p)) {
                (Some(_), Some((off, info))) => out.push(IpPacket {
                    data: p.data[off..off + info.len].to_vec(),
                    info,
                }),
                _ => self.other(p),
            }
        }
        self.pdus[k] = pdus;
        if ch.is_none() && self.fields_since_ip >= BLIND_AFTER {
            for (o, info) in blind_ipv4_search(field) {
                self.blind_packets += 1;
                out.push(IpPacket {
                    data: field[o..o + info.len].to_vec(),
                    info,
                });
            }
        }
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

impl GseEncapsulator {
    pub fn new(variant: Variant) -> Self {
        GseEncapsulator {
            variant,
            queue: VecDeque::new(),
            next_id: 0,
        }
    }

    pub fn push(&mut self, protocol: u16, label: Label, pdu: Vec<u8>) {
        self.queue.push_back(Queued {
            protocol,
            label,
            pdu,
            sent: 0,
            frag: false,
            id: 0,
            counter: 0,
            crc: 0,
        });
    }

    pub fn queued(&self) -> usize {
        self.queue.len()
    }

    fn header(&self, s: bool, e: bool, lt: u8, body: usize) -> [u8; 2] {
        let len = self.variant.gse_length(body) as u16;
        let h = if s { 0x8000 } else { 0 } | if e { 0x4000 } else { 0 } | (lt as u16) << 12 | len;
        h.to_be_bytes()
    }

    fn frag_byte(&self, id: u8, counter: u8) -> u8 {
        if self.variant.frag == FragMode::Plain {
            id
        } else {
            (id << 2) | (counter & 3)
        }
    }

    fn max_body(&self) -> usize {
        if self.variant.length == LengthMode::Standard {
            4095
        } else {
            4093
        }
    }

    /// GSE packets of at most `len` bytes in all, zero padded to `len`.
    pub fn fill(&mut self, len: usize) -> Vec<u8> {
        let mut o = self.packets(len);
        o.resize(len, 0);
        o
    }

    /// GSE packets of at most `len` bytes in all.
    pub fn packets(&mut self, len: usize) -> Vec<u8> {
        let mut out = Vec::with_capacity(len);
        let mb = self.max_body();
        while let Some(p) = self.queue.front() {
            let room = len - out.len();
            let lab = p.label.size();
            let lt = p.label.kind;
            if !p.frag {
                let whole = 2 + lab + p.pdu.len();
                if 2 + whole <= room && whole <= mb {
                    out.extend_from_slice(&self.header(true, true, lt, whole));
                    out.extend_from_slice(&p.protocol.to_be_bytes());
                    out.extend_from_slice(&p.label.b[..lab]);
                    out.extend_from_slice(&p.pdu);
                    self.queue.pop_front();
                    continue;
                }
                // a start fragment, with at least one PDU byte, leaving at least one for the end
                let fixed = 2 + 1 + 2 + 2 + lab;
                if room < fixed + 1 || p.pdu.len() < 2 {
                    break;
                }
                let take = (room - fixed).min(mb - (fixed - 2)).min(p.pdu.len() - 1);
                let id = self.next_id;
                self.next_id = (self.next_id + 1) % 64;
                let total = 2 + lab + p.pdu.len();
                let mut crc_in = Vec::with_capacity(total + 2);
                crc_in.extend_from_slice(&(total as u16).to_be_bytes());
                crc_in.extend_from_slice(&p.protocol.to_be_bytes());
                crc_in.extend_from_slice(&p.label.b[..lab]);
                crc_in.extend_from_slice(&p.pdu);
                let crc = crc32_mpeg2(&crc_in);
                out.extend_from_slice(&self.header(true, false, lt, 1 + 2 + 2 + lab + take));
                out.push(self.frag_byte(id, 0));
                out.extend_from_slice(&(total as u16).to_be_bytes());
                out.extend_from_slice(&p.protocol.to_be_bytes());
                out.extend_from_slice(&p.label.b[..lab]);
                out.extend_from_slice(&p.pdu[..take]);
                let p = self.queue.front_mut().expect("front exists");
                p.sent = take;
                p.frag = true;
                p.id = id;
                p.counter = 1;
                p.crc = crc;
            } else {
                let rest = p.pdu.len() - p.sent;
                let end_body = 1 + rest + 4;
                if 2 + end_body <= room && end_body <= mb {
                    out.extend_from_slice(&self.header(false, true, 0, end_body));
                    out.push(self.frag_byte(p.id, p.counter));
                    out.extend_from_slice(&p.pdu[p.sent..]);
                    out.extend_from_slice(&p.crc.to_be_bytes());
                    self.queue.pop_front();
                    continue;
                }
                // a middle fragment, leaving at least one byte for the end
                if room < 4 || rest < 2 {
                    break;
                }
                let take = (room - 3).min(mb - 1).min(rest - 1);
                out.extend_from_slice(&self.header(false, false, 0, 1 + take));
                out.push(self.frag_byte(p.id, p.counter));
                out.extend_from_slice(&p.pdu[p.sent..p.sent + take]);
                let p = self.queue.front_mut().expect("front exists");
                p.sent += take;
                p.counter = p.counter.wrapping_add(1);
            }
        }
        out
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ip::build_udp_v4;

    #[test]
    fn encapsulate_and_decode_all_variants() {
        for (vi, v) in VARIANTS.iter().enumerate() {
            let dgs: Vec<Vec<u8>> = (0..40)
                .map(|k| {
                    let pl: Vec<u8> = (0..(30 + 211 * k) % 3000)
                        .map(|i| (i * 7 + k) as u8)
                        .collect();
                    build_udp_v4([10, 0, 0, 2], [239, 0, 0, k as u8], 1000, 2000, &pl, true)
                })
                .collect();
            let mut enc = GseEncapsulator::new(*v);
            for (k, d) in dgs.iter().enumerate() {
                let l = if k % 3 == 0 {
                    Label::six([2, 0, 0, 0, 0, k as u8])
                } else {
                    Label::default()
                };
                enc.push(0x0800, l, d.clone());
            }
            let mut g = GseIp::new();
            g.forced = Some(vi);
            let mut out = Vec::new();
            let mut fields = 0;
            while enc.queued() > 0 && fields < 1000 {
                let f = enc.fill(1500);
                g.data_field(&f, &mut out);
                fields += 1;
            }
            let got: Vec<Vec<u8>> = out.into_iter().map(|p| p.data).collect();
            assert_eq!(got, dgs, "variant {}", v.label());
            // and chosen automatically
            let mut enc = GseEncapsulator::new(*v);
            for d in &dgs {
                enc.push(0x0800, Label::default(), d.clone());
            }
            let mut g = GseIp::new();
            let mut out = Vec::new();
            while enc.queued() > 0 {
                let f = enc.fill(2000);
                g.data_field(&f, &mut out);
            }
            assert_eq!(g.chosen(), Some(vi), "variant {}", v.label());
        }
    }

    #[test]
    fn bad_crc_dropped_and_garbage_safe() {
        let d = build_udp_v4([1, 1, 1, 1], [2, 2, 2, 2], 1, 2, &[5u8; 3000], false);
        let mut enc = GseEncapsulator::default();
        enc.push(0x0800, Label::default(), d);
        let mut f1 = enc.fill(1000);
        let f2 = enc.fill(1000);
        let f3 = enc.fill(1500);
        f1[500] ^= 1;
        let mut dec = GseDecoder::new(Variant::default());
        let mut out = Vec::new();
        for f in [&f1, &f2, &f3] {
            dec.data_field(f, false, &mut out);
        }
        assert!(out.is_empty());
        assert_eq!(dec.stats.crc_bad, 1);
        let mut s = 1u32;
        let mut g = GseIp::new();
        let mut h = HemDeframer::default();
        for len in [0usize, 1, 2, 3, 100, 7000] {
            let x: Vec<u8> = (0..len)
                .map(|_| {
                    s ^= s << 13;
                    s ^= s >> 17;
                    s ^= s << 5;
                    s as u8
                })
                .collect();
            for _ in 0..60 {
                let mut ipo = Vec::new();
                g.data_field(&x, &mut ipo);
                g.bbframe(&x, &mut ipo);
                let mut o = Vec::new();
                h.data_field(&x, (s & 0xFFFF) as u16, &mut o);
            }
        }
    }
}
