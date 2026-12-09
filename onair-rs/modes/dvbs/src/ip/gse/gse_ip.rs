// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Ported from `core/src/dvbs/dvbs_ip.cpp`, adapted there from DecSAT by Arclamp (CasualArclamp), GPL-3.0-or-later
// (crate decsat-gse), which credits dontlookup's parsers (MIT) for the two GSE variants. See THIRD_PARTY.md.

use super::*;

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

    pub(super) fn frag_key(&self, b: u8) -> u8 {
        if self.variant.frag == FragMode::Plain {
            b
        } else {
            b >> 2
        }
    }

    pub(super) fn whole(&mut self, b: &[u8], lt: u8, last: &mut Label, out: &mut Vec<Pdu>) -> bool {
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

    pub(super) fn start(&mut self, b: &[u8], lt: u8, last: &mut Label) -> bool {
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

    pub(super) fn middle(&mut self, b: &[u8]) -> bool {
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

    pub(super) fn end(&mut self, b: &[u8], out: &mut Vec<Pdu>) -> bool {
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

    pub(super) fn best_fit(&self) -> usize {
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

    pub(super) fn count_label(&mut self, p: &Pdu) {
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

    pub(super) fn other(&mut self, p: &Pdu) {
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

    pub(super) fn field(&mut self, field: &[u8], verified: bool, out: &mut Vec<IpPacket>) {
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
