// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Ported from `core/src/dvbs/dvbs_ip.cpp`, adapted there from DecSAT by Arclamp (CasualArclamp), GPL-3.0-or-later
// (crate decsat-gse), which credits dontlookup's parsers (MIT) for the two GSE variants. See THIRD_PARTY.md.

use super::*;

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

    pub(super) fn header(&self, s: bool, e: bool, lt: u8, body: usize) -> [u8; 2] {
        let len = self.variant.gse_length(body) as u16;
        let h = if s { 0x8000 } else { 0 } | if e { 0x4000 } else { 0 } | (lt as u16) << 12 | len;
        h.to_be_bytes()
    }

    pub(super) fn frag_byte(&self, id: u8, counter: u8) -> u8 {
        if self.variant.frag == FragMode::Plain {
            id
        } else {
            (id << 2) | (counter & 3)
        }
    }

    pub(super) fn max_body(&self) -> usize {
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
