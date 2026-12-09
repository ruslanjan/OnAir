// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The layers above the demodulator, both directions (port of core/src/xband/xband_proto.cpp and the
// Reed-Solomon of core/src/ccsds/ccsds_tm.cpp): the CADU (sync word, randomiser, Reed-Solomon with
// interleave and shortening), the transfer frame header (AOS or TM), M_PDU to space packet reassembly
// and the packer of the test signal. Layouts from SatDump's pipelines (GPL-3.0, Copyright Aang23 and
// contributors), as the C++ has them.

use super::*;

pub fn parse_header(l: &Link, c: &[u8]) -> Option<Header> {
    if l.tm_frames {
        if c.len() < 10 {
            return None;
        }
        return Some(Header {
            scid: ((c[4] as u32 & 0x3F) << 4) | (c[5] as u32 >> 4),
            vcid: (c[5] as u32 >> 1) & 7,
            counter: c[7] as u32,
            fhp: ((c[8] as usize & 7) << 8) | c[9] as usize,
            data: 10,
        });
    }
    let m = 10 + l.insert_zone;
    if c.len() < m + 2 {
        return None;
    }
    Some(Header {
        scid: ((c[4] as u32 & 0x3F) << 2) | (c[5] as u32 >> 6),
        vcid: c[5] as u32 & 0x3F,
        counter: (c[6] as u32) << 16 | (c[7] as u32) << 8 | c[8] as u32,
        fhp: ((c[m] as usize & 7) << 8) | c[m + 1] as usize,
        data: m + 2,
    })
}

impl Demux {
    pub fn reset(&mut self) {
        self.buf.clear();
        self.have = false;
        self.last = None;
    }
    pub(super) fn take(&mut self, p: &[u8], out: &mut Vec<Packet>) {
        self.buf.extend_from_slice(p);
        let mut at = 0usize;
        while self.buf.len() - at >= 6 {
            let h = &self.buf[at..at + 6];
            if h[0] >> 5 != 0 {
                self.have = false;
                self.buf.clear();
                self.dropped += 1;
                return;
            }
            let len = (((h[4] as usize) << 8) | h[5] as usize) + 7;
            if self.buf.len() - at < len {
                break;
            }
            let apid = ((h[0] as u16 & 7) << 8) | h[1] as u16;
            if apid != 0x7FF {
                self.packets += 1;
                out.push(Packet {
                    apid,
                    seq_flag: h[2] >> 6,
                    seq: ((h[2] as u16 & 0x3F) << 8) | h[3] as u16,
                    data: self.buf[at + 6..at + len].to_vec(),
                });
            }
            at += len;
        }
        self.buf.drain(..at);
        if self.buf.len() > MAX_PACKET {
            self.buf.clear();
            self.have = false;
            self.dropped += 1;
        }
    }
    /// One frame's packet zone. `counted`: the frame counter is checked for gaps.
    pub fn push(&mut self, h: &Header, zone: &[u8], counted: bool, out: &mut Vec<Packet>) {
        if counted {
            if let Some(last) = self.last {
                let mask = if h.counter > 0xFF || last > 0xFF {
                    0xFF_FFFF
                } else {
                    0xFF
                };
                let want = last.wrapping_add(1) & mask;
                if h.counter != want && !(last == 0xFF && h.counter == 0) {
                    if self.have {
                        self.dropped += 1;
                    }
                    self.have = false;
                    self.buf.clear();
                }
            }
        }
        self.last = Some(h.counter);
        if h.fhp >= 0x7FE {
            if self.have {
                self.take(zone, out);
            }
            return;
        }
        if h.fhp >= zone.len() {
            return;
        }
        if self.have {
            self.take(&zone[..h.fhp], out);
        }
        if !self.buf.is_empty() {
            self.dropped += 1;
        }
        self.buf.clear();
        self.have = true;
        self.take(&zone[h.fhp..], out);
    }
}

impl Mux {
    pub fn new(l: &Link, scid: u32, vcid: u32) -> Mux {
        Mux {
            l: *l,
            scid,
            vcid,
            counter: 0,
            q: Vec::new(),
            starts: Vec::new(),
        }
    }
    pub fn add(&mut self, apid: u16, seq_flag: u8, seq: u16, user: &[u8]) {
        self.starts.push(self.q.len());
        let len = user.len().max(1) - 1;
        self.q.push((1 << 3) | (apid >> 8 & 7) as u8);
        self.q.push(apid as u8);
        self.q.push((seq_flag << 6) | (seq >> 8 & 0x3F) as u8);
        self.q.push(seq as u8);
        self.q.push((len >> 8) as u8);
        self.q.push(len as u8);
        if user.is_empty() {
            self.q.push(0);
        } else {
            self.q.extend_from_slice(user);
        }
    }
    pub fn pending(&self) -> usize {
        self.q.len()
    }
    /// The next CADU into `c`; false when less than a frame waits.
    pub fn next(&mut self, c: &mut [u8], cadu: &Cadu) -> bool {
        let mpdu = self.l.mpdu;
        if mpdu == 0 || self.q.len() < mpdu || c.len() < self.l.cadu {
            return false;
        }
        let fhp = self
            .starts
            .iter()
            .copied()
            .find(|&s| s < mpdu)
            .unwrap_or(0x7FF);
        c[..self.l.cadu].fill(0);
        let count = self.counter;
        self.counter = self.counter.wrapping_add(1);
        let (scid, vcid) = (self.scid, self.vcid);
        let at = if self.l.tm_frames {
            c[4] = ((scid >> 4) & 0x3F) as u8;
            c[5] = (((scid & 15) << 4) | ((vcid & 7) << 1)) as u8;
            c[7] = count as u8;
            c[8] = (fhp >> 8 & 7) as u8;
            c[9] = fhp as u8;
            10
        } else {
            c[4] = (1 << 6 | (scid >> 2 & 0x3F)) as u8;
            c[5] = (((scid & 3) << 6) | (vcid & 0x3F)) as u8;
            c[6] = (count >> 16) as u8;
            c[7] = (count >> 8) as u8;
            c[8] = count as u8;
            let m = 10 + self.l.insert_zone;
            c[m] = (fhp >> 8 & 7) as u8;
            c[m + 1] = fhp as u8;
            m + 2
        };
        c[at..at + mpdu].copy_from_slice(&self.q[..mpdu]);
        self.q.drain(..mpdu);
        self.starts = self
            .starts
            .iter()
            .filter(|&&s| s >= mpdu)
            .map(|s| s - mpdu)
            .collect();
        cadu.encode(c);
        true
    }
}

/// 12-bit words, MSB first.
pub fn unpack12(inp: &[u8], n: usize, out: &mut [u16]) {
    for (i, o) in out.iter_mut().enumerate().take(n) {
        let b = i * 3 / 2;
        let (x, y) = (
            inp.get(b).copied().unwrap_or(0) as u16,
            inp.get(b + 1).copied().unwrap_or(0) as u16,
        );
        *o = if i & 1 == 1 {
            ((x & 15) << 8) | y
        } else {
            (x << 4) | (y >> 4)
        };
    }
}

pub fn pack12(w: &[u16], out: &mut [u8]) {
    for (i, &v) in w.iter().enumerate() {
        let b = i * 3 / 2;
        if b + 1 >= out.len() {
            break;
        }
        if i & 1 == 1 {
            out[b] = (out[b] & 0xF0) | (v >> 8 & 15) as u8;
            out[b + 1] = v as u8;
        } else {
            out[b] = (v >> 4) as u8;
            out[b + 1] = ((v & 15) << 4) as u8;
        }
    }
}

/// 10-bit words, MSB first (AVHRR packets).
pub fn unpack10(inp: &[u8], n: usize, out: &mut [u16]) {
    for (i, o) in out.iter_mut().enumerate().take(n) {
        let mut v = 0u16;
        for k in 0..10 {
            let bit = i * 10 + k;
            v = v << 1 | (inp.get(bit >> 3).copied().unwrap_or(0) >> (7 - (bit & 7)) & 1) as u16;
        }
        *o = v;
    }
}

pub fn pack10(w: &[u16], out: &mut [u8]) {
    for (i, &v) in w.iter().enumerate() {
        for k in 0..10 {
            let bit = i * 10 + k;
            if bit >> 3 >= out.len() {
                return;
            }
            let m = 0x80u8 >> (bit & 7);
            if v >> (9 - k) & 1 != 0 {
                out[bit >> 3] |= m;
            } else {
                out[bit >> 3] &= !m;
            }
        }
    }
}
