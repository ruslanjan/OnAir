// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 link layer, ALP (A/330 section 5): headers (single, segmented, concatenated), signalling and MPEG-2 TS
//! packets, the reassembly of ALP packets from baseband packet payloads, and the link mapping table. After
//! `core/src/atsc3/atsc3_alp.cpp` (the reassembler bounds its buffer, and the concatenation lengths are checked).

use crate::util::put16;

pub const ALP_IPV4: u8 = 0;
pub const ALP_COMPRESSED_IP: u8 = 2;
pub const ALP_SIGNALING: u8 = 4;
pub const ALP_TYPE_EXT: u8 = 6;
pub const ALP_TS: u8 = 7;

/// The longest ALP packet taken (the length field allows 2^16 - 1 bytes plus headers).
const MAX_PACKET: usize = 70_000;

/// One input packet of the link layer.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct AlpPacket {
    pub ptype: u8,
    pub data: Vec<u8>,
    pub sid: Option<u8>,
    pub signaling_type: u8,
    pub signaling_ext: u16,
    pub signaling_version: u8,
    pub signaling_format: u8,
    pub signaling_encoding: u8,
    pub extended_type: u16,
}

fn base_header(v: &mut Vec<u8>, ty: u8, pc: u8, hm: u8, len11: usize) {
    put16(
        v,
        ((ty as u32) << 13) | ((pc as u32) << 12) | ((hm as u32) << 11) | (len11 as u32 & 0x7FF),
    );
}

fn signaling_header(v: &mut Vec<u8>, p: &AlpPacket) {
    v.push(p.signaling_type);
    put16(v, p.signaling_ext as u32);
    v.push(p.signaling_version);
    v.push((p.signaling_format << 6) | (p.signaling_encoding << 4) | 0x0F);
}

/// A whole input packet in one ALP packet.
pub fn alp_single(p: &AlpPacket) -> Vec<u8> {
    if p.ptype == ALP_TS {
        return alp_ts(&p.data, 0);
    }
    let mut v = Vec::with_capacity(p.data.len() + 8);
    let len = p.data.len();
    let extra = p.sid.is_some();
    let hm = len > 2047 || extra;
    base_header(&mut v, p.ptype, 0, hm as u8, len);
    if hm {
        v.push((((len >> 11) & 0x1F) << 3) as u8 | 0x04 | if extra { 2 } else { 0 });
    }
    if p.ptype == ALP_SIGNALING {
        signaling_header(&mut v, p);
    }
    if p.ptype == ALP_TYPE_EXT {
        put16(&mut v, p.extended_type as u32);
    }
    if let Some(s) = p.sid {
        v.push(s);
    }
    v.extend_from_slice(&p.data);
    v
}

/// An input packet in segments of at most `seg` payload bytes.
pub fn alp_segments(p: &AlpPacket, seg: usize) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let mut pos = 0;
    let mut seq = 0u8;
    while pos < p.data.len() {
        let n = seg.max(1).min(p.data.len() - pos);
        let last = pos + n == p.data.len();
        let mut v = Vec::new();
        base_header(&mut v, p.ptype, 1, 0, n);
        v.push(
            ((seq & 0x1F) << 3) | if last { 4 } else { 0 } | if p.sid.is_some() { 2 } else { 0 },
        );
        if seq == 0 {
            if p.ptype == ALP_SIGNALING {
                signaling_header(&mut v, p);
            }
            if p.ptype == ALP_TYPE_EXT {
                put16(&mut v, p.extended_type as u32);
            }
        }
        if let Some(s) = p.sid {
            v.push(s);
        }
        v.extend_from_slice(&p.data[pos..pos + n]);
        out.push(v);
        pos += n;
        seq = seq.wrapping_add(1);
    }
    out
}

/// 2 to 9 input packets of one type in one ALP packet.
pub fn alp_concatenate(pk: &[AlpPacket]) -> Vec<u8> {
    let n = pk.len();
    if !(2..=9).contains(&n) {
        return Vec::new();
    }
    let total: usize = pk.iter().map(|p| p.data.len()).sum();
    let mut v = Vec::new();
    base_header(&mut v, pk[0].ptype, 1, 1, total);
    v.push((((total >> 11) & 0x0F) << 4) as u8 | (((n - 2) as u8) << 1));
    let comp: Vec<usize> = pk[..n - 1].iter().map(|p| p.data.len()).collect();
    for c in comp.chunks(2) {
        if c.len() == 2 {
            v.push((c[0] >> 4) as u8);
            v.push((((c[0] & 0xF) << 4) | (c[1] >> 8)) as u8);
            v.push(c[1] as u8);
        } else {
            v.push((c[0] >> 4) as u8);
            v.push(((c[0] & 0xF) << 4) as u8);
        }
    }
    for p in pk {
        v.extend_from_slice(&p.data);
    }
    v
}

/// 1 to 16 TS packets (188 bytes each) in one ALP packet; the sync bytes are removed.
pub fn alp_ts(ts: &[u8], deleted_null: u8) -> Vec<u8> {
    let n = ts.len() / 188;
    if !(1..=16).contains(&n) {
        return Vec::new();
    }
    let ahf = deleted_null > 0;
    let mut v = vec![(7 << 5) | (((n & 15) as u8) << 1) | ahf as u8];
    if ahf {
        v.push(deleted_null & 0x7F);
    }
    for i in 0..n {
        v.extend_from_slice(&ts[i * 188 + 1..(i + 1) * 188]);
    }
    v
}

/// The length of the ALP packet at the start of `b`: Some(Some(len)), Some(None) when more bytes are needed, None
/// when it cannot be a packet.
fn packet_length(b: &[u8]) -> Option<Option<usize>> {
    let n = b.len();
    if n < 1 {
        return Some(None);
    }
    let ty = b[0] >> 5;
    if ty == 7 {
        let mut numts = ((b[0] >> 1) & 15) as usize;
        if numts == 0 {
            numts = 16;
        }
        let ahf = b[0] & 1 != 0;
        if ahf && n < 2 {
            return Some(None);
        }
        let hdm = ahf && b[1] & 0x80 != 0;
        let payload = if hdm {
            187 + (numts - 1) * 184
        } else {
            numts * 187
        };
        return Some(Some(if ahf { 2 } else { 1 } + payload));
    }
    if n < 3 {
        return Some(None);
    }
    let pc = (b[0] >> 4) & 1;
    let hm = (b[0] >> 3) & 1;
    let mut len = (((b[0] & 7) as usize) << 8) | b[1] as usize;
    let (mut header, mut sif, mut hef, mut first) = (2usize, false, false, true);
    if pc == 0 {
        if hm == 1 {
            len |= ((b[2] >> 3) as usize) << 11;
            sif = (b[2] >> 1) & 1 != 0;
            hef = b[2] & 1 != 0;
            header = 3;
        }
    } else if hm == 0 {
        sif = (b[2] >> 1) & 1 != 0;
        hef = b[2] & 1 != 0;
        first = b[2] >> 3 == 0;
        header = 3;
    } else {
        len |= ((b[2] >> 4) as usize) << 11;
        let count = ((b[2] >> 1) & 7) as usize;
        sif = b[2] & 1 != 0;
        header = 3 + ((count + 1) * 12).div_ceil(8);
    }
    let mut extra = 0;
    if ty == ALP_SIGNALING && first {
        extra += 5;
    }
    if ty == ALP_TYPE_EXT && first {
        extra += 2;
    }
    if sif {
        extra += 1;
    }
    if hef {
        let at = header + extra;
        if n < at + 2 {
            return Some(None);
        }
        extra += 2 + b[at + 1] as usize + 1;
    }
    let total = header + extra + len;
    if total > MAX_PACKET {
        return None;
    }
    Some(Some(total))
}

/// What one ALP packet holds.
pub struct Parsed {
    pub packets: Vec<AlpPacket>,
    /// A segment: (sequence number, last).
    pub segment: Option<(u8, bool)>,
}

/// Parses one complete ALP packet.
pub fn alp_parse(a: &[u8]) -> Option<Parsed> {
    let n = a.len();
    let b = a;
    if n < 1 {
        return None;
    }
    let ty = b[0] >> 5;
    if ty == 7 {
        let mut numts = ((b[0] >> 1) & 15) as usize;
        if numts == 0 {
            numts = 16;
        }
        let ahf = b[0] & 1 != 0;
        let hdm = ahf && b.get(1).is_some_and(|v| v & 0x80 != 0);
        let mut t = if ahf { 2 } else { 1 };
        let need = t + if hdm {
            187 + (numts - 1) * 184
        } else {
            numts * 187
        };
        if n < need {
            return None;
        }
        let mut p = AlpPacket {
            ptype: ALP_TS,
            ..Default::default()
        };
        let (h1, h2, h3) = (b[t], b[t + 1], b[t + 2]);
        for i in 0..numts {
            p.data.push(0x47);
            if !hdm || i == 0 {
                p.data.extend_from_slice(&b[t..t + 187]);
                t += 187;
            } else {
                p.data.extend_from_slice(&[
                    h1,
                    h2,
                    (h3 & 0xF0) | (h3.wrapping_add(i as u8) & 0x0F),
                ]);
                p.data.extend_from_slice(&b[t..t + 184]);
                t += 184;
            }
        }
        return Some(Parsed {
            packets: vec![p],
            segment: None,
        });
    }
    if n < 3 {
        return None;
    }
    let pc = (b[0] >> 4) & 1;
    let hm = (b[0] >> 3) & 1;
    let (mut sif, mut hef, mut first) = (false, false, true);
    let (mut sn, mut lsi) = (0u8, false);
    let mut pos = 2;
    let mut count = 0usize;
    if pc == 0 && hm == 1 {
        sif = (b[2] >> 1) & 1 != 0;
        hef = b[2] & 1 != 0;
        pos = 3;
    } else if pc == 1 && hm == 0 {
        sif = (b[2] >> 1) & 1 != 0;
        hef = b[2] & 1 != 0;
        sn = b[2] >> 3;
        lsi = (b[2] >> 2) & 1 != 0;
        first = sn == 0;
        pos = 3;
    } else if pc == 1 {
        sif = b[2] & 1 != 0;
        count = ((b[2] >> 1) & 7) as usize;
        pos = 3 + ((count + 1) * 12).div_ceil(8);
        if pos > n {
            return None;
        }
    }
    let mut p = AlpPacket {
        ptype: ty,
        ..Default::default()
    };
    if ty == ALP_SIGNALING && first {
        let h = b.get(pos..pos + 5)?;
        p.signaling_type = h[0];
        p.signaling_ext = ((h[1] as u16) << 8) | h[2] as u16;
        p.signaling_version = h[3];
        p.signaling_format = h[4] >> 6;
        p.signaling_encoding = (h[4] >> 4) & 3;
        pos += 5;
    }
    if ty == ALP_TYPE_EXT && first {
        let h = b.get(pos..pos + 2)?;
        p.extended_type = ((h[0] as u16) << 8) | h[1] as u16;
        pos += 2;
    }
    if sif {
        p.sid = Some(*b.get(pos)?);
        pos += 1;
    }
    if hef {
        let l = *b.get(pos + 1)? as usize;
        pos += 2 + l + 1;
    }
    if pos > n {
        return None;
    }
    let payload = &b[pos..];
    if pc == 1 && hm == 0 {
        p.data = payload.to_vec();
        return Some(Parsed {
            packets: vec![p],
            segment: Some((sn, lsi)),
        });
    }
    if pc == 1 && hm == 1 {
        let mut comp = Vec::new();
        let mut bit = 24usize;
        for _ in 0..=count {
            let by = bit >> 3;
            let v = if bit & 7 == 0 {
                ((b[by] as usize) << 4) | (b[by + 1] as usize >> 4)
            } else {
                (((b[by] & 0xF) as usize) << 8) | b[by + 1] as usize
            };
            comp.push(v);
            bit += 12;
        }
        let mut out = Vec::new();
        let mut at = 0usize;
        for i in 0..=comp.len() {
            let l = if i < comp.len() {
                comp[i]
            } else {
                payload.len().checked_sub(at)?
            };
            if l == 0 || at + l > payload.len() {
                return None;
            }
            let mut q = p.clone();
            q.data = payload[at..at + l].to_vec();
            out.push(q);
            at += l;
        }
        return Some(Parsed {
            packets: out,
            segment: None,
        });
    }
    p.data = payload.to_vec();
    Some(Parsed {
        packets: vec![p],
        segment: None,
    })
}

/// Cuts ALP packets out of baseband packet payloads.
#[derive(Default)]
pub struct AlpReassembler {
    buf: Vec<u8>,
    synced: bool,
    in_segments: bool,
    seg_next: u8,
    seg_packet: AlpPacket,
    pub packets: u64,
    pub errors: u64,
}

impl AlpReassembler {
    pub fn reset(&mut self) {
        self.buf.clear();
        self.synced = false;
        self.in_segments = false;
        self.seg_next = 0;
    }

    fn emit(&mut self, a: &[u8], out: &mut Vec<AlpPacket>) {
        let Some(p) = alp_parse(a) else {
            self.errors += 1;
            return;
        };
        let Some((sn, last)) = p.segment else {
            self.packets += p.packets.len() as u64;
            out.extend(p.packets);
            return;
        };
        let Some(s) = p.packets.into_iter().next() else {
            return;
        };
        if sn == 0 {
            self.in_segments = true;
            self.seg_next = 1;
            self.seg_packet = s;
        } else if self.in_segments
            && sn == self.seg_next
            && self.seg_packet.data.len() + s.data.len() <= 1 << 20
        {
            self.seg_packet.data.extend_from_slice(&s.data);
            self.seg_next = self.seg_next.wrapping_add(1);
        } else {
            self.in_segments = false;
            self.errors += 1;
            return;
        }
        if last && self.in_segments {
            out.push(std::mem::take(&mut self.seg_packet));
            self.packets += 1;
            self.in_segments = false;
        }
    }

    fn drain(&mut self, out: &mut Vec<AlpPacket>) {
        loop {
            if self.buf.is_empty() {
                return;
            }
            match packet_length(&self.buf) {
                None => {
                    self.errors += 1;
                    self.buf.clear();
                    self.synced = false;
                    return;
                }
                Some(None) => return,
                Some(Some(len)) => {
                    if self.buf.len() < len {
                        return;
                    }
                    let one: Vec<u8> = self.buf.drain(..len).collect();
                    self.emit(&one, out);
                }
            }
        }
    }

    /// The payload of one baseband packet and its pointer (8191: no packet starts here).
    pub fn push(&mut self, payload: &[u8], pointer: usize, out: &mut Vec<AlpPacket>) {
        let size = payload.len();
        let mut start = size;
        if pointer != crate::bb::NO_POINTER && pointer <= size {
            if !self.synced {
                self.buf.clear();
                self.synced = true;
            } else {
                self.buf.extend_from_slice(&payload[..pointer]);
                if !self.buf.is_empty() && packet_length(&self.buf) != Some(Some(self.buf.len())) {
                    // lost baseband packets in between: the joined bytes are not one packet
                    self.errors += 1;
                    self.buf.clear();
                    self.in_segments = false;
                }
            }
            start = pointer;
        } else if !self.synced {
            return;
        } else {
            self.buf.extend_from_slice(payload);
            if let Some(Some(len)) = packet_length(&self.buf)
                && len < self.buf.len()
            {
                self.errors += 1;
                self.reset();
                return;
            }
        }
        self.drain(out);
        if start < size && pointer != crate::bb::NO_POINTER {
            self.buf.extend_from_slice(&payload[start..]);
            self.drain(out);
        }
        if self.buf.len() > MAX_PACKET {
            self.errors += 1;
            self.reset();
        }
    }
}

/// One flow of the link mapping table (A/330 7.1.1).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LmtFlow {
    pub plp: u8,
    pub src_ip: u32,
    pub dst_ip: u32,
    pub src_port: u16,
    pub dst_port: u16,
}

pub fn parse_lmt(p: &[u8]) -> Option<Vec<LmtFlow>> {
    let mut out = Vec::new();
    let mut pos = 0;
    let n_plp = (*p.first()? >> 2) as usize + 1;
    pos += 1;
    for _ in 0..n_plp {
        let h = p.get(pos..pos + 2)?;
        let plp = h[0] >> 2;
        let nf = h[1] as usize;
        pos += 2;
        for _ in 0..nf {
            let f = p.get(pos..pos + 13)?;
            let be32 = |i: usize| u32::from_be_bytes([f[i], f[i + 1], f[i + 2], f[i + 3]]);
            out.push(LmtFlow {
                plp,
                src_ip: be32(0),
                dst_ip: be32(4),
                src_port: u16::from_be_bytes([f[8], f[9]]),
                dst_port: u16::from_be_bytes([f[10], f[11]]),
            });
            let (sidf, comp) = (f[12] & 0x80 != 0, f[12] & 0x40 != 0);
            pos += 13 + sidf as usize + comp as usize;
            if pos > p.len() {
                return None;
            }
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bb::{make_bb_packet, parse_bb_header};

    fn ip(n: usize, seed: u8) -> AlpPacket {
        AlpPacket {
            ptype: ALP_IPV4,
            data: (0..n)
                .map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed))
                .collect(),
            ..Default::default()
        }
    }

    #[test]
    fn reassembly_across_baseband_packets() {
        let pk = vec![ip(30, 1), ip(3000, 2), ip(700, 3), ip(1, 4)];
        let mut stream = Vec::new();
        let mut starts = Vec::new();
        for p in &pk {
            starts.push(stream.len());
            stream.extend(alp_single(p));
        }
        let mut seg = AlpPacket {
            ptype: ALP_SIGNALING,
            signaling_type: 1,
            ..ip(5000, 9)
        };
        seg.ptype = ALP_SIGNALING;
        for s in alp_segments(&seg, 1500) {
            starts.push(stream.len());
            stream.extend(s);
        }
        let ts: Vec<u8> = (0..188 * 3)
            .map(|i| if i % 188 == 0 { 0x47 } else { i as u8 })
            .collect();
        starts.push(stream.len());
        stream.extend(alp_ts(&ts, 0));
        let conc = vec![ip(20, 5), ip(40, 6), ip(33, 7)];
        starts.push(stream.len());
        stream.extend(alp_concatenate(&conc));
        let mut r = AlpReassembler::default();
        let mut out = Vec::new();
        let room = 400;
        let mut pos = 0;
        while pos < stream.len() {
            let ptr = starts
                .iter()
                .find(|&&s| s >= pos && s < pos + room)
                .map(|s| s - pos);
            let (bb, used) = make_bb_packet(room + 2, &stream[pos..], ptr);
            let h = parse_bb_header(&bb).unwrap();
            r.push(
                &bb[h.header_bytes..h.header_bytes + used],
                h.pointer,
                &mut out,
            );
            pos += used;
        }
        let mut want = pk.clone();
        want.push(seg);
        want.push(AlpPacket {
            ptype: ALP_TS,
            data: ts,
            ..Default::default()
        });
        want.extend(conc);
        assert_eq!(out.len(), want.len());
        for (a, b) in out.iter().zip(&want) {
            assert_eq!(a.data, b.data);
            assert_eq!(a.ptype, b.ptype);
        }
        assert_eq!(r.errors, 0);
    }

    #[test]
    fn garbage_does_not_panic() {
        let mut r = AlpReassembler::default();
        let mut out = Vec::new();
        let mut s = 1u32;
        for _ in 0..2000 {
            let v: Vec<u8> = (0..97)
                .map(|_| {
                    s = s.wrapping_mul(1103515245).wrapping_add(12345);
                    (s >> 16) as u8
                })
                .collect();
            r.push(&v, (s % 120) as usize, &mut out);
            let _ = alp_parse(&v);
        }
    }
}
