// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Baseband frames to transport stream packets (ETSI EN 302 755 clause 5.1 / EN 302 307: mode adaptation, normal
//! and high-efficiency mode): port of `BbUnpacker` (`core/src/tv/bbunpack.cpp`) and the BB header of
//! `core/src/t2/t2fec.cpp`, for DVB-T2 and DVB-S2. Frames are given as bytes (the 10 header bytes first).

use crate::ts::{TS_PACKET, TsSink};

/// CRC-8 (polynomial 0xD5, MSB first, initial 0).
const CRC8: [u8; 256] = {
    let mut t = [0u8; 256];
    let mut v = 0;
    while v < 256 {
        let mut c = v as u8;
        let mut b = 0;
        while b < 8 {
            c = if c & 0x80 != 0 {
                (c << 1) ^ 0xD5
            } else {
                c << 1
            };
            b += 1;
        }
        t[v] = c;
        v += 1;
    }
    t
};

/// CRC-8 of bytes.
pub fn crc8(p: &[u8]) -> u8 {
    p.iter().fold(0u8, |c, &b| CRC8[(c ^ b) as usize])
}

/// The BB header (10 bytes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BbHeader {
    /// TS/GS: 3 = transport stream.
    pub ts_gs: u8,
    /// 1 single input stream.
    pub sis_mis: u8,
    pub ccm_acm: u8,
    pub issyi: u8,
    pub npd: u8,
    pub ro: u8,
    pub isi: u8,
    /// User packet length in bits.
    pub upl: u16,
    /// Data field length in bits.
    pub dfl: u16,
    pub sync: u8,
    /// Distance in bits to the first user packet start, 0xFFFF none.
    pub syncd: u16,
    /// The CRC-8 was right (normal mode, or high-efficiency mode with the mode bit XORed in).
    pub crc_ok: bool,
    /// High-efficiency mode.
    pub hem: bool,
    /// 24-bit ISSY (HEM).
    pub issy: u32,
}

impl Default for BbHeader {
    fn default() -> Self {
        BbHeader {
            ts_gs: 3,
            sis_mis: 1,
            ccm_acm: 1,
            issyi: 0,
            npd: 0,
            ro: 0,
            isi: 0,
            upl: 1504,
            dfl: 0,
            sync: 0x47,
            syncd: 0,
            crc_ok: false,
            hem: false,
            issy: 0,
        }
    }
}

impl BbHeader {
    /// Parse the 10 header bytes.
    pub fn parse(b: &[u8]) -> Option<BbHeader> {
        if b.len() < 10 {
            return None;
        }
        let crc = crc8(&b[..9]);
        let hem = crc == b[9] ^ 1;
        let mut h = BbHeader {
            ts_gs: b[0] >> 6,
            sis_mis: (b[0] >> 5) & 1,
            ccm_acm: (b[0] >> 4) & 1,
            issyi: (b[0] >> 3) & 1,
            npd: (b[0] >> 2) & 1,
            ro: b[0] & 3,
            isi: b[1],
            upl: u16::from_be_bytes([b[2], b[3]]),
            dfl: u16::from_be_bytes([b[4], b[5]]),
            sync: b[6],
            syncd: u16::from_be_bytes([b[7], b[8]]),
            crc_ok: crc == b[9] || hem,
            hem,
            issy: 0,
        };
        if hem {
            h.issy = ((h.upl as u32) << 8) | h.sync as u32;
            h.upl = 1504;
            h.sync = 0x47;
        }
        Some(h)
    }

    /// The 10 header bytes (normal mode unless `hem`).
    pub fn build(&self) -> [u8; 10] {
        let mut b = [0u8; 10];
        b[0] = (self.ts_gs << 6)
            | (self.sis_mis << 5)
            | (self.ccm_acm << 4)
            | (self.issyi << 3)
            | (self.npd << 2)
            | (self.ro & 3);
        b[1] = self.isi;
        b[2..4].copy_from_slice(&self.upl.to_be_bytes());
        b[4..6].copy_from_slice(&self.dfl.to_be_bytes());
        b[6] = self.sync;
        b[7..9].copy_from_slice(&self.syncd.to_be_bytes());
        b[9] = crc8(&b[..9]) ^ self.hem as u8;
        b
    }
}

/// Counters of the unpacker.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BbStats {
    pub frames: u64,
    pub frames_lost: u64,
    pub packets: u64,
    pub null_inserted: u64,
    pub resyncs: u64,
    pub crc_errors: u64,
    pub unsupported: u64,
    pub other_isi: u64,
}

/// BB frames in, transport packets out.
#[derive(Clone, Debug)]
pub struct BbUnpacker {
    stats: BbStats,
    partial: Vec<u8>,
    gap: bool,
    last_crc: Option<u8>,
    isi: Option<u8>,
}

impl Default for BbUnpacker {
    fn default() -> Self {
        BbUnpacker {
            stats: BbStats::default(),
            partial: Vec::new(),
            gap: true,
            last_crc: None,
            isi: None,
        }
    }
}

impl BbUnpacker {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stats(&self) -> BbStats {
        self.stats
    }

    /// A frame could not be decoded (call it for every lost FEC block): the partial packet is dropped and the next
    /// packet is marked as following a loss.
    pub fn lost(&mut self, sink: &mut dyn TsSink) {
        self.stats.frames_lost += 1;
        if !self.gap {
            sink.mark_loss();
        }
        self.gap = true;
        self.partial.clear();
        self.last_crc = None;
    }

    fn emit(&mut self, payload: &[u8], sink: &mut dyn TsSink) {
        let mut p = [0u8; TS_PACKET];
        p[0] = 0x47;
        p[1..].copy_from_slice(&payload[..187]);
        self.stats.packets += 1;
        sink.push_packet(&p);
    }

    /// One BB frame (header and data field, bytes).
    pub fn push(&mut self, frame: &[u8], sink: &mut dyn TsSink) {
        let Some(h) = BbHeader::parse(frame) else {
            self.lost(sink);
            return;
        };
        if !h.crc_ok {
            self.lost(sink);
            return;
        }
        self.stats.frames += 1;
        if h.ts_gs != 3 {
            self.stats.unsupported += 1;
            self.lost(sink);
            self.stats.frames_lost -= 1;
            return;
        }
        if h.sis_mis == 0 {
            match self.isi {
                None => self.isi = Some(h.isi),
                Some(i) if i != h.isi => {
                    self.stats.other_isi += 1;
                    return;
                }
                _ => {}
            }
        }
        let dfl = h.dfl as usize;
        if dfl == 0 || !dfl.is_multiple_of(8) || 10 + dfl / 8 > frame.len() {
            self.stats.unsupported += 1;
            return;
        }
        let data = &frame[10..10 + dfl / 8];
        let len = data.len();
        let mut stride = if h.hem { 187 } else { 188 };
        if h.npd != 0 {
            stride += 1;
        }
        if h.issyi != 0 && !h.hem {
            stride += 2;
        }
        let sd = if h.syncd == 0xFFFF {
            None
        } else {
            Some(h.syncd as usize / 8)
        };
        let head = sd.map_or(len, |s| s.min(len));
        if !self.partial.is_empty() && !self.gap {
            self.partial.extend_from_slice(&data[..head]);
            if self.partial.len() == stride {
                let pk = std::mem::take(&mut self.partial);
                self.finish(&pk, &h, stride, sink);
            } else if self.partial.len() < stride && sd.is_none() {
                return; // still incomplete: wait for the next frame
            } else {
                self.stats.resyncs += 1;
                self.partial.clear();
                sink.mark_loss();
            }
        } else {
            if !self.partial.is_empty() {
                self.stats.resyncs += 1;
            }
            self.partial.clear();
        }
        self.gap = false;
        let Some(mut pos) = sd else { return };
        while pos + stride <= len {
            self.finish(&data[pos..pos + stride], &h, stride, sink);
            pos += stride;
        }
        if pos < len {
            self.partial = data[pos..].to_vec();
        }
    }

    fn finish(&mut self, pk: &[u8], h: &BbHeader, stride: usize, sink: &mut dyn TsSink) {
        let o = if h.hem { 0 } else { 1 };
        if !h.hem && self.last_crc.is_some_and(|c| c != pk[0]) {
            self.stats.crc_errors += 1;
        }
        self.emit(&pk[o..o + 187], sink);
        self.last_crc = Some(crc8(&pk[o..o + 187]));
        if h.npd != 0 {
            let mut null = [0xFFu8; 187];
            null[0] = 0x1F;
            null[1] = 0xFF;
            null[2] = 0x10;
            for _ in 0..pk[stride - 1] {
                self.emit(&null, sink);
                self.stats.null_inserted += 1;
            }
        }
    }
}

/// Pack transport packets into BB frames (normal mode, single stream), for test signals of T2 / S2 receivers.
/// `kbch` is the BBFRAME size in bytes (header included); returns the frames, the last one padded.
pub fn pack_bbframes(packets: &[[u8; TS_PACKET]], kbch: usize) -> Vec<Vec<u8>> {
    let dfl_bytes = kbch.saturating_sub(10).max(1);
    // the user packets with the sync byte replaced by the CRC-8 of the previous packet
    let mut stream = Vec::with_capacity(packets.len() * 188);
    let mut crc = 0u8;
    for p in packets {
        stream.push(crc);
        stream.extend_from_slice(&p[1..]);
        crc = crc8(&p[1..]);
    }
    let mut out = Vec::new();
    let mut pos = 0;
    while pos < stream.len() {
        let n = dfl_bytes.min(stream.len() - pos);
        // the first packet start in this data field
        let rel = (188 - pos % 188) % 188;
        let syncd = if rel < n { (rel * 8) as u16 } else { 0xFFFF };
        let h = BbHeader {
            dfl: (n * 8) as u16,
            syncd,
            ..Default::default()
        };
        let mut f = h.build().to_vec();
        f.extend_from_slice(&stream[pos..pos + n]);
        f.resize(kbch.max(f.len()), 0);
        out.push(f);
        pos += n;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        let pk: Vec<[u8; 188]> = (0..50u8)
            .map(|i| {
                let mut p = [i; 188];
                p[0] = 0x47;
                p[1] = 0x01;
                p
            })
            .collect();
        let frames = pack_bbframes(&pk, 4000);
        let mut un = BbUnpacker::new();
        let mut got: Vec<[u8; 188]> = Vec::new();
        for f in &frames {
            un.push(f, &mut got);
        }
        // the first packet has no previous CRC; every packet comes out
        assert_eq!(got.len(), 50);
        assert_eq!(got, pk);
        assert_eq!(un.stats().crc_errors, 0);
        let h = BbHeader::parse(&frames[0]).unwrap();
        assert!(h.crc_ok && !h.hem && h.ts_gs == 3);
        // a lost frame: packets of the next frame resume at its sync distance
        let mut un = BbUnpacker::new();
        let mut got: Vec<[u8; 188]> = Vec::new();
        un.push(&frames[0], &mut got);
        un.lost(&mut got);
        un.push(&frames[2], &mut got);
        assert!(got.len() < 50 && got.iter().all(|p| p[0] == 0x47));
        un.push(&[0u8; 3], &mut got);
    }
}
