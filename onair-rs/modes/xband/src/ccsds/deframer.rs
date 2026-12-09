// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CCSDS pieces, copied from the wxsat crate (modes/wxsat/src/ccsds.rs; port of core/src/meteor/meteor_proto.cpp's
// frame layer, core/src/hrpt/hrpt_proto.cpp's Viterbi and core/src/ccsds/ccsds_rice.cpp), with the Rice coder's
// plain CCSDS 121 bit stream (no byte alignment between reference sample intervals, as VIIRS sends it) added:
// the randomiser, Reed-Solomon (255,223) in the dual or the conventional basis, the K = 7 r = 1/2
// convolutional code and a soft Viterbi decoder, a bit deframer, CRC-16, space packets across
// M_PDU zones (both directions) and the CCSDS 121 Rice coder.

use super::*;

impl Deframer {
    pub fn new(
        sync: u64,
        sync_bits: usize,
        frame_bits: usize,
        tol_acq: u32,
        tol_track: u32,
        allow_inv: bool,
    ) -> Self {
        let mut d = Deframer {
            sync,
            mask: if sync_bits >= 64 {
                !0
            } else {
                (1u64 << sync_bits) - 1
            },
            sync_bits,
            frame_bits,
            tol_acq,
            tol_track,
            allow_inv,
            frame: vec![0; frame_bits.div_ceil(8)],
            ..Default::default()
        };
        d.reset();
        d
    }
    pub fn reset(&mut self) {
        self.lock = false;
        self.inv = false;
        self.pos = 0;
        self.misses = 0;
        self.sr = 0;
    }
    pub fn locked(&self) -> bool {
        self.lock
    }
    /// Frames only after a second sync word one frame after the first (long sync-free frames on noise).
    pub fn set_confirm(&mut self, on: bool) {
        self.confirm = on;
    }
    pub(super) fn start(&mut self) {
        self.frame.fill(0);
        for b in 0..self.sync_bits {
            if self.sync >> (self.sync_bits - 1 - b) & 1 != 0 {
                self.frame[b >> 3] |= 0x80 >> (b & 7);
            }
        }
        self.pos = self.sync_bits;
    }
    /// One bit; Some(frame) when a frame is complete.
    #[inline]
    pub fn push(&mut self, bit: u8) -> Option<&[u8]> {
        let bit = bit & 1;
        self.sr = self.sr << 1 | bit as u64;
        if self.lock && self.pos >= self.sync_bits {
            if bit ^ self.inv as u8 != 0 {
                self.frame[self.pos >> 3] |= 0x80 >> (self.pos & 7);
            }
            self.pos += 1;
            if self.pos == self.frame_bits {
                self.pos = 0;
                if !self.confirmed {
                    return None;
                }
                return Some(&self.frame);
            }
            return None;
        }
        let e = ((self.sr ^ self.sync) & self.mask).count_ones();
        let ei = if self.allow_inv {
            self.sync_bits as u32 - e
        } else {
            self.sync_bits as u32 + 1
        };
        if self.lock {
            self.pos += 1;
            if self.pos < self.sync_bits {
                return None;
            }
            if e.min(ei) <= self.tol_track {
                self.confirmed = true;
                self.misses = 0;
                self.inv = ei < e;
                self.hits += 1;
                self.start();
                return None;
            }
            self.misses += 1;
            if self.misses > 3 {
                self.lock = false;
                self.pos = 0;
                return None;
            }
            self.start();
            return None;
        }
        if e <= self.tol_acq || ei <= self.tol_acq {
            self.lock = true;
            self.confirmed = !self.confirm;
            self.inv = ei < e;
            self.hits += 1;
            self.misses = 0;
            self.start();
        }
        None
    }
}

// ------------------------------------------------------------------ CRC
/// CRC-16 CCITT (0x1021, start 0xFFFF, no final XOR).
pub fn crc16(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in p {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

impl Default for PacketDemux {
    fn default() -> Self {
        PacketDemux {
            buf: Vec::new(),
            have: false,
            last: None,
            packets: 0,
            dropped: 0,
            keep_idle: false,
            strict_version: true,
        }
    }
}

impl PacketDemux {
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
            if self.strict_version && h[0] >> 5 != 0 {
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
            if apid != 0x7FF || self.keep_idle {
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
    /// One zone: the frame counter, the first header pointer (0x7FF none) and the zone bytes.
    pub fn push(
        &mut self,
        counter: u32,
        counter_mod: u32,
        fhp: usize,
        zone: &[u8],
        out: &mut Vec<Packet>,
    ) {
        if let Some(l) = self.last {
            if counter != (l + 1) % counter_mod {
                if self.have && !self.buf.is_empty() {
                    self.dropped += 1;
                }
                self.have = false;
                self.buf.clear();
            }
        }
        self.last = Some(counter);
        if fhp == 0x7FF {
            if self.have {
                self.take(zone, out);
            }
            return;
        }
        if fhp >= zone.len() {
            return;
        }
        if self.have {
            self.take(&zone[..fhp], out);
        }
        if !self.buf.is_empty() {
            self.dropped += 1;
        }
        self.buf.clear();
        self.have = true;
        self.take(&zone[fhp..], out);
    }
}

impl PacketMux {
    pub fn new(zone: usize) -> Self {
        PacketMux {
            zone,
            ..Default::default()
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
    pub fn waiting(&self) -> usize {
        self.q.len()
    }
    /// Pad the last zone with an idle packet.
    pub fn flush(&mut self) {
        let z = self.zone;
        let mut pad = z - self.q.len() % z;
        if pad == z && !self.q.is_empty() {
            return;
        }
        if pad < 7 {
            pad += z;
        }
        let fill = vec![0x55u8; pad - 6];
        self.add(0x7FF, 3, 0, &fill);
    }
    /// The next zone and its first header pointer, None when less than a zone waits.
    pub fn next(&mut self) -> Option<(usize, Vec<u8>)> {
        let z = self.zone;
        if self.q.len() < z {
            return None;
        }
        let fhp = self
            .starts
            .iter()
            .copied()
            .find(|&s| s < z)
            .unwrap_or(0x7FF);
        let zone: Vec<u8> = self.q.drain(..z).collect();
        self.starts = self
            .starts
            .iter()
            .filter(|&&s| s >= z)
            .map(|s| s - z)
            .collect();
        Some((fhp, zone))
    }
}

pub(super) fn id_length(bps: u32) -> u32 {
    if bps <= 8 {
        3
    } else if bps <= 16 {
        4
    } else {
        5
    }
}

pub(super) fn map_residual(x: i64, xhat: i64, xmax: i64) -> u32 {
    let d = x - xhat;
    let theta = xhat.min(xmax - xhat);
    if d >= 0 && d <= theta {
        (2 * d) as u32
    } else if d < 0 && -d <= theta {
        (-2 * d - 1) as u32
    } else {
        (theta + d.abs()) as u32
    }
}

pub(super) fn unmap_residual(m: u32, xhat: i64, xmax: i64) -> i64 {
    let theta = xhat.min(xmax - xhat);
    if m as i64 <= 2 * theta {
        if m & 1 != 0 {
            xhat - (m as i64 + 1) / 2
        } else {
            xhat + m as i64 / 2
        }
    } else {
        let a = m as i64 - theta;
        if xhat - theta == 0 {
            xhat + a
        } else {
            xhat - a
        }
    }
}

impl BitRd<'_> {
    pub(super) fn get(&mut self, k: u32) -> u32 {
        let mut v = 0u32;
        for _ in 0..k {
            if self.pos >= self.p.len() * 8 {
                self.bad = true;
                return 0;
            }
            v = (v << 1) | ((self.p[self.pos >> 3] >> (7 - (self.pos & 7))) & 1) as u32;
            self.pos += 1;
        }
        v
    }
    pub(super) fn fs(&mut self) -> u32 {
        let mut z = 0u32;
        loop {
            if self.pos >= self.p.len() * 8 {
                self.bad = true;
                return 0;
            }
            let b = (self.p[self.pos >> 3] >> (7 - (self.pos & 7))) & 1;
            self.pos += 1;
            if b != 0 {
                return z;
            }
            z += 1;
            if z > (1 << 20) {
                self.bad = true;
                return 0;
            }
        }
    }
    pub(super) fn align(&mut self) {
        self.pos = (self.pos + 7) & !7;
    }
}
