// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CMMB multiplex frames (GY/T 220.2): the frame and subframe headers, the control information tables of
//! multiplex frame 0 (NIT, CMCT, CSCT), and the remux of the video and audio of the other frames to an MPEG
//! transport stream for the TV front end (H.264 from RFC 3984 payloads in mode-2 multiplex blocks; HE-AAC/AAC
//! to ADTS, DRA as stream type 0x14).
//!
//! The frame header, subframe header and section layouts follow the C++ app (`core/src/cmmb/cmmb_mfs.cpp`),
//! which was checked on captured IQ. The control table layouts (NIT, CMCT, CSCT) are not in the C++ app; they
//! follow GY/T 220.2 as this port reads it and have only been checked against this crate's own generator.
use onair_mode_tvcore::ts::{TS_PACKET, finish_section, make_pes, pes_packets, section_packets};

/// CRC-32/MPEG-2 (GY/T 220.2 Annex A).
pub fn crc32(d: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in d {
        crc ^= (b as u32) << 24;
        for _ in 0..8 {
            crc = if crc & 0x8000_0000 != 0 {
                (crc << 1) ^ 0x04C1_1DB7
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// The CRC-8 of a mode-2 multiplex block header (x^8+x^5+x^4+1).
pub fn crc8(d: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in d {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x31
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// MSB-first bit reader that returns 0 past the end (never panics).
pub struct Bits<'a> {
    d: &'a [u8],
    pub pos: usize,
}

impl<'a> Bits<'a> {
    pub fn new(d: &'a [u8], pos: usize) -> Self {
        Bits { d, pos }
    }
    pub fn take(&mut self, n: usize) -> u32 {
        let mut v = 0u32;
        for _ in 0..n {
            let byte = self.d.get(self.pos >> 3).copied().unwrap_or(0);
            v = (v << 1) | ((byte >> (7 - (self.pos & 7))) & 1) as u32;
            self.pos += 1;
        }
        v
    }
}

/// MSB-first bit writer.
#[derive(Default)]
pub struct BitW {
    pub v: Vec<u8>,
    n: usize,
}

impl BitW {
    pub fn put(&mut self, val: u32, bits: usize) {
        for i in (0..bits).rev() {
            if self.n.is_multiple_of(8) {
                self.v.push(0);
            }
            let b = ((val >> i) & 1) as u8;
            let last = self.v.len() - 1;
            self.v[last] |= b << (7 - (self.n & 7));
            self.n += 1;
        }
    }
}

fn be32(d: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_be_bytes(d.get(at..at + 4)?.try_into().ok()?))
}

/// A multiplex frame header.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MfHeader {
    /// Header bytes including the CRC.
    pub total: usize,
    pub mf_id: u8,
    pub emergency: u8,
    pub update: [u8; 6],
    pub subframes: Vec<usize>,
}

impl MfHeader {
    pub fn payload(&self) -> usize {
        self.subframes.iter().sum()
    }
}

/// Parses the header of a multiplex frame at the start of `p` (start code, length, CRC).
pub fn parse_mf_header(p: &[u8]) -> Option<MfHeader> {
    if p.len() < 9 || p[..4] != [0, 0, 0, 1] {
        return None;
    }
    let hl = p[4] as usize;
    if !(12..=80).contains(&hl) || p.len() < hl + 4 {
        return None;
    }
    if crc32(&p[..hl]) != be32(p, hl)? {
        return None;
    }
    let mut b = Bits::new(p, 40);
    b.take(10);
    let mf_id = b.take(6) as u8;
    let emergency = b.take(2) as u8;
    let next = b.take(1);
    b.take(5);
    let mut update = [0u8; 6];
    for u in update.iter_mut() {
        *u = b.take(4) as u8;
    }
    b.take(4);
    let nsf = b.take(4) as usize;
    if !(1..=15).contains(&nsf) {
        return None;
    }
    let subframes: Vec<usize> = (0..nsf).map(|_| b.take(24) as usize).collect();
    if next == 1 {
        b.take(40);
    }
    if b.pos > hl * 8 {
        return None;
    }
    Some(MfHeader {
        total: hl + 4,
        mf_id,
        emergency,
        update,
        subframes,
    })
}

/// Builds a multiplex frame from its subframes.
pub fn build_mf(mf_id: u8, update: [u8; 6], subframes: &[Vec<u8>]) -> Vec<u8> {
    let nsf = subframes.len().clamp(1, 15);
    let mut w = BitW::default();
    w.put(1, 32);
    w.put(0, 8); // header length, set below
    w.put(1, 5); // protocol version
    w.put(1, 5); // lowest protocol version
    w.put(mf_id as u32, 6);
    w.put(0, 2); // emergency broadcast
    w.put(0, 1); // next frame parameters
    w.put(0, 5);
    for &u in &update {
        w.put(u as u32, 4);
    }
    w.put(0, 4);
    w.put(nsf as u32, 4);
    for i in 0..nsf {
        w.put(subframes.get(i).map_or(0, |s| s.len()) as u32, 24);
    }
    let mut v = w.v;
    v[4] = v.len() as u8;
    let c = crc32(&v);
    v.extend_from_slice(&c.to_be_bytes());
    for s in subframes.iter().take(nsf) {
        v.extend_from_slice(s);
    }
    v
}

/// A subframe header (of a frame other than 0).
#[derive(Clone, Debug, Default)]
pub struct SubHeader {
    pub header_bytes: usize,
    pub start_time: u32,
    pub vid_len: usize,
    pub aud_len: usize,
    pub data_len: usize,
    pub vid_algo: Option<u8>,
    pub aud_algo: Option<u8>,
}

/// One unit of a video or audio section: its bytes and its time (90 kHz).
pub struct Unit<'a> {
    pub data: &'a [u8],
    pub pts: u64,
}

pub fn parse_video_section(sec: &[u8], start: u32) -> Option<Vec<Unit<'_>>> {
    if sec.len() < 6 {
        return None;
    }
    let mut b = Bits::new(sec, 0);
    let hl = b.take(12) as usize;
    b.take(4);
    if hl < 2 || hl + 4 > sec.len() || crc32(&sec[..hl]) != be32(sec, hl)? {
        return None;
    }
    let mut lens = Vec::new();
    while b.pos + 24 <= hl * 8 && lens.len() < 64 {
        let len = b.take(16) as usize;
        b.take(7);
        let rt = if b.take(1) == 1 { b.take(16) } else { 0 };
        lens.push((len, (start as u64 + rt as u64) * 4));
    }
    let pay = &sec[hl + 4..];
    let mut off = 0;
    let mut out = Vec::new();
    for (len, pts) in lens {
        out.push(Unit {
            data: pay.get(off..off + len)?,
            pts,
        });
        off += len;
    }
    Some(out)
}

/// The audio section as the C++ app found it on captured IQ: a unit count, then per unit a 16 bit length,
/// 8 bit flags and a 16 bit relative time, then the CRC-32.
pub fn parse_audio_section(sec: &[u8], start: u32) -> Option<Vec<Unit<'_>>> {
    if sec.len() < 6 {
        return None;
    }
    let ok = |h: usize| h + 4 <= sec.len() && be32(sec, h) == Some(crc32(&sec[..h]));
    let mut hl = None;
    if (1..=60).contains(&sec[0]) && ok(1 + sec[0] as usize * 5) {
        hl = Some(1 + sec[0] as usize * 5);
    }
    if hl.is_none() {
        hl = (2..400.min(sec.len())).find(|&t| ok(t));
    }
    let hl = hl?;
    let n = (hl - 1) / 5;
    if n < 1 || 1 + n * 5 != hl {
        return None;
    }
    let pay = &sec[hl + 4..];
    let mut off = 0;
    let mut out = Vec::new();
    for i in 0..n {
        let p = 1 + i * 5;
        let len = ((sec[p] as usize) << 8) | sec[p + 1] as usize;
        let rt = ((sec[p + 3] as u64) << 8) | sec[p + 4] as u64;
        out.push(Unit {
            data: pay.get(off..off + len)?,
            pts: (start as u64 + rt) * 4,
        });
        off += len;
    }
    Some(out)
}

/// The mode-2 multiplex blocks (0x55 ...) of one unit: the payloads of type `want`.
pub fn mux_payloads(unit: &[u8], want: u8) -> Vec<&[u8]> {
    let mut out = Vec::new();
    let mut off = 0;
    while off + 4 <= unit.len() {
        if unit[off] != 0x55 {
            match unit[off..].iter().position(|&b| b == 0x55) {
                Some(p) => off += p,
                None => break,
            }
            continue;
        }
        let (b1, b2) = (unit[off + 1], unit[off + 2]);
        let typ = (b1 >> 4) & 3;
        let plen = (((b1 & 0xF) as usize) << 8) | b2 as usize;
        let hl = if typ == 2 { 5 } else { 4 };
        if off + hl + plen > unit.len() {
            break;
        }
        if crc8(&unit[off..off + hl - 1]) != unit[off + hl - 1] {
            off += 1;
            continue;
        }
        if typ == want {
            out.push(&unit[off + hl..off + hl + plen]);
        }
        off += hl + plen;
    }
    out
}

/// A mode-2 multiplex block (type 0 video, 1 audio).
pub fn mux_block(typ: u8, payload: &[u8]) -> Vec<u8> {
    let plen = payload.len().min(0xFFF);
    let mut v = vec![0x55, (typ & 3) << 4 | (plen >> 8) as u8, plen as u8];
    v.push(crc8(&v));
    v.extend_from_slice(&payload[..plen]);
    v
}

/// RFC 3984 payloads (single NAL, STAP-A, FU-A) to one Annex B access unit.
pub fn depacketize_h264(rtp: &[&[u8]]) -> Vec<u8> {
    let mut out = Vec::new();
    for pay in rtp {
        let Some(&h) = pay.first() else { continue };
        match h & 0x1F {
            1..=23 => {
                out.extend_from_slice(&[0, 0, 0, 1]);
                out.extend_from_slice(pay);
            }
            24 => {
                let mut i = 1;
                while i + 2 <= pay.len() {
                    let sz = ((pay[i] as usize) << 8) | pay[i + 1] as usize;
                    i += 2;
                    if i + sz > pay.len() {
                        break;
                    }
                    out.extend_from_slice(&[0, 0, 0, 1]);
                    out.extend_from_slice(&pay[i..i + sz]);
                    i += sz;
                }
            }
            28 if pay.len() >= 2 => {
                let fu = pay[1];
                if fu & 0x80 != 0 {
                    out.extend_from_slice(&[0, 0, 0, 1]);
                    out.push((h & 0xE0) | (fu & 0x1F));
                }
                out.extend_from_slice(&pay[2..]);
            }
            _ => {}
        }
    }
    out
}

/// An ADTS header for one raw AAC access unit (AAC-LC, sampling index `sr`).
pub fn adts(au: &[u8], sr: u8, ch: u8) -> Vec<u8> {
    if au.is_empty() || au.len() > 8191 - 7 {
        return Vec::new();
    }
    let full = au.len() + 7;
    let mut v = vec![
        0xFF,
        0xF1,
        (1 << 6) | ((sr & 0xF) << 2) | ((ch >> 2) & 1),
        ((ch & 3) << 6) | ((full >> 11) & 3) as u8,
        (full >> 3) as u8,
        (((full & 7) << 5) | 0x1F) as u8,
        0xFC,
    ];
    v.extend_from_slice(au);
    v
}

/// The audio elementary stream of one mode-2 payload (GY/Z 234): HE-AAC/AAC (algorithm 1, 2) after an
/// optional length-minus-one byte, as ADTS with the 24 kHz core; DRA (0) after its two byte header.
pub fn audio_es(pay: &[u8], algo: u8) -> Vec<u8> {
    if pay.len() < 2 {
        return Vec::new();
    }
    match algo {
        1 | 2 => {
            let off = usize::from(pay[0] as usize + 1 == pay.len());
            adts(&pay[off..], 6, 2)
        }
        0 => pay[2..].to_vec(),
        _ => Vec::new(),
    }
}

// ------------------------------------------------------------------------------------------- control tables

/// The control information tables of multiplex frame 0, as far as they were read.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ControlTables {
    pub network_name: Option<String>,
    pub network_id: Option<u16>,
    pub frequency_hz: Option<u64>,
    /// CMCT: (mf id, modulation, ldpc rate, rs code, scrambler, timeslots, service ids).
    pub multiplex: Vec<CmctEntry>,
    /// CSCT: the service ids of the continuous services.
    pub services: Vec<u16>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct CmctEntry {
    pub mf_id: u8,
    pub rs: u8,
    pub interleave: u8,
    pub ldpc: u8,
    pub modulation: u8,
    pub scrambler: u8,
    pub slots: Vec<u8>,
    pub service_ids: Vec<u16>,
}

pub const TABLE_NIT: u8 = 0x01;
pub const TABLE_CMCT: u8 = 0x02;
pub const TABLE_CSCT: u8 = 0x03;

fn crc_ok(t: &[u8]) -> bool {
    t.len() >= 5 && be32(t, t.len() - 4) == Some(crc32(&t[..t.len() - 4]))
}

// ------------------------------------------------------------------------------------------- the remux

/// What one multiplex frame identifier carried.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MfStat {
    pub frames: u64,
    pub subframes: u64,
    pub bytes: u64,
    pub vid_algo: Option<u8>,
    pub aud_algo: Option<u8>,
    pub video_aus: u64,
    pub audio_aus: u64,
}

/// Multiplex frames in, transport stream packets out (PAT, PMT, SDT, PES).
pub struct MfsToTs {
    cc: Vec<u8>,
    version: u8,
    programs: u64,
    audio: u64,
    audio_type: [u8; 64],
    pub stats: Vec<MfStat>,
    pub control: ControlTables,
    pub control_seen: bool,
    pub ts_packets: u64,
}

impl Default for MfsToTs {
    fn default() -> Self {
        Self::new()
    }
}

const TSID: u16 = 1;
const ONID: u16 = 0x2160;

// ------------------------------------------------------------------------------------------- the generator

/// A multiplex frame stream for the test signal: frame 0 with the control tables, then frame 1 with one
/// subframe of H.264 video (an access unit delimiter and a filler NAL unit per unit, so the player only
/// sees a stream), alternating.
pub struct MfsGen {
    n: u64,
    pub control: ControlTables,
}

impl Default for MfsGen {
    fn default() -> Self {
        Self::new()
    }
}

mod mfs_gen;
mod mfs_to_ts;
pub use mfs_to_ts::*;

#[cfg(test)]
mod tests;
