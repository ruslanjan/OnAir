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

pub fn parse_sub(sf: &[u8]) -> Option<SubHeader> {
    if sf.len() < 6 {
        return None;
    }
    let hl = sf[0] as usize;
    if hl < 2 || hl + 4 > sf.len() || crc32(&sf[..hl]) != be32(sf, hl)? {
        return None;
    }
    let f = sf[1];
    let mut b = Bits::new(&sf[..hl], 16);
    let mut h = SubHeader {
        header_bytes: hl + 4,
        ..Default::default()
    };
    if f & 0x80 != 0 {
        h.start_time = b.take(32);
    }
    let (mut nv, mut na) = (0, 0);
    if f & 0x40 != 0 {
        h.vid_len = b.take(21) as usize;
        nv = b.take(3);
    }
    if f & 0x20 != 0 {
        h.aud_len = b.take(21) as usize;
        na = b.take(3);
    }
    if f & 0x10 != 0 {
        h.data_len = b.take(21) as usize;
        b.take(3);
    }
    if f & 0x08 != 0 {
        for i in 0..nv {
            let algo = b.take(3) as u8;
            if i == 0 {
                h.vid_algo = Some(algo);
            }
            let (br, disp, res, fr) = (b.take(1), b.take(1), b.take(1), b.take(1));
            b.take(1);
            if br == 1 {
                b.take(16);
            }
            if disp == 1 {
                b.take(16);
            }
            if res == 1 {
                b.take(24);
            }
            if fr == 1 {
                b.take(8);
            }
        }
        for j in 0..na {
            let algo = b.take(4) as u8;
            if j == 0 {
                h.aud_algo = Some(algo);
            }
            let (br, sr, desc) = (b.take(1), b.take(1), b.take(1));
            b.take(1);
            if br == 1 {
                b.take(16);
            }
            if sr == 1 {
                b.take(8);
            }
            if desc == 1 {
                b.take(24);
            }
        }
    }
    Some(h)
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

impl ControlTables {
    /// One table (a whole subframe of frame 0, its CRC-32 at the end). True when it was read.
    pub fn parse(&mut self, t: &[u8]) -> bool {
        if !crc_ok(t) {
            return false;
        }
        let body = &t[..t.len() - 4];
        let mut b = Bits::new(body, 8);
        let end = body.len() * 8;
        match t[0] {
            TABLE_NIT => {
                b.take(8); // update number, reserved
                b.take(40); // system time
                b.take(24); // country code
                b.take(4);
                let id = b.take(12) as u16;
                let n = b.take(8) as usize;
                let mut name = Vec::new();
                for _ in 0..n {
                    name.push(b.take(8) as u8);
                }
                b.take(8); // this frequency number
                let f = b.take(32) as u64;
                if b.pos > end {
                    return false;
                }
                self.network_id = Some(id);
                self.network_name = Some(String::from_utf8_lossy(&name).into_owned());
                self.frequency_hz = Some(f * 10);
                true
            }
            TABLE_CMCT => {
                b.take(8); // frequency point
                b.take(8); // update number, reserved
                let n = b.take(6) as usize;
                b.take(2);
                let mut v = Vec::new();
                for _ in 0..n {
                    let mut e = CmctEntry {
                        mf_id: b.take(6) as u8,
                        rs: b.take(2) as u8,
                        interleave: b.take(2) as u8,
                        ldpc: b.take(2) as u8,
                        modulation: b.take(2) as u8,
                        ..Default::default()
                    };
                    b.take(1);
                    e.scrambler = b.take(3) as u8;
                    let ns = b.take(6) as usize;
                    b.take(2);
                    for _ in 0..ns {
                        b.take(2);
                        e.slots.push(b.take(6) as u8);
                    }
                    let nsub = b.take(4) as usize;
                    b.take(4);
                    for _ in 0..nsub {
                        b.take(8);
                        e.service_ids.push(b.take(16) as u16);
                    }
                    if b.pos > end {
                        return false;
                    }
                    v.push(e);
                }
                self.multiplex = v;
                true
            }
            TABLE_CSCT => {
                b.take(16); // length
                b.take(16); // section number, count
                b.take(8); // update number, reserved
                let n = b.take(16) as usize;
                let mut v = Vec::new();
                for _ in 0..n.min(4096) {
                    let id = b.take(16) as u16;
                    b.take(8); // frequency point
                    if b.pos > end {
                        return false;
                    }
                    v.push(id);
                }
                self.services = v;
                true
            }
            _ => false,
        }
    }

    /// Builds the tables (the generator).
    pub fn build(&self) -> Vec<Vec<u8>> {
        let fin = |w: BitW| {
            let mut v = w.v;
            let c = crc32(&v);
            v.extend_from_slice(&c.to_be_bytes());
            v
        };
        let mut out = Vec::new();
        let mut w = BitW::default();
        w.put(TABLE_NIT as u32, 8);
        w.put(0, 8);
        w.put(0, 40);
        w.put(0x43_484E, 24); // "CHN"
        w.put(0, 4);
        w.put(self.network_id.unwrap_or(0) as u32 & 0xFFF, 12);
        let name = self.network_name.clone().unwrap_or_default();
        let name = &name.as_bytes()[..name.len().min(255)];
        w.put(name.len() as u32, 8);
        for &c in name {
            w.put(c as u32, 8);
        }
        w.put(0, 8);
        w.put((self.frequency_hz.unwrap_or(0) / 10) as u32, 32);
        w.put(8, 4); // 8 MHz
        w.put(0, 4);
        out.push(fin(w));
        let mut w = BitW::default();
        w.put(TABLE_CMCT as u32, 8);
        w.put(0, 8);
        w.put(0, 8);
        w.put(self.multiplex.len() as u32, 6);
        w.put(0, 2);
        for e in &self.multiplex {
            w.put(e.mf_id as u32, 6);
            w.put(e.rs as u32, 2);
            w.put(e.interleave as u32, 2);
            w.put(e.ldpc as u32, 2);
            w.put(e.modulation as u32, 2);
            w.put(0, 1);
            w.put(e.scrambler as u32, 3);
            w.put(e.slots.len() as u32, 6);
            w.put(0, 2);
            for &s in &e.slots {
                w.put(0, 2);
                w.put(s as u32, 6);
            }
            w.put(e.service_ids.len() as u32, 4);
            w.put(0, 4);
            for (i, &s) in e.service_ids.iter().enumerate() {
                w.put(i as u32, 4);
                w.put(0, 4);
                w.put(s as u32, 16);
            }
        }
        out.push(fin(w));
        let mut w = BitW::default();
        w.put(TABLE_CSCT as u32, 8);
        w.put((7 + 3 * self.services.len()) as u32, 16);
        w.put(0, 16);
        w.put(0, 8);
        w.put(self.services.len() as u32, 16);
        for &s in &self.services {
            w.put(s as u32, 16);
            w.put(0, 8);
        }
        out.push(fin(w));
        out
    }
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

impl MfsToTs {
    pub fn new() -> Self {
        MfsToTs {
            cc: vec![0; 8192],
            version: 0,
            programs: 0,
            audio: 0,
            audio_type: [0; 64],
            stats: vec![MfStat::default(); 64],
            control: ControlTables::default(),
            control_seen: false,
            ts_packets: 0,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    fn section(&mut self, pid: u16, s: Vec<u8>, out: &mut Vec<[u8; TS_PACKET]>) {
        let s = finish_section(s);
        let cc = &mut self.cc[pid as usize];
        section_packets(pid, &s, cc, out);
    }

    fn service_id(&self, mf: usize) -> u16 {
        self.control
            .multiplex
            .iter()
            .find(|e| e.mf_id as usize == mf)
            .and_then(|e| e.service_ids.first().copied())
            .unwrap_or(mf as u16)
    }

    fn tables(&mut self, out: &mut Vec<[u8; TS_PACKET]>) {
        let v = (self.version & 31) << 1;
        let mut pat = vec![0x00, 0xB0, 0, (TSID >> 8) as u8, TSID as u8, 0xC1 | v, 0, 0];
        let mut sdt = vec![0x42, 0xF0, 0, (TSID >> 8) as u8, TSID as u8, 0xC1 | v, 0, 0];
        sdt.extend_from_slice(&[(ONID >> 8) as u8, ONID as u8, 0xFF]);
        let net = self
            .control
            .network_name
            .clone()
            .unwrap_or_else(|| "CMMB".into());
        for mf in 1..40usize {
            if self.programs & (1 << mf) == 0 {
                continue;
            }
            let pmt = 0x20 + mf as u16;
            pat.extend_from_slice(&[0, mf as u8, 0xE0 | (pmt >> 8) as u8, pmt as u8]);
            let name = format!("CMMB service {} (MF {mf})", self.service_id(mf));
            let mut d = vec![0x48, 0, 0x01, net.len().min(60) as u8];
            d.extend_from_slice(&net.as_bytes()[..net.len().min(60)]);
            d.push(name.len() as u8);
            d.extend_from_slice(name.as_bytes());
            d[1] = (d.len() - 2) as u8;
            sdt.extend_from_slice(&[
                0,
                mf as u8,
                0xFC,
                0x80 | (d.len() >> 8) as u8,
                d.len() as u8,
            ]);
            sdt.extend_from_slice(&d);
        }
        self.section(0, pat, out);
        for mf in 1..40usize {
            if self.programs & (1 << mf) == 0 {
                continue;
            }
            let (vp, ap) = (0x100 + mf as u16, 0x180 + mf as u16);
            let mut s = vec![0x02, 0xB0, 0, 0, mf as u8, 0xC1 | v, 0, 0];
            s.extend_from_slice(&[0xE0 | (vp >> 8) as u8, vp as u8, 0xF0, 0]);
            s.extend_from_slice(&[0x1B, 0xE0 | (vp >> 8) as u8, vp as u8, 0xF0, 0]);
            if self.audio & (1 << mf) != 0 {
                let t = if self.audio_type[mf] == 0 {
                    0x0F
                } else {
                    self.audio_type[mf]
                };
                s.extend_from_slice(&[t, 0xE0 | (ap >> 8) as u8, ap as u8]);
                if t == 0x14 {
                    s.extend_from_slice(&[0xF0, 6, 0x05, 4, b'D', b'R', b'A', b'1']);
                } else {
                    s.extend_from_slice(&[0xF0, 0]);
                }
            }
            self.section(0x20 + mf as u16, s, out);
        }
        self.section(0x11, sdt, out);
    }

    fn pes(&mut self, pid: u16, sid: u8, es: &[u8], pts: u64, out: &mut Vec<[u8; TS_PACKET]>) {
        let pes = make_pes(sid, Some(pts as f64 / 90000.0), es, sid == 0xE0);
        let cc = &mut self.cc[pid as usize];
        pes_packets(pid, &pes, cc, (sid == 0xE0).then_some(pts), out);
    }

    /// One whole multiplex frame. False when it is not a valid frame.
    pub fn feed(&mut self, f: &[u8], out: &mut Vec<[u8; TS_PACKET]>) -> bool {
        let Some(h) = parse_mf_header(f) else {
            return false;
        };
        if h.total + h.payload() > f.len() {
            return false;
        }
        let n0 = out.len();
        let mf = h.mf_id as usize;
        let st = &mut self.stats[mf];
        st.frames += 1;
        st.bytes += (h.total + h.payload()) as u64;
        let mut cur = h.total;
        let mut tables_due = false;
        for &len in &h.subframes {
            let sf = &f[cur..cur + len];
            cur += len;
            if mf == 0 {
                if self.control.parse(sf) {
                    self.control_seen = true;
                }
                continue;
            }
            let Some(sh) = parse_sub(sf) else { continue };
            self.stats[mf].subframes += 1;
            if sh.vid_algo.is_some() {
                self.stats[mf].vid_algo = sh.vid_algo;
            }
            if sh.aud_algo.is_some() {
                self.stats[mf].aud_algo = sh.aud_algo;
            }
            let body = &sf[sh.header_bytes.min(sf.len())..];
            let have_vid = sh.vid_len > 0 && sh.vid_algo.is_none_or(|a| a == 1);
            let have_aud = sh.aud_len > 0 && sh.aud_algo.is_some_and(|a| a <= 2);
            let mut emitted = false;
            if have_vid
                && let Some(units) = body
                    .get(..sh.vid_len)
                    .and_then(|s| parse_video_section(s, sh.start_time))
            {
                if self.programs & (1 << mf) == 0 {
                    self.programs |= 1 << mf;
                    self.version = self.version.wrapping_add(1);
                    tables_due = true;
                }
                if tables_due {
                    self.tables(out);
                    tables_due = false;
                }
                for u in units {
                    let au = depacketize_h264(&mux_payloads(u.data, 0));
                    if au.is_empty() {
                        continue;
                    }
                    self.pes(0x100 + mf as u16, 0xE0, &au, u.pts, out);
                    self.stats[mf].video_aus += 1;
                    emitted = true;
                }
            }
            if have_aud
                && let Some(units) = body
                    .get(sh.vid_len..sh.vid_len + sh.aud_len)
                    .and_then(|s| parse_audio_section(s, sh.start_time))
            {
                let algo = sh.aud_algo.unwrap_or(1);
                let t = if algo == 0 { 0x14 } else { 0x0F };
                for u in units {
                    for p in mux_payloads(u.data, 1) {
                        let es = audio_es(p, algo);
                        if es.is_empty()
                            || (t == 0x14 && (es.len() < 6 || es[0] != 0x7F || es[1] != 0xFF))
                        {
                            continue;
                        }
                        if self.programs & (1 << mf) == 0
                            || self.audio & (1 << mf) == 0
                            || self.audio_type[mf] != t
                        {
                            self.programs |= 1 << mf;
                            self.audio |= 1 << mf;
                            self.audio_type[mf] = t;
                            self.version = self.version.wrapping_add(1);
                            self.tables(out);
                        }
                        self.pes(0x180 + mf as u16, 0xC0, &es, u.pts, out);
                        self.stats[mf].audio_aus += 1;
                        emitted = true;
                    }
                }
            }
            let aus = self.stats[mf].video_aus + self.stats[mf].audio_aus;
            if emitted && aus % 32 == 1 {
                self.tables(out);
            }
        }
        self.ts_packets += (out.len() - n0) as u64;
        true
    }
}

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

impl MfsGen {
    pub fn new() -> Self {
        MfsGen {
            n: 0,
            control: ControlTables {
                network_name: Some("OnAir CMMB".into()),
                network_id: Some(0x123),
                frequency_hz: Some(530_000_000),
                multiplex: vec![CmctEntry {
                    mf_id: 1,
                    rs: 1,
                    interleave: 1,
                    ldpc: 0,
                    modulation: 1,
                    scrambler: 0,
                    slots: (0..40).collect(),
                    service_ids: vec![0x0601],
                }],
                services: vec![0x0601],
            },
        }
    }

    /// The video subframe of frame number `k`.
    pub fn video_subframe(k: u64) -> Vec<u8> {
        let start = (k * 22500 / 25) as u32; // 25 units a second
        let mut units = Vec::new();
        for u in 0..2u64 {
            let nal = vec![0x09, 0xF0]; // access unit delimiter
            let mut fill = vec![0x0C]; // filler data with a counter
            fill.extend_from_slice(&(k * 2 + u).to_be_bytes());
            fill.extend(std::iter::repeat_n(0xFF, 40));
            fill.push(0x80);
            let mut b = mux_block(0, &nal);
            b.extend(mux_block(0, &fill));
            units.push(b);
        }
        // the video section
        let mut w = BitW::default();
        w.put((2 + 3 * units.len()) as u32, 12);
        w.put(0, 4);
        for u in &units {
            w.put(u.len() as u32, 16);
            w.put(0, 8);
        }
        let mut sec = w.v;
        let c = crc32(&sec);
        sec.extend_from_slice(&c.to_be_bytes());
        for u in &units {
            sec.extend_from_slice(u);
        }
        // the subframe header: start time, video section, extension with the algorithm (H.264 = 1)
        let mut w = BitW::default();
        w.put(0, 8);
        w.put(0x80 | 0x40 | 0x08, 8);
        w.put(start, 32);
        w.put(sec.len() as u32, 21);
        w.put(1, 3);
        w.put(1, 3);
        w.put(0, 5);
        let mut h = w.v;
        h[0] = h.len() as u8;
        let c = crc32(&h);
        h.extend_from_slice(&c.to_be_bytes());
        h.extend_from_slice(&sec);
        h
    }

    /// The next multiplex frame.
    pub fn next_frame(&mut self) -> Vec<u8> {
        let k = self.n;
        self.n += 1;
        if k.is_multiple_of(2) {
            build_mf(0, [0; 6], &self.control.build())
        } else {
            build_mf(1, [0; 6], &[Self::video_subframe(k / 2)])
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_roundtrip_and_remux() {
        let mut g = MfsGen::new();
        let mut r = MfsToTs::new();
        let mut out = Vec::new();
        for _ in 0..6 {
            let f = g.next_frame();
            assert!(parse_mf_header(&f).is_some());
            assert!(r.feed(&f, &mut out));
        }
        assert!(r.control_seen);
        assert_eq!(r.control, g.control);
        assert_eq!(r.stats[1].frames, 3);
        assert_eq!(r.stats[1].video_aus, 6);
        assert!(out.iter().all(|p| p[0] == 0x47));
        assert!(out.iter().any(|p| p[1] & 0x1F == 0 && p[2] == 0)); // PAT
        // junk is refused without a panic
        let mut j = g.next_frame();
        j[10] ^= 1;
        assert!(!r.feed(&j, &mut out));
        assert!(!r.feed(&[0, 0, 0, 1, 200], &mut out));
        assert!(!r.control.clone().parse(&[1, 2, 3]));
    }

    #[test]
    fn helpers() {
        let a = adts(&[1, 2, 3], 6, 2);
        assert_eq!(a.len(), 10);
        assert_eq!(a[0], 0xFF);
        let rtp: Vec<&[u8]> = vec![&[0x7C, 0x85, 1, 2], &[0x7C, 0x05, 3]];
        assert_eq!(depacketize_h264(&rtp), vec![0, 0, 0, 1, 0x65, 1, 2, 3]);
        let b = mux_block(1, &[9, 9]);
        assert_eq!(mux_payloads(&b, 1), vec![&[9u8, 9][..]]);
        assert!(mux_payloads(&b, 0).is_empty());
    }
}
