// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CDR multiplex (GY/T 268.2-2013): the control multiplex frame that the service description channel carries (clause 6: the service
//! multiplex configuration table and the network information table) and the service multiplex frame of the service data channel
//! (clause 7: multiplex sub-frames with an audio section and a data section). Writers for the test signal, parsers for the receiver.
//! Reserved and padding bits are ones. Port of `core/src/cdr/cdr_mux.cpp`.

use super::phy::{crc8, crc32};

#[derive(Default)]
struct BitWriter {
    b: Vec<u8>,
    bits: usize,
}

impl BitWriter {
    fn put(&mut self, v: u64, n: usize) {
        for i in (0..n).rev() {
            if self.bits & 7 == 0 {
                self.b.push(0);
            }
            if (v >> i) & 1 != 0
                && let Some(last) = self.b.last_mut()
            {
                *last |= 0x80 >> (self.bits & 7);
            }
            self.bits += 1;
        }
    }
    fn bytes(&mut self, v: &[u8]) {
        for &x in v {
            self.put(x as u64, 8);
        }
    }
}

struct BitReader<'a> {
    d: &'a [u8],
    pos: usize,
    ok: bool,
}

impl<'a> BitReader<'a> {
    fn new(d: &'a [u8]) -> Self {
        BitReader {
            d,
            pos: 0,
            ok: true,
        }
    }
    fn get(&mut self, n: usize) -> u64 {
        let mut v = 0u64;
        for _ in 0..n {
            if self.pos >= self.d.len() * 8 {
                self.ok = false;
                return 0;
            }
            v = (v << 1) | ((self.d[self.pos >> 3] >> (7 - (self.pos & 7))) & 1) as u64;
            self.pos += 1;
        }
        v
    }
    fn flag(&mut self) -> bool {
        self.get(1) != 0
    }
}

fn append_crc32(v: &mut Vec<u8>) {
    let c = crc32(v);
    v.extend_from_slice(&c.to_be_bytes());
}

/// n bytes of data followed by their CRC.
fn crc32_ok(d: &[u8], n: usize) -> bool {
    d.len() >= n + 4 && crc32(&d[..n]).to_be_bytes() == d[n..n + 4]
}

fn set_len16(v: &mut [u8], at: usize, len: usize) {
    v[at] = (len >> 8) as u8;
    v[at + 1] = len as u8;
}

// ---------------------------------------------------------------- clause 6

pub const TABLE_SMCT: u8 = 0x01;
pub const TABLE_NIT: u8 = 0x02;

#[derive(Debug, Clone, PartialEq)]
pub struct SmctEntry {
    pub smf_id: u32,
    pub hier: bool,
    pub high: bool,
    pub tx_mode: u32,
    pub services: Vec<u16>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Smct {
    pub seg_no: u32,
    pub seg_count: u32,
    pub update: u32,
    pub frames: Vec<SmctEntry>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct NitNeighbour {
    pub id: u64,
    pub freqs: Vec<u32>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Nit {
    pub seg_no: u32,
    pub seg_count: u32,
    pub update: u32,
    pub country: String,
    pub network_id: u64,
    pub freqs: Vec<u32>,
    pub name: Vec<u8>,
    pub neighbours: Vec<NitNeighbour>,
}

pub fn smct_bytes(t: &Smct) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.put(TABLE_SMCT as u64, 8);
    w.put(0, 16);
    w.put(t.seg_no as u64, 4);
    w.put(t.seg_count as u64, 4);
    w.put(t.update as u64, 4);
    w.put(0x3F, 6);
    w.put(t.frames.len() as u64, 6);
    for f in &t.frames {
        w.put(f.smf_id as u64, 6);
        w.put(f.hier as u64, 1);
        w.put(f.high as u64, 1);
        w.put(f.tx_mode as u64, 4);
        w.put(f.services.len() as u64, 4);
        for &s in &f.services {
            w.put(s as u64, 16);
        }
        w.put(0xFFFF, 16);
    }
    let mut v = w.b;
    let n = v.len();
    set_len16(&mut v, 1, n);
    append_crc32(&mut v);
    v
}

pub fn nit_bytes(t: &Nit) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.put(TABLE_NIT as u64, 8);
    w.put(0, 16);
    w.put(t.seg_no as u64, 4);
    w.put(t.seg_count as u64, 4);
    w.put(t.update as u64, 4);
    w.put(0xF, 4);
    if t.seg_no == 0 {
        let c = t.country.as_bytes();
        for i in 0..3 {
            w.put(c.get(i).copied().unwrap_or(b' ') as u64, 8);
        }
        w.put(t.network_id & 0xF_FFFF_FFFF, 36);
        w.put(t.freqs.len() as u64, 12);
        for &f in &t.freqs {
            w.put(f as u64, 32);
        }
        w.put(t.name.len() as u64, 8);
        w.bytes(&t.name);
    }
    w.put(t.neighbours.len() as u64, 6);
    w.put(3, 2);
    for n in &t.neighbours {
        w.put(n.id & 0xF_FFFF_FFFF, 36);
        w.put(n.freqs.len() as u64, 4);
        for &f in &n.freqs {
            w.put(f as u64, 32);
        }
        w.put(0xFFFF, 16);
    }
    let mut v = w.b;
    let n = v.len();
    set_len16(&mut v, 1, n);
    append_crc32(&mut v);
    v
}

/// Header (lengths, CRC-8) followed by the tables.
pub fn control_frame_bytes(tables: &[Vec<u8>]) -> Vec<u8> {
    let mut w = BitWriter::default();
    let hdr = 2 + 2 * tables.len();
    w.put(hdr as u64, 10);
    w.put(tables.len() as u64, 6);
    for t in tables {
        w.put(t.len() as u64, 16);
    }
    let mut v = w.b;
    let c = crc8(&v);
    v.push(c);
    for t in tables {
        v.extend_from_slice(t);
    }
    v
}

#[derive(Debug, Clone, Default)]
pub struct ControlFrame {
    pub header_ok: bool,
    pub table_lens: Vec<usize>,
    pub tables_ok: u32,
    pub tables_bad: u32,
    pub smct: Option<Smct>,
    pub nit: Option<Nit>,
    pub other_tables: Vec<u8>,
}

pub fn parse_smct(d: &[u8]) -> Option<Smct> {
    if d.len() < 10 || d[0] != TABLE_SMCT {
        return None;
    }
    let len = (d[1] as usize) << 8 | d[2] as usize;
    if len < 6 || len + 4 > d.len() || !crc32_ok(d, len) {
        return None;
    }
    let mut r = BitReader::new(&d[..len]);
    r.get(24);
    let mut out = Smct {
        seg_no: r.get(4) as u32,
        seg_count: r.get(4) as u32,
        update: r.get(4) as u32,
        frames: Vec::new(),
    };
    r.get(6);
    let m1 = r.get(6);
    for _ in 0..m1 {
        if !r.ok {
            break;
        }
        let mut e = SmctEntry {
            smf_id: r.get(6) as u32,
            hier: r.flag(),
            high: r.flag(),
            tx_mode: r.get(4) as u32,
            services: Vec::new(),
        };
        let m2 = r.get(4);
        for _ in 0..m2 {
            e.services.push(r.get(16) as u16);
        }
        r.get(16);
        if r.ok {
            out.frames.push(e);
        }
    }
    r.ok.then_some(out)
}

pub fn parse_nit(d: &[u8]) -> Option<Nit> {
    if d.len() < 9 || d[0] != TABLE_NIT {
        return None;
    }
    let len = (d[1] as usize) << 8 | d[2] as usize;
    if len < 5 || len + 4 > d.len() || !crc32_ok(d, len) {
        return None;
    }
    let mut r = BitReader::new(&d[..len]);
    r.get(24);
    let mut out = Nit {
        seg_no: r.get(4) as u32,
        seg_count: r.get(4) as u32,
        update: r.get(4) as u32,
        ..Default::default()
    };
    r.get(4);
    if out.seg_no == 0 {
        out.country = (0..3).map(|_| r.get(8) as u8 as char).collect();
        out.network_id = r.get(36);
        let n1 = r.get(12);
        for _ in 0..n1 {
            if !r.ok {
                break;
            }
            out.freqs.push(r.get(32) as u32);
        }
        let n2 = r.get(8);
        for _ in 0..n2 {
            if !r.ok {
                break;
            }
            out.name.push(r.get(8) as u8);
        }
    }
    let n3 = r.get(6);
    r.get(2);
    for _ in 0..n3 {
        if !r.ok {
            break;
        }
        let mut nb = NitNeighbour {
            id: r.get(36),
            freqs: Vec::new(),
        };
        let n4 = r.get(4);
        for _ in 0..n4 {
            nb.freqs.push(r.get(32) as u32);
        }
        r.get(16);
        if r.ok {
            out.neighbours.push(nb);
        }
    }
    r.ok.then_some(out)
}

/// None: the header CRC failed.
pub fn parse_control_frame(d: &[u8]) -> Option<ControlFrame> {
    if d.len() < 3 {
        return None;
    }
    let mut r = BitReader::new(d);
    let hdr = r.get(10) as usize;
    let count = r.get(6) as usize;
    if hdr != 2 + 2 * count || hdr + 1 > d.len() || crc8(&d[..hdr]) != d[hdr] {
        return None;
    }
    let mut out = ControlFrame {
        header_ok: true,
        ..Default::default()
    };
    for _ in 0..count {
        out.table_lens.push(r.get(16) as usize);
    }
    let mut at = hdr + 1;
    for &len in &out.table_lens {
        if at + len > d.len() || len < 1 {
            out.tables_bad += 1;
            break;
        }
        let t = &d[at..at + len];
        match t[0] {
            TABLE_SMCT => match parse_smct(t) {
                Some(s) => {
                    out.smct = Some(s);
                    out.tables_ok += 1;
                }
                None => out.tables_bad += 1,
            },
            TABLE_NIT => match parse_nit(t) {
                Some(s) => {
                    out.nit = Some(s);
                    out.tables_ok += 1;
                }
                None => out.tables_bad += 1,
            },
            x => {
                if out.other_tables.len() < 16 {
                    out.other_tables.push(x)
                }
            }
        }
        at += len;
    }
    Some(out)
}

// ---------------------------------------------------------------- clause 7

#[derive(Debug, Clone, PartialEq)]
pub struct AudioStreamDesc {
    pub algo: u32,
    pub rate100: i32,
    pub sample_rate_code: i32,
    pub channels_code: u32,
    pub language: String,
}

impl Default for AudioStreamDesc {
    fn default() -> Self {
        AudioStreamDesc {
            algo: 0,
            rate100: -1,
            sample_rate_code: -1,
            channels_code: 0,
            language: String::new(),
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct AudioUnit {
    pub stream: u32,
    pub rel_time: u32,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct DataUnit {
    pub utype: u32,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MuxSubFrame {
    pub has_start_time: bool,
    pub start_time: u32,
    pub mode1: bool,
    pub has_audio: bool,
    pub has_data: bool,
    pub has_ext: bool,
    pub streams: Vec<AudioStreamDesc>,
    pub audio: Vec<AudioUnit>,
    pub data: Vec<DataUnit>,
}

impl Default for MuxSubFrame {
    fn default() -> Self {
        MuxSubFrame {
            has_start_time: true,
            start_time: 0,
            mode1: true,
            has_audio: false,
            has_data: false,
            has_ext: false,
            streams: Vec::new(),
            audio: Vec::new(),
            data: Vec::new(),
        }
    }
}

mod parse_sub_frame;

pub use parse_sub_frame::*;

#[cfg(test)]
mod tests;
