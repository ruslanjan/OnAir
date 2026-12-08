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

/// Writes segment mode (mode 1).
pub fn sub_frame_bytes(s: &MuxSubFrame) -> Vec<u8> {
    let (audio, data) = (s.has_audio, s.has_data);
    let ext = s.has_ext && audio;
    let mut a_sec = Vec::new();
    let mut d_sec = Vec::new();
    if audio {
        let mut w = BitWriter::default();
        w.put(s.audio.len() as u64, 8);
        for u in &s.audio {
            w.put(u.data.len() as u64, 16);
            w.put(u.stream as u64, 3);
            w.put(0x1F, 5);
            w.put(u.rel_time as u64, 16);
        }
        a_sec = w.b;
        append_crc32(&mut a_sec);
        for u in &s.audio {
            a_sec.extend_from_slice(&u.data);
        }
    }
    if data {
        let mut w = BitWriter::default();
        w.put(s.data.len() as u64, 8);
        for u in &s.data {
            w.put(u.utype as u64, 8);
            w.put(u.data.len() as u64, 16);
        }
        d_sec = w.b;
        append_crc32(&mut d_sec);
        for u in &s.data {
            d_sec.extend_from_slice(&u.data);
        }
    }
    let mut w = BitWriter::default();
    w.put(0, 8);
    w.put(s.has_start_time as u64, 1);
    w.put(audio as u64, 1);
    w.put(data as u64, 1);
    w.put(ext as u64, 1);
    w.put(1, 1);
    w.put(7, 3);
    if s.has_start_time {
        w.put(s.start_time as u64, 32);
    }
    if audio {
        w.put(a_sec.len() as u64, 21);
        w.put(s.streams.len() as u64, 3);
    }
    if data {
        w.put(d_sec.len() as u64, 21);
        w.put(7, 3);
    }
    if ext {
        for st in &s.streams {
            let rate = st.rate100 >= 0;
            let sr = st.sample_rate_code >= 0;
            let desc = st.language.len() == 3;
            w.put(st.algo as u64, 4);
            w.put(rate as u64, 1);
            w.put(sr as u64, 1);
            w.put(desc as u64, 1);
            w.put(st.channels_code as u64, 3);
            w.put(0x3F, 6);
            if rate {
                w.put(st.rate100 as u64, 14);
                w.put(3, 2);
            }
            if sr {
                w.put(0xF, 4);
                w.put(st.sample_rate_code as u64, 4);
            }
            if desc {
                w.bytes(st.language.as_bytes());
            }
        }
    }
    let mut v = w.b;
    v[0] = v.len() as u8;
    append_crc32(&mut v);
    v.extend_from_slice(&a_sec);
    v.extend_from_slice(&d_sec);
    v
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ServiceFrameHeader {
    pub version: u32,
    pub emergency: u32,
    pub smf_id: u32,
    pub nit_update: u32,
    pub smct_update: u32,
    pub esg_update: u32,
    pub sub_lens: Vec<usize>,
}

/// The service multiplex frame of one logical frame: header, sub-frames, padding with ones up to `capacity` bytes.
pub fn service_frame_bytes(h: &ServiceFrameHeader, subs: &[Vec<u8>], capacity: usize) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.put(0, 8);
    w.put(h.version as u64, 4);
    w.put(h.emergency as u64, 2);
    w.put(3, 2);
    w.put(h.smf_id as u64, 6);
    w.put(0x3F, 6);
    w.put(h.nit_update as u64, 4);
    w.put(h.smct_update as u64, 4);
    w.put(h.esg_update as u64, 4);
    w.put(0xF, 4);
    w.put(subs.len() as u64, 4);
    for s in subs {
        w.put(s.len() as u64, 24);
    }
    if h.emergency == 2 {
        w.put(0xFFFF_FFFF, 32);
    }
    let mut v = w.b;
    v[0] = v.len() as u8;
    append_crc32(&mut v);
    for s in subs {
        v.extend_from_slice(s);
    }
    if v.len() < capacity {
        v.resize(capacity, 0xFF);
    }
    v
}

#[derive(Debug, Clone, Default)]
pub struct ParsedSubFrame {
    pub header_ok: bool,
    pub audio_ok: bool,
    pub data_ok: bool,
    pub len: usize,
    pub sf: MuxSubFrame,
}

#[derive(Debug, Clone, Default)]
pub struct ServiceFrame {
    pub h: ServiceFrameHeader,
    pub subs: Vec<ParsedSubFrame>,
}

/// Block mode (7.3.4): the payloads of the data blocks of one unit, joined.
fn unblock(d: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut at = 0;
    while at + 4 <= d.len() && d[at] == 0x55 {
        let mut r = BitReader::new(&d[at..]);
        r.get(10);
        let ty = r.get(2);
        let len = r.get(12) as usize;
        let hdr = if ty == 2 { 5 } else { 4 };
        if at + hdr + len > d.len() || crc8(&d[at..at + hdr - 1]) != d[at + hdr - 1] {
            break;
        }
        out.extend_from_slice(&d[at + hdr..at + hdr + len]);
        at += hdr + len;
    }
    out
}

fn parse_sub_frame(d: &[u8], out: &mut ParsedSubFrame) {
    if d.len() < 6 {
        return;
    }
    let hl = d[0] as usize;
    if hl < 2 || hl + 4 > d.len() || !crc32_ok(d, hl) {
        return;
    }
    let mut r = BitReader::new(&d[..hl]);
    r.get(8);
    let s = &mut out.sf;
    s.has_start_time = r.flag();
    s.has_audio = r.flag();
    s.has_data = r.flag();
    s.has_ext = r.flag();
    s.mode1 = r.flag();
    r.get(3);
    let (mut a_len, mut d_len, mut n_streams) = (0usize, 0usize, 0usize);
    if s.has_start_time {
        s.start_time = r.get(32) as u32;
    }
    if s.has_audio {
        a_len = r.get(21) as usize;
        n_streams = r.get(3) as usize;
    }
    if s.has_data {
        d_len = r.get(21) as usize;
        r.get(3);
    }
    for _ in 0..n_streams {
        let mut st = AudioStreamDesc::default();
        if s.has_ext {
            st.algo = r.get(4) as u32;
            let (rate, sr, desc) = (r.flag(), r.flag(), r.flag());
            st.channels_code = r.get(3) as u32;
            r.get(6);
            if rate {
                st.rate100 = r.get(14) as i32;
                r.get(2);
            }
            if sr {
                r.get(4);
                st.sample_rate_code = r.get(4) as i32;
            }
            if desc {
                st.language = (0..3).map(|_| r.get(8) as u8 as char).collect();
            }
        }
        s.streams.push(st);
    }
    if !r.ok {
        return;
    }
    out.header_ok = true;
    let mut at = hl + 4;
    if s.has_audio {
        if at + a_len > d.len() || a_len < 5 {
            return;
        }
        let a = &d[at..at + a_len];
        let units = a[0] as usize;
        let hdr = 1 + 5 * units;
        if hdr + 4 <= a_len && crc32_ok(a, hdr) {
            let mut q = BitReader::new(&a[..hdr]);
            q.get(8);
            let mut u = hdr + 4;
            out.audio_ok = true;
            for _ in 0..units {
                let len = q.get(16) as usize;
                let stream = q.get(3) as u32;
                q.get(5);
                let rel_time = q.get(16) as u32;
                if u + len > a_len {
                    out.audio_ok = false;
                    break;
                }
                let raw = &a[u..u + len];
                let data = if s.mode1 { raw.to_vec() } else { unblock(raw) };
                u += len;
                s.audio.push(AudioUnit {
                    stream,
                    rel_time,
                    data,
                });
            }
        }
        at += a_len;
    }
    if s.has_data {
        if at + d_len > d.len() || d_len < 5 {
            return;
        }
        let a = &d[at..at + d_len];
        let units = a[0] as usize;
        let hdr = 1 + 3 * units;
        if hdr + 4 <= d_len && crc32_ok(a, hdr) {
            let mut q = BitReader::new(&a[..hdr]);
            q.get(8);
            let mut u = hdr + 4;
            out.data_ok = true;
            for _ in 0..units {
                let utype = q.get(8) as u32;
                let len = q.get(16) as usize;
                if u + len > d_len {
                    out.data_ok = false;
                    break;
                }
                let raw = &a[u..u + len];
                let data = if s.mode1 { raw.to_vec() } else { unblock(raw) };
                u += len;
                s.data.push(DataUnit { utype, data });
            }
        }
    }
}

/// None: the header CRC failed.
pub fn parse_service_frame(d: &[u8]) -> Option<ServiceFrame> {
    if d.len() < 10 {
        return None;
    }
    let hl = d[0] as usize;
    if hl < 6 || hl + 4 > d.len() || !crc32_ok(d, hl) {
        return None;
    }
    let mut r = BitReader::new(&d[..hl]);
    r.get(8);
    let mut h = ServiceFrameHeader {
        version: r.get(4) as u32,
        emergency: r.get(2) as u32,
        ..Default::default()
    };
    r.get(2);
    h.smf_id = r.get(6) as u32;
    r.get(6);
    h.nit_update = r.get(4) as u32;
    h.smct_update = r.get(4) as u32;
    h.esg_update = r.get(4) as u32;
    r.get(4);
    let count = r.get(4);
    for _ in 0..count {
        h.sub_lens.push(r.get(24) as usize);
    }
    if !r.ok {
        return None;
    }
    let mut out = ServiceFrame {
        h,
        subs: Vec::new(),
    };
    let mut at = hl + 4;
    for &len in &out.h.sub_lens {
        let mut p = ParsedSubFrame {
            len,
            ..Default::default()
        };
        if at + len > d.len() {
            out.subs.push(p);
            break;
        }
        parse_sub_frame(&d[at..at + len], &mut p);
        out.subs.push(p);
        at += len;
    }
    Some(out)
}

// ---------------------------------------------------------------- helpers

/// Table 12.
pub fn data_unit_type_text(t: u32) -> &'static str {
    match t {
        0 => "ESG data",
        1 => "ESG programme notice",
        64 => "emergency broadcast",
        160 => "data broadcast",
        161..=169 => "data broadcast (reserved)",
        255 => "system test",
        _ => "reserved",
    }
}

/// Table 9 (0 unknown).
pub fn sample_rate_hz(code: i32) -> u32 {
    const R: [u32; 16] = [
        0, 0, 16000, 22050, 24000, 32000, 44100, 48000, 96000, 0, 0, 0, 0, 0, 0, 0,
    ];
    if (0..16).contains(&code) {
        R[code as usize]
    } else {
        0
    }
}

/// Table 8.
pub fn channels_text(code: u32) -> &'static str {
    match code {
        1 => "mono",
        2 => "2 channels",
        3 => "5.1",
        _ => "-",
    }
}

/// UTF-8 text if the bytes are printable UTF-8, else None.
pub fn printable_text(d: &[u8]) -> Option<String> {
    let s = std::str::from_utf8(d).ok()?;
    if s.is_empty()
        || s.chars()
            .any(|c| (c.is_control() && !matches!(c, '\n' | '\t' | '\r')) || c == '\u{7F}')
    {
        return None;
    }
    Some(s.to_string())
}

/// A name field: printable ASCII as is, other bytes as \xNN.
pub fn name_text(d: &[u8]) -> String {
    d.iter()
        .map(|&c| {
            if (0x20..0x7F).contains(&c) {
                (c as char).to_string()
            } else {
                format!("\\x{c:02X}")
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_and_frames_round_trip() {
        let smct = Smct {
            seg_count: 1,
            frames: vec![SmctEntry {
                smf_id: 1,
                hier: false,
                high: false,
                tx_mode: 0xF,
                services: vec![0x1001, 0x1002],
            }],
            ..Default::default()
        };
        let nit = Nit {
            seg_count: 1,
            country: "CHN".into(),
            network_id: 0x100,
            freqs: vec![10_610_000],
            name: b"OnAir CDR".to_vec(),
            ..Default::default()
        };
        let cf = control_frame_bytes(&[smct_bytes(&smct), nit_bytes(&nit)]);
        let p = parse_control_frame(&cf).expect("control frame");
        assert_eq!(p.smct, Some(smct));
        assert_eq!(p.nit, Some(nit));
        let sf = MuxSubFrame {
            has_audio: true,
            has_data: true,
            has_ext: true,
            streams: vec![AudioStreamDesc {
                rate100: 640,
                sample_rate_code: 7,
                channels_code: 2,
                ..Default::default()
            }],
            audio: vec![AudioUnit {
                stream: 0,
                rel_time: 5,
                data: vec![1, 2, 3],
            }],
            data: vec![DataUnit {
                utype: 160,
                data: b"hello".to_vec(),
            }],
            ..Default::default()
        };
        let b = sub_frame_bytes(&sf);
        let f = service_frame_bytes(
            &ServiceFrameHeader {
                version: 1,
                smf_id: 1,
                ..Default::default()
            },
            &[b],
            500,
        );
        let p = parse_service_frame(&f).expect("service frame");
        assert!(p.subs[0].header_ok && p.subs[0].audio_ok && p.subs[0].data_ok);
        assert_eq!(p.subs[0].sf, sf);
    }
}
