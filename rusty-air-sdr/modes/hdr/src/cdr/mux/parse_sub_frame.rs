// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
pub(super) fn unblock(d: &[u8]) -> Vec<u8> {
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

pub(super) fn parse_sub_frame(d: &[u8], out: &mut ParsedSubFrame) {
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
