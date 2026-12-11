// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The MP4 fragments ROUTE delivers (init segments and media segments, one stream per component) turned into one
//! MPEG-2 transport stream for the TV front end: PAT, PMT and SDT, MPEG audio as it is, AAC with ADTS headers,
//! H.264 and HEVC from length-prefixed to Annex B with their parameter sets before key frames. The components keep
//! their common timeline. The C++ app does this with libavformat (`core/src/atsc3/atsc3_remux.cpp`); this is a small
//! native demuxer and muxer instead, and also writes the fragments of the generator.
use crate::util::{be16, be32, put32};
use rusty_air_sdr_mode_tvcore::ts::{TS_PACKET, finish_section, pes_packets, section_packets};
use std::collections::{BTreeMap, BTreeSet};

// ---- boxes

/// The boxes of `d`: (type, payload range start, end).
fn boxes(d: &[u8]) -> Vec<([u8; 4], usize, usize)> {
    let mut out = Vec::new();
    let mut pos = 0usize;
    while pos + 8 <= d.len() && out.len() < 4096 {
        let mut size = be32(d, pos) as u64;
        let ty = [d[pos + 4], d[pos + 5], d[pos + 6], d[pos + 7]];
        let mut hdr = 8;
        if size == 1 {
            if pos + 16 > d.len() {
                break;
            }
            size = ((be32(d, pos + 8) as u64) << 32) | be32(d, pos + 12) as u64;
            hdr = 16;
        } else if size == 0 {
            size = (d.len() - pos) as u64;
        }
        if size < hdr as u64 || pos as u64 + size > d.len() as u64 {
            break;
        }
        out.push((ty, pos + hdr, pos + size as usize));
        pos += size as usize;
    }
    out
}

fn find_box<'a>(d: &'a [u8], ty: &[u8; 4]) -> Option<&'a [u8]> {
    boxes(d)
        .into_iter()
        .find(|b| &b.0 == ty)
        .map(|b| &d[b.1..b.2])
}

fn find_path<'a>(d: &'a [u8], path: &[&[u8; 4]]) -> Option<&'a [u8]> {
    let mut cur = d;
    for p in path {
        cur = find_box(cur, p)?;
    }
    Some(cur)
}

fn mk_box(ty: &[u8; 4], body: &[u8]) -> Vec<u8> {
    let mut v = Vec::with_capacity(body.len() + 8);
    put32(&mut v, (body.len() + 8) as u32);
    v.extend_from_slice(ty);
    v.extend_from_slice(body);
    v
}

fn full_box(ty: &[u8; 4], version: u8, flags: u32, body: &[u8]) -> Vec<u8> {
    let mut b = vec![
        version,
        (flags >> 16) as u8,
        (flags >> 8) as u8,
        flags as u8,
    ];
    b.extend_from_slice(body);
    mk_box(ty, &b)
}

// ---- tracks

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Codec {
    MpegAudio,
    Aac,
    Avc,
    Hevc,
    Other,
}

#[derive(Clone, Debug)]
pub struct TrackInfo {
    pub track_id: u32,
    pub timescale: u32,
    pub codec: Codec,
    pub fourcc: String,
    /// AAC AudioSpecificConfig
    pub asc: Vec<u8>,
    /// Annex B parameter sets (SPS, PPS, VPS)
    pub param_sets: Vec<u8>,
    pub nal_len: usize,
    pub default_duration: u32,
    pub default_size: u32,
    pub default_flags: u32,
    pub lang: String,
}

/// The length of an MPEG-4 descriptor at `pos`: (header bytes, length).
fn desc_len(d: &[u8], mut pos: usize) -> Option<(usize, usize)> {
    let start = pos;
    let mut len = 0usize;
    for _ in 0..4 {
        let b = *d.get(pos)?;
        pos += 1;
        len = (len << 7) | (b & 0x7F) as usize;
        if b & 0x80 == 0 {
            break;
        }
    }
    Some((pos - start, len))
}

/// esds: object type indication and decoder specific info.
fn parse_esds(e: &[u8]) -> Option<(u8, Vec<u8>)> {
    let mut pos = 4;
    if *e.get(pos)? != 3 {
        return None;
    }
    let (h, _) = desc_len(e, pos + 1)?;
    pos += 1 + h;
    let flags = *e.get(pos + 2)?;
    pos += 3;
    if flags & 0x80 != 0 {
        pos += 2;
    }
    if flags & 0x40 != 0 {
        pos += 1 + *e.get(pos)? as usize;
    }
    if flags & 0x20 != 0 {
        pos += 2;
    }
    if *e.get(pos)? != 4 {
        return None;
    }
    let (h, l4) = desc_len(e, pos + 1)?;
    pos += 1 + h;
    let end4 = pos + l4;
    let oti = *e.get(pos)?;
    pos += 13;
    let mut dsi = Vec::new();
    if pos + 1 < end4.min(e.len()) && e[pos] == 5 {
        let (h, l5) = desc_len(e, pos + 1)?;
        let s = pos + 1 + h;
        dsi = e.get(s..s + l5)?.to_vec();
    }
    Some((oti, dsi))
}

fn annexb(out: &mut Vec<u8>, nal: &[u8]) {
    out.extend_from_slice(&[0, 0, 0, 1]);
    out.extend_from_slice(nal);
}

fn parse_avcc(c: &[u8]) -> Option<(usize, Vec<u8>)> {
    let nal_len = (*c.get(4)? & 3) as usize + 1;
    let mut ps = Vec::new();
    let mut pos = 5;
    for k in 0..2 {
        let mut n = *c.get(pos)? as usize;
        if k == 0 {
            n &= 0x1F;
        }
        pos += 1;
        for _ in 0..n {
            let l = be16(c.get(pos..pos + 2)?, 0) as usize;
            annexb(&mut ps, c.get(pos + 2..pos + 2 + l)?);
            pos += 2 + l;
        }
    }
    Some((nal_len, ps))
}

fn parse_hvcc(c: &[u8]) -> Option<(usize, Vec<u8>)> {
    let nal_len = (*c.get(21)? & 3) as usize + 1;
    let arrays = *c.get(22)? as usize;
    let mut pos = 23;
    let mut ps = Vec::new();
    for _ in 0..arrays {
        let n = be16(c.get(pos + 1..pos + 3)?, 0) as usize;
        pos += 3;
        for _ in 0..n {
            let l = be16(c.get(pos..pos + 2)?, 0) as usize;
            annexb(&mut ps, c.get(pos + 2..pos + 2 + l)?);
            pos += 2 + l;
        }
    }
    Some((nal_len, ps))
}

#[derive(Clone, Debug, PartialEq)]
pub struct Sample {
    /// decode time in timescale units
    pub dts: u64,
    pub cto: i64,
    pub sync: bool,
    pub data: Vec<u8>,
}

// ---- fragment writer (the generator)

/// An init segment of one audio track (MPEG audio, object type 0x6B).
pub fn mp4_audio_init(track_id: u32, timescale: u32, lang: &str) -> Vec<u8> {
    let mut ftyp = b"iso6".to_vec();
    put32(&mut ftyp, 0);
    ftyp.extend_from_slice(b"iso6dashmsix");
    let unity = [0x0001_0000u32, 0, 0, 0, 0x0001_0000, 0, 0, 0, 0x4000_0000];
    let mut mvhd = [0u8; 100];
    mvhd[12..16].copy_from_slice(&1000u32.to_be_bytes());
    mvhd[20..24].copy_from_slice(&0x0001_0000u32.to_be_bytes());
    mvhd[24] = 1;
    for (i, v) in unity.iter().enumerate() {
        mvhd[36 + 4 * i..40 + 4 * i].copy_from_slice(&v.to_be_bytes());
    }
    mvhd[96..100].copy_from_slice(&(track_id + 1).to_be_bytes());
    let mut tkhd = [0u8; 84];
    tkhd[12..16].copy_from_slice(&track_id.to_be_bytes());
    tkhd[36] = 1;
    for (i, v) in unity.iter().enumerate() {
        tkhd[40 + 4 * i..44 + 4 * i].copy_from_slice(&v.to_be_bytes());
    }
    let mut mdhd = [0u8; 24];
    mdhd[12..16].copy_from_slice(&timescale.to_be_bytes());
    let l = lang.as_bytes();
    let code = if l.len() == 3 {
        l.iter().fold(0u16, |a, &c| {
            (a << 5) | ((c.wrapping_sub(0x60)) & 31) as u16
        })
    } else {
        0x55C4
    };
    mdhd[20..22].copy_from_slice(&code.to_be_bytes());
    let mut hdlr = vec![0u8; 4];
    hdlr.extend_from_slice(b"soun");
    hdlr.extend_from_slice(&[0; 12]);
    hdlr.extend_from_slice(b"audio\0");
    // esds: ES descriptor, decoder config (MPEG-1 audio), SL config
    let dc = [0x6B, 0x15, 0, 0, 0, 0, 0x03, 0xE8, 0, 0, 0x03, 0xE8, 0];
    let mut es = vec![0, 1, 0, 4, dc.len() as u8];
    es.extend_from_slice(&dc);
    es.extend_from_slice(&[6, 1, 2]);
    let mut esd = vec![3, es.len() as u8];
    esd.extend(es);
    let esds = full_box(b"esds", 0, 0, &esd);
    let mut mp4a = vec![0u8; 28];
    mp4a[7] = 1;
    mp4a[17] = 2;
    mp4a[19] = 16;
    mp4a[24..28].copy_from_slice(&((timescale.min(65535)) << 16).to_be_bytes());
    mp4a.extend(esds);
    let mut stsd_b = vec![0, 0, 0, 1];
    stsd_b.extend(mk_box(b"mp4a", &mp4a));
    let mut stbl = full_box(b"stsd", 0, 0, &stsd_b);
    stbl.extend(full_box(b"stts", 0, 0, &[0; 4]));
    stbl.extend(full_box(b"stsc", 0, 0, &[0; 4]));
    stbl.extend(full_box(b"stsz", 0, 0, &[0; 8]));
    stbl.extend(full_box(b"stco", 0, 0, &[0; 4]));
    let mut dref_b = vec![0, 0, 0, 1];
    dref_b.extend(full_box(b"url ", 0, 1, &[]));
    let mut minf = full_box(b"smhd", 0, 0, &[0; 4]);
    minf.extend(mk_box(b"dinf", &full_box(b"dref", 0, 0, &dref_b)));
    minf.extend(mk_box(b"stbl", &stbl));
    let mut mdia = full_box(b"mdhd", 0, 0, &mdhd[4..]);
    mdia.extend(full_box(b"hdlr", 0, 0, &hdlr[4..]));
    mdia.extend(mk_box(b"minf", &minf));
    let mut trak = full_box(b"tkhd", 0, 3, &tkhd[4..]);
    trak.extend(mk_box(b"mdia", &mdia));
    let mut trex = Vec::new();
    for v in [track_id, 1, 0, 0, 0] {
        put32(&mut trex, v);
    }
    let mut moov = full_box(b"mvhd", 0, 0, &mvhd[4..]);
    moov.extend(mk_box(b"trak", &trak));
    moov.extend(mk_box(b"mvex", &full_box(b"trex", 0, 0, &trex)));
    let mut out = mk_box(b"ftyp", &ftyp);
    out.extend(mk_box(b"moov", &moov));
    out
}

/// A media segment (moof + mdat) of samples (duration, data) from decode time `base`.
pub fn mp4_media_segment(
    track_id: u32,
    seq: u32,
    base: u64,
    samples: &[(u32, Vec<u8>)],
) -> Vec<u8> {
    let mut tfhd = Vec::new();
    put32(&mut tfhd, track_id);
    let mut tfdt = Vec::new();
    put32(&mut tfdt, (base >> 32) as u32);
    put32(&mut tfdt, base as u32);
    let build = |data_offset: u32| {
        let mut trun = Vec::new();
        put32(&mut trun, samples.len() as u32);
        put32(&mut trun, data_offset);
        for (d, s) in samples {
            put32(&mut trun, *d);
            put32(&mut trun, s.len() as u32);
        }
        let mut traf = full_box(b"tfhd", 0, 0x02_0000, &tfhd);
        traf.extend(full_box(b"tfdt", 1, 0, &tfdt));
        traf.extend(full_box(b"trun", 0, 0x301, &trun));
        let mut mfhd = Vec::new();
        put32(&mut mfhd, seq);
        let mut moof = full_box(b"mfhd", 0, 0, &mfhd);
        moof.extend(mk_box(b"traf", &traf));
        mk_box(b"moof", &moof)
    };
    let moof_len = build(0).len();
    let mut out = build(moof_len as u32 + 8);
    let body: Vec<u8> = samples.iter().flat_map(|s| s.1.iter().copied()).collect();
    out.extend(mk_box(b"mdat", &body));
    out
}

// ---- transport stream

const PMT_PID: u16 = 0x100;
const FIRST_ES_PID: u16 = 0x101;

struct Stream {
    info: TrackInfo,
    pid: u16,
    cc: u8,
}

/// The remuxer of one service.
pub struct Remux {
    pub program: u16,
    pub name: String,
    pub provider: String,
    streams: BTreeMap<u32, Stream>,
    t0: Option<f64>,
    cc_pat: u8,
    cc_pmt: u8,
    cc_sdt: u8,
    version: u8,
    out: Vec<[u8; TS_PACKET]>,
    pub dropped_codecs: BTreeSet<String>,
    pub samples: u64,
    since_psi: u32,
}

fn adts(asc: &[u8], len: usize) -> [u8; 7] {
    let aot = (asc[0] >> 3).clamp(1, 4) - 1;
    let sfi = ((asc[0] & 7) << 1) | (asc[1] >> 7);
    let ch = (asc[1] >> 3) & 15;
    let fl = len + 7;
    [
        0xFF,
        0xF1,
        (aot << 6) | (sfi << 2) | (ch >> 2),
        ((ch & 3) << 6) | ((fl >> 11) as u8 & 3),
        (fl >> 3) as u8,
        ((fl as u8 & 7) << 5) | 0x1F,
        0xFC,
    ]
}

fn ts_time(t: f64) -> u64 {
    (t.max(0.0) * 90000.0).round() as u64 & ((1 << 33) - 1)
}

fn pes_ptsdts(stream_id: u8, pts: f64, dts: f64, data: &[u8], len0: bool) -> Vec<u8> {
    let stamp = |v: &mut Vec<u8>, pfx: u8, t: u64| {
        v.extend_from_slice(&[
            (pfx << 4) | ((t >> 29) as u8 & 0x0E) | 1,
            (t >> 22) as u8,
            ((t >> 14) as u8 & 0xFE) | 1,
            (t >> 7) as u8,
            ((t << 1) as u8 & 0xFE) | 1,
        ]);
    };
    let (p, d) = (ts_time(pts), ts_time(dts));
    let mut v = vec![0, 0, 1, stream_id, 0, 0, 0x80];
    if p != d {
        v.extend_from_slice(&[0xC0, 10]);
        stamp(&mut v, 3, p);
        stamp(&mut v, 1, d);
    } else {
        v.extend_from_slice(&[0x80, 5]);
        stamp(&mut v, 2, p);
    }
    v.extend_from_slice(data);
    let l = v.len() - 6;
    if !len0 && l <= 0xFFFF {
        v[4] = (l >> 8) as u8;
        v[5] = l as u8;
    }
    v
}

mod parse_media;
mod remux_part;
pub use parse_media::*;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod trun_tests;
