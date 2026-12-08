// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The MP4 fragments ROUTE delivers (init segments and media segments, one stream per component) turned into one
//! MPEG-2 transport stream for the TV front end: PAT, PMT and SDT, MPEG audio as it is, AAC with ADTS headers,
//! H.264 and HEVC from length-prefixed to Annex B with their parameter sets before key frames. The components keep
//! their common timeline. The C++ app does this with libavformat (`core/src/atsc3/atsc3_remux.cpp`); this is a small
//! native demuxer and muxer instead, and also writes the fragments of the generator.

use crate::util::{be16, be32, put32};
use onair_mode_tvcore::ts::{TS_PACKET, finish_section, pes_packets, section_packets};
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

/// The first track of an init segment (ftyp + moov).
pub fn parse_init(d: &[u8]) -> Option<TrackInfo> {
    let moov = find_box(d, b"moov")?;
    let trak = find_box(moov, b"trak")?;
    let tkhd = find_box(trak, b"tkhd")?;
    let track_id = if *tkhd.first()? == 1 {
        be32(tkhd.get(..24)?, 20)
    } else {
        be32(tkhd.get(..16)?, 12)
    };
    let mdhd = find_path(trak, &[b"mdia", b"mdhd"])?;
    let (timescale, lang) = if *mdhd.first()? == 1 {
        (be32(mdhd.get(..24)?, 20), be16(mdhd.get(..34)?, 32))
    } else {
        (be32(mdhd.get(..16)?, 12), be16(mdhd.get(..22)?, 20))
    };
    let lang: String = (0..3)
        .map(|i| (((lang >> (10 - 5 * i)) & 31) as u8 + 0x60) as char)
        .collect();
    let stsd = find_path(trak, &[b"mdia", b"minf", b"stbl", b"stsd"])?;
    let entry = boxes(stsd.get(8..)?).into_iter().next()?;
    let e = &stsd[8..][entry.1..entry.2];
    let fourcc = String::from_utf8_lossy(&entry.0).into_owned();
    let mut t = TrackInfo {
        track_id,
        timescale: timescale.max(1),
        codec: Codec::Other,
        fourcc: fourcc.clone(),
        asc: Vec::new(),
        param_sets: Vec::new(),
        nal_len: 4,
        default_duration: 0,
        default_size: 0,
        default_flags: 0,
        lang: if lang == "und" || !lang.chars().all(|c| c.is_ascii_lowercase()) {
            String::new()
        } else {
            lang
        },
    };
    match &entry.0 {
        b"mp4a" => {
            if let Some((oti, dsi)) = e
                .get(28..)
                .and_then(|s| find_box(s, b"esds"))
                .and_then(parse_esds)
            {
                t.codec = match oti {
                    0x40 | 0x66 | 0x67 | 0x68 => Codec::Aac,
                    0x69 | 0x6B => Codec::MpegAudio,
                    _ => Codec::Other,
                };
                t.asc = dsi;
                if t.codec == Codec::Aac && t.asc.len() < 2 {
                    t.codec = Codec::Other;
                }
            }
        }
        b"avc1" | b"avc3" => {
            if let Some((l, ps)) = e
                .get(78..)
                .and_then(|s| find_box(s, b"avcC"))
                .and_then(parse_avcc)
            {
                (t.codec, t.nal_len, t.param_sets) = (Codec::Avc, l, ps);
            }
        }
        b"hvc1" | b"hev1" => {
            if let Some((l, ps)) = e
                .get(78..)
                .and_then(|s| find_box(s, b"hvcC"))
                .and_then(parse_hvcc)
            {
                (t.codec, t.nal_len, t.param_sets) = (Codec::Hevc, l, ps);
            }
        }
        _ => {}
    }
    if let Some(mvex) = find_box(moov, b"mvex") {
        for b in boxes(mvex) {
            let tr = &mvex[b.1..b.2];
            if &b.0 == b"trex" && tr.len() >= 24 && be32(tr, 4) == track_id {
                t.default_duration = be32(tr, 12);
                t.default_size = be32(tr, 16);
                t.default_flags = be32(tr, 20);
            }
        }
    }
    Some(t)
}

#[derive(Clone, Debug, PartialEq)]
pub struct Sample {
    /// decode time in timescale units
    pub dts: u64,
    pub cto: i64,
    pub sync: bool,
    pub data: Vec<u8>,
}

/// The samples of a media segment (moof + mdat) of `t`.
pub fn parse_media(d: &[u8], t: &TrackInfo) -> Vec<Sample> {
    let mut out = Vec::new();
    let top = boxes(d);
    for (i, b) in top.iter().enumerate() {
        if &b.0 != b"moof" {
            continue;
        }
        let moof_start = b.1 - 8;
        let moof = &d[b.1..b.2];
        let mdat_end = top[i + 1..]
            .iter()
            .find(|x| &x.0 == b"mdat")
            .map(|x| x.2)
            .unwrap_or(d.len());
        for tb in boxes(moof) {
            if &tb.0 != b"traf" {
                continue;
            }
            let traf = &moof[tb.1..tb.2];
            let Some(tfhd) = find_box(traf, b"tfhd") else {
                continue;
            };
            if tfhd.len() < 8 {
                continue;
            }
            let fl = be32(tfhd, 0) & 0xFFFFFF;
            if be32(tfhd, 4) != t.track_id {
                continue;
            }
            let mut pos = 8;
            let mut base = moof_start as u64;
            let mut rd = |n: usize| -> Option<u64> {
                let v = tfhd
                    .get(pos..pos + n)?
                    .iter()
                    .fold(0u64, |a, &x| (a << 8) | x as u64);
                pos += n;
                Some(v)
            };
            if fl & 1 != 0 {
                let Some(v) = rd(8) else { continue };
                base = v;
            }
            if fl & 2 != 0 {
                rd(4);
            }
            let dd = if fl & 8 != 0 {
                rd(4).unwrap_or(0) as u32
            } else {
                t.default_duration
            };
            let ds = if fl & 0x10 != 0 {
                rd(4).unwrap_or(0) as u32
            } else {
                t.default_size
            };
            let df = if fl & 0x20 != 0 {
                rd(4).unwrap_or(0) as u32
            } else {
                t.default_flags
            };
            let mut dts = match find_box(traf, b"tfdt") {
                Some(f) if f.len() >= 12 && f[0] == 1 => {
                    ((be32(f, 4) as u64) << 32) | be32(f, 8) as u64
                }
                Some(f) if f.len() >= 8 => be32(f, 4) as u64,
                _ => 0,
            };
            let mut next_off: Option<u64> = None;
            for rb in boxes(traf) {
                if &rb.0 != b"trun" {
                    continue;
                }
                let tr = &traf[rb.1..rb.2];
                if tr.len() < 8 {
                    continue;
                }
                let version = tr[0];
                let tf = be32(tr, 0) & 0xFFFFFF;
                let count = be32(tr, 4) as usize;
                let mut p = 8;
                let mut off = next_off.unwrap_or(base);
                if tf & 1 != 0 {
                    let Some(v) = tr.get(p..p + 4) else { break };
                    off = (base as i64 + be32(v, 0) as i32 as i64).max(0) as u64;
                    p += 4;
                }
                let mut first_flags = None;
                if tf & 4 != 0 {
                    let Some(v) = tr.get(p..p + 4) else { break };
                    first_flags = Some(be32(v, 0));
                    p += 4;
                }
                let per = [0x100, 0x200, 0x400, 0x800]
                    .iter()
                    .filter(|&&f| tf & f != 0)
                    .count()
                    * 4;
                if count > (tr.len().saturating_sub(p)) / per.max(1) || count > 100_000 {
                    break;
                }
                for k in 0..count {
                    let mut f = |bit: u32, def: u32| {
                        if tf & bit != 0 {
                            let v = be32(tr, p);
                            p += 4;
                            v
                        } else {
                            def
                        }
                    };
                    let dur = f(0x100, dd);
                    let size = f(0x200, ds) as u64;
                    let flags = f(
                        0x400,
                        if k == 0 {
                            first_flags.unwrap_or(df)
                        } else {
                            df
                        },
                    );
                    let cto = f(0x800, 0);
                    let cto = if version == 0 {
                        cto as i64
                    } else {
                        cto as i32 as i64
                    };
                    if off + size > mdat_end as u64 {
                        return out;
                    }
                    out.push(Sample {
                        dts,
                        cto,
                        sync: flags & 0x10000 == 0,
                        data: d[off as usize..(off + size) as usize].to_vec(),
                    });
                    off += size;
                    dts += dur as u64;
                }
                next_off = Some(off);
            }
        }
    }
    out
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

impl Remux {
    pub fn new(program: u16, name: &str, provider: &str) -> Self {
        Self {
            program,
            name: name.into(),
            provider: provider.into(),
            streams: BTreeMap::new(),
            t0: None,
            cc_pat: 0,
            cc_pmt: 0,
            cc_sdt: 0,
            version: 0,
            out: Vec::new(),
            dropped_codecs: BTreeSet::new(),
            samples: 0,
            since_psi: 0,
        }
    }

    pub fn stream_count(&self) -> usize {
        self.streams
            .values()
            .filter(|s| s.info.codec != Codec::Other)
            .count()
    }

    fn stream_type(c: Codec) -> u8 {
        match c {
            Codec::MpegAudio => 0x03,
            Codec::Aac => 0x0F,
            Codec::Avc => 0x1B,
            Codec::Hevc => 0x24,
            Codec::Other => 0,
        }
    }

    fn pcr_pid(&self) -> u16 {
        let v = self
            .streams
            .values()
            .filter(|s| s.info.codec != Codec::Other);
        v.clone()
            .find(|s| matches!(s.info.codec, Codec::Avc | Codec::Hevc))
            .or_else(|| v.clone().next())
            .map(|s| s.pid)
            .unwrap_or(0x1FFF)
    }

    fn psi(&mut self) {
        let ts_id = self.program;
        let mut s = vec![
            0x00,
            0xB0,
            0,
            (ts_id >> 8) as u8,
            ts_id as u8,
            0xC1 | (self.version << 1),
            0,
            0,
        ];
        s.extend_from_slice(&[
            (self.program >> 8) as u8,
            self.program as u8,
            0xE0 | (PMT_PID >> 8) as u8,
            PMT_PID as u8,
        ]);
        section_packets(0, &finish_section(s), &mut self.cc_pat, &mut self.out);
        let pcr = self.pcr_pid();
        let mut s = vec![
            0x02,
            0xB0,
            0,
            (self.program >> 8) as u8,
            self.program as u8,
            0xC1 | (self.version << 1),
            0,
            0,
            0xE0 | (pcr >> 8) as u8,
            pcr as u8,
            0xF0,
            0,
        ];
        let mut video = false;
        for st in self.streams.values() {
            let ty = Self::stream_type(st.info.codec);
            if ty == 0 {
                continue;
            }
            video |= matches!(st.info.codec, Codec::Avc | Codec::Hevc);
            let mut desc = Vec::new();
            if st.info.lang.len() == 3 {
                desc.extend_from_slice(&[0x0A, 4]);
                desc.extend_from_slice(st.info.lang.as_bytes());
                desc.push(0);
            }
            s.extend_from_slice(&[
                ty,
                0xE0 | (st.pid >> 8) as u8,
                st.pid as u8,
                0xF0,
                desc.len() as u8,
            ]);
            s.extend(desc);
        }
        section_packets(PMT_PID, &finish_section(s), &mut self.cc_pmt, &mut self.out);
        let mut s = vec![
            0x42,
            0xF0,
            0,
            (ts_id >> 8) as u8,
            ts_id as u8,
            0xC1 | (self.version << 1),
            0,
            0,
            0,
            0,
            0xFF,
        ];
        let p = &self.provider.as_bytes()[..self.provider.len().min(60)];
        let n = &self.name.as_bytes()[..self.name.len().min(60)];
        let mut d = vec![
            0x48,
            (3 + p.len() + n.len()) as u8,
            if video { 1 } else { 2 },
            p.len() as u8,
        ];
        d.extend_from_slice(p);
        d.push(n.len() as u8);
        d.extend_from_slice(n);
        s.extend_from_slice(&[
            (self.program >> 8) as u8,
            self.program as u8,
            0xFC,
            0x80,
            d.len() as u8,
        ]);
        s.extend(d);
        section_packets(0x11, &finish_section(s), &mut self.cc_sdt, &mut self.out);
    }

    /// An init or media segment of component `comp` (any order; init segments may repeat).
    pub fn push(&mut self, comp: u32, data: &[u8]) {
        if find_box(data, b"moov").is_some() {
            let Some(info) = parse_init(data) else { return };
            if info.codec == Codec::Other {
                self.dropped_codecs.insert(info.fourcc.clone());
            }
            let changed = self
                .streams
                .get(&comp)
                .is_none_or(|s| s.info.codec != info.codec);
            if changed && self.streams.len() < 16 {
                let pid = self
                    .streams
                    .get(&comp)
                    .map(|s| s.pid)
                    .unwrap_or(FIRST_ES_PID + self.streams.len() as u16);
                self.streams.insert(comp, Stream { info, pid, cc: 0 });
                self.version = (self.version + 1) & 31;
                self.psi();
                self.since_psi = 0;
            } else if let Some(s) = self.streams.get_mut(&comp) {
                s.info = info;
            }
        }
        if find_box(data, b"moof").is_none() {
            return;
        }
        let pcr_pid = self.pcr_pid();
        let Some(st) = self.streams.get(&comp) else {
            return;
        };
        if st.info.codec == Codec::Other {
            return;
        }
        let samples = parse_media(data, &st.info);
        if samples.is_empty() {
            return;
        }
        self.since_psi += 1;
        if self.since_psi >= 2 {
            self.since_psi = 0;
            self.psi();
        }
        let Some(st) = self.streams.get_mut(&comp) else {
            return;
        };
        let ts = st.info.timescale as f64;
        let t0 = *self.t0.get_or_insert(samples[0].dts as f64 / ts - 1.0);
        for s in samples {
            let dts = s.dts as f64 / ts - t0;
            let pts = dts + s.cto as f64 / ts;
            let (sid, payload, video) = match st.info.codec {
                Codec::MpegAudio => (0xC0, s.data, false),
                Codec::Aac => {
                    let mut v = adts(&st.info.asc, s.data.len()).to_vec();
                    v.extend_from_slice(&s.data);
                    (0xC0, v, false)
                }
                Codec::Avc | Codec::Hevc => {
                    let mut v = Vec::with_capacity(s.data.len() + 64);
                    if st.info.codec == Codec::Avc {
                        v.extend_from_slice(&[0, 0, 0, 1, 0x09, 0xF0]);
                    } else {
                        v.extend_from_slice(&[0, 0, 0, 1, 0x46, 0x01, 0x50]);
                    }
                    if s.sync {
                        v.extend_from_slice(&st.info.param_sets);
                    }
                    let nl = st.info.nal_len;
                    let mut p = 0;
                    while p + nl <= s.data.len() {
                        let l = s.data[p..p + nl]
                            .iter()
                            .fold(0usize, |a, &x| (a << 8) | x as usize);
                        p += nl;
                        if l > s.data.len() - p {
                            break;
                        }
                        annexb(&mut v, &s.data[p..p + l]);
                        p += l;
                    }
                    (0xE0, v, true)
                }
                Codec::Other => continue,
            };
            let pes = pes_ptsdts(sid, pts, dts, &payload, video);
            let pcr = (st.pid == pcr_pid).then(|| ts_time(dts - 0.2));
            pes_packets(st.pid, &pes, &mut st.cc, pcr, &mut self.out);
            self.samples += 1;
        }
    }

    pub fn take(&mut self) -> Vec<[u8; TS_PACKET]> {
        std::mem::take(&mut self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use onair_mode_tvcore::ts::{PesAssembler, parse_pes_header};

    #[test]
    fn mp4_round_trip_and_ts() {
        let init = mp4_audio_init(1, 48000, "eng");
        let t = parse_init(&init).unwrap();
        assert_eq!(
            (t.track_id, t.timescale, t.codec, t.lang.as_str()),
            (1, 48000, Codec::MpegAudio, "eng")
        );
        let frames: Vec<(u32, Vec<u8>)> = (0..5).map(|i| (1152, vec![i as u8; 384])).collect();
        let seg = mp4_media_segment(1, 1, 1152 * 100, &frames);
        let s = parse_media(&seg, &t);
        assert_eq!(s.len(), 5);
        assert_eq!(s[3].data, frames[3].1);
        assert_eq!(s[3].dts, 1152 * 103);
        let mut r = Remux::new(5004, "TEST", "OnAir");
        r.push(7, &init);
        r.push(7, &seg);
        let pk = r.take();
        let mut a = PesAssembler::new(FIRST_ES_PID, 1 << 20);
        let mut got = Vec::new();
        for p in &pk {
            a.push(p, |pes| got.push(pes.to_vec()));
        }
        a.flush(|pes| got.push(pes.to_vec()));
        assert_eq!(got.len(), 5);
        let h = parse_pes_header(&got[1]).unwrap();
        assert_eq!(&got[1][h.payload..], &frames[1].1[..]);
        assert!((h.pts.unwrap() - (1.0 + 1152.0 / 48000.0)).abs() < 1e-4);
    }

    #[test]
    fn garbage_does_not_panic() {
        let mut r = Remux::new(1, "", "");
        let mut s = 9u32;
        let init = mp4_audio_init(1, 48000, "eng");
        r.push(1, &init);
        for i in 0..2000 {
            let mut v: Vec<u8> = (0..(i % 300))
                .map(|_| {
                    s = s.wrapping_mul(1103515245).wrapping_add(12345);
                    (s >> 16) as u8
                })
                .collect();
            if v.len() > 8 {
                let n = v.len() as u32;
                v[0..4].copy_from_slice(&n.to_be_bytes());
                v[4..8].copy_from_slice(if i % 2 == 0 { b"moof" } else { b"moov" });
            }
            r.push(1, &v);
            let mut x = init.clone();
            let k = (s as usize) % x.len();
            x[k] ^= 0x55;
            r.push(2, &x);
        }
    }
}
