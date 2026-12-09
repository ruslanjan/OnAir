// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
