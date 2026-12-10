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

/// The most samples one `trun` may list (a resource limit: a real segment has far fewer).
const MAX_RUN_SAMPLES: usize = 100_000;

/// The bytes `start .. start + size` of the file when they are inside the payload of one of the `mdat` boxes.
/// The sums are checked: an offset from the stream can be any 64-bit number, and one that wraps or does not fit
/// the address size of this computer is refused, as is a range that starts before or ends after the payload.
fn sample_bytes<'a>(
    d: &'a [u8],
    mdats: &[(usize, usize)],
    start: u64,
    size: u64,
) -> Option<&'a [u8]> {
    let end = start.checked_add(size)?;
    let (start, end) = (usize::try_from(start).ok()?, usize::try_from(end).ok()?);
    mdats
        .iter()
        .any(|&(lo, hi)| start >= lo && end <= hi)
        .then(|| d.get(start..end))?
}

/// The samples of a media segment (moof + mdat) of `t`.
///
/// The properties of a sample (duration, size, flags) come from the `trun` row when the row has the field, else from
/// `tfhd`, else from the `trex` of the init segment (ISO/IEC 14496-12, 8.8.8). A `trun` with no field for each
/// sample is valid: all its samples take the defaults. A run that is damaged is left out; a sample that is not
/// inside an `mdat` of the segment ends the segment (the samples before it are kept).
pub fn parse_media(d: &[u8], t: &TrackInfo) -> Vec<Sample> {
    let mut out = Vec::new();
    let top = boxes(d);
    for (i, b) in top.iter().enumerate() {
        if &b.0 != b"moof" {
            continue;
        }
        // the header of the moof is 8 bytes, or 16 with a 64-bit size
        let hdr = if b.1 >= 16 && be32(d, b.1 - 16) == 1 && &d[b.1 - 12..b.1 - 8] == b"moof" {
            16
        } else {
            8
        };
        let moof_start = b.1 - hdr;
        let moof = &d[b.1..b.2];
        // the media of this fragment: the mdat boxes up to the next moof
        let mdats: Vec<(usize, usize)> = top[i + 1..]
            .iter()
            .take_while(|x| &x.0 != b"moof")
            .filter(|x| &x.0 == b"mdat")
            .map(|x| (x.1, x.2))
            .collect();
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
            let mut pos = 8usize;
            let mut base = moof_start as u64;
            let mut rd = |n: usize| -> Option<u64> {
                let v = tfhd
                    .get(pos..pos.checked_add(n)?)?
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
            // a default that tfhd says it has but that is cut off: the track fragment is damaged
            let mut default = |bit: u32, of_trex: u32| -> Option<u32> {
                if fl & bit != 0 {
                    rd(4).map(|v| v as u32)
                } else {
                    Some(of_trex)
                }
            };
            let (Some(dd), Some(ds), Some(df)) = (
                default(8, t.default_duration),
                default(0x10, t.default_size),
                default(0x20, t.default_flags),
            ) else {
                continue;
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
                    // signed, from the base; a place before the start of the file or past 2^64 is not a place
                    let Some(o) = base.checked_add_signed(be32(v, 0) as i32 as i64) else {
                        break;
                    };
                    off = o;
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
                // The rows must be in the box. With no field for each sample (per == 0) there are no rows to
                // check: every sample takes the defaults, and only the limit on the count applies.
                if count > MAX_RUN_SAMPLES || (per > 0 && count > (tr.len() - p) / per) {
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
                    let Some(data) = sample_bytes(d, &mdats, off, size) else {
                        return out;
                    };
                    // a sample of no bytes has nothing to play: only its time counts
                    if !data.is_empty() {
                        out.push(Sample {
                            dts,
                            cto,
                            sync: flags & 0x10000 == 0,
                            data: data.to_vec(),
                        });
                    }
                    off += size; // no overflow: off + size is at most the length of the file
                    dts = dts.wrapping_add(dur as u64);
                }
                next_off = Some(off);
            }
        }
    }
    out
}
