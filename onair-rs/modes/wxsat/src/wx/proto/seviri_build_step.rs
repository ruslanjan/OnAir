// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frame formats, sync words, offsets, the GAC scrambler and the instrument layouts (AVHRR GAC, HIRS,
// MSU-MR on HRPT, MSU-GS, MWR, SEVIRI) are taken from SatDump's plugins noaa_metop_support,
// meteor_support, elektro_arktika_support, aws_support and meteosat_support.
// Copyright (c) Aang23 and contributors, GPL-3.0. Written for OnAir; see THIRD_PARTY.md.

use super::*;

pub fn msu_gs_ir_decode(f: &[u8]) -> Option<MsuGsIr> {
    let counter = ((f[8] & 31) as usize) << 8 | f[9] as usize;
    let segment = (f[10] & 63) as usize;
    if !segment.is_multiple_of(2) || segment >= 36 || counter >= MSU_GS_IR_LINES {
        return None;
    }
    let mut w = vec![0u16; 1548];
    let mut pos = 5;
    let mut i = 0;
    while i < 1544 && pos + 5 <= MSU_GS_IR_FRAME {
        w[i..i + 4].copy_from_slice(&words5(&f[pos..pos + 5]));
        i += 4;
        pos += 5;
    }
    let mut seg = vec![0u16; MSU_GS_IR_CHANNELS * 183];
    for ch in 0..MSU_GS_IR_CHANNELS {
        seg[ch * 183..ch * 183 + 183].copy_from_slice(&w[IR_OFF[ch]..IR_OFF[ch] + 183]);
    }
    Some(MsuGsIr {
        counter,
        segment,
        seg,
    })
}

pub fn msu_gs_ir_build(counter: usize, segment: usize) -> Vec<u8> {
    let mut f = vec![0u8; MSU_GS_IR_FRAME];
    f[..8].copy_from_slice(&MSU_SYNC.to_be_bytes());
    f[8] = (counter >> 8 & 31) as u8;
    f[9] = counter as u8;
    f[10] = segment as u8;
    let mut w = vec![0u16; 1548];
    for ch in 0..MSU_GS_IR_CHANNELS {
        for i in 0..183 {
            w[IR_OFF[ch] + i] = test_pixel(ch, segment / 2 * 183 + i, counter);
        }
    }
    let mut pos = 5 + 112 / 4 * 5;
    let mut i = 112;
    while i < 1544 && pos + 5 <= MSU_GS_IR_FRAME {
        put5(&mut f[pos..pos + 5], &w[i..i + 4]);
        i += 4;
        pos += 5;
    }
    f
}

/// The counter and the two pixel rows (6004 each), None when bad.
pub fn msu_gs_vis_decode(f: &[u8]) -> Option<(usize, Vec<u16>, Vec<u16>)> {
    let counter = ((f[8] as usize) << 8 | f[9] as usize) & 0x7FFF;
    if counter >= MSU_GS_VIS_LINES {
        return None;
    }
    let mut w = vec![0u16; 12048];
    let mut pos = 5 * 38;
    let mut i = 0;
    while i < 12044 && pos + 5 <= MSU_GS_VIS_FRAME {
        w[i..i + 4].copy_from_slice(&words5(&f[pos..pos + 5]));
        i += 4;
        pos += 5;
    }
    let a = (0..MSU_GS_VIS_FULL_WIDTH).map(|i| w[i * 2]).collect();
    let b = (0..MSU_GS_VIS_FULL_WIDTH).map(|i| w[i * 2 + 1]).collect();
    Some((counter, a, b))
}

pub fn msu_gs_vis_build(counter: usize) -> Vec<u8> {
    let mut f = vec![0u8; MSU_GS_VIS_FRAME];
    f[..8].copy_from_slice(&MSU_SYNC.to_be_bytes());
    f[8] = (counter >> 8 & 0x7F) as u8;
    f[9] = counter as u8;
    let mut w = vec![0u16; 12048];
    for i in 0..MSU_GS_VIS_FULL_WIDTH {
        w[i * 2] = test_pixel(0, i / 8, counter / 4);
        w[i * 2 + 1] = test_pixel(1, i / 8, counter / 4);
    }
    let mut pos = 5 * 38;
    let mut i = 0;
    while i < 12044 && pos + 5 <= MSU_GS_VIS_FRAME {
        put5(&mut f[pos..pos + 5], &w[i..i + 4]);
        i += 4;
        pos += 5;
    }
    f
}

// ------------------------------------------------------------------ AWS / MSG
pub fn aws_vcdu_from_cadu(coded: &[u8]) -> Option<(usize, Vec<u8>)> {
    let mut v = vec![0u8; AWS_VCDU];
    let e = ccsds::decode_frame(coded, AWS_INTERLEAVE, true, &mut v)?;
    Some((e, v))
}

pub fn aws_encode_cadu(vcdu: &[u8]) -> Vec<u8> {
    ccsds::encode_frame(vcdu, AWS_INTERLEAVE, true)
}

/// The VCDU header and its zone (AWS / MSG: 6-byte primary header, 2-byte M_PDU header).
pub fn aws_vcdu(v: &[u8]) -> (u16, usize, u32, usize, &[u8]) {
    let scid = ((v[0] as u16) << 2 | (v[1] >> 6) as u16) & 0xFF;
    let vcid = (v[1] & 63) as usize;
    let counter = (v[2] as u32) << 16 | (v[3] as u32) << 8 | v[4] as u32;
    let fhp = ((v[6] & 7) as usize) << 8 | v[7] as usize;
    (scid, vcid, counter, fhp, &v[8..])
}

pub fn aws_build_vcdu(vcid: usize, counter: u32, scid: u16, fhp: usize, zone: &[u8]) -> Vec<u8> {
    let mut v = vec![0u8; AWS_VCDU];
    v[0] = 0x40 | (scid >> 2) as u8;
    v[1] = ((scid & 3) << 6) as u8 | (vcid & 63) as u8;
    v[2] = (counter >> 16) as u8;
    v[3] = (counter >> 8) as u8;
    v[4] = counter as u8;
    v[6] = (fhp >> 8) as u8;
    v[7] = fhp as u8;
    let n = zone.len().min(AWS_VCDU - 8);
    v[8..8 + n].copy_from_slice(&zone[..n]);
    v
}

impl MwrDecoder {
    pub fn push(&mut self, p: &Packet) -> Option<Vec<u16>> {
        if p.apid != 100 || p.data.len() < 19 {
            return None;
        }
        let mut done = None;
        let line = |wip: &mut Vec<u8>, lines: &mut usize| {
            if wip.is_empty() {
                return None;
            }
            wip.resize(MWR_LINE_BYTES, 0);
            let mut px = vec![0u16; MWR_CHANNELS * MWR_WIDTH];
            for c in 0..MWR_WIDTH {
                for i in 0..MWR_CHANNELS {
                    let at = 1799 + c * 40 + i * 2;
                    px[i * MWR_WIDTH + c] = (wip[at + 1] as u16) << 8 | wip[at] as u16;
                }
            }
            *lines += 1;
            Some(px)
        };
        if p.seq_flag == 1 {
            done = line(&mut self.wip, &mut self.lines);
            self.wip.clear();
        }
        if p.seq_flag <= 2 {
            self.wip.extend_from_slice(&p.data[17..p.data.len() - 2]);
            if self.wip.len() > 4 * MWR_LINE_BYTES {
                self.wip.clear();
            }
        }
        if p.seq_flag == 2 {
            done = line(&mut self.wip, &mut self.lines).or(done);
            self.wip.clear();
        }
        done
    }
}

/// One MWR scan as space packets (flags 01, 00, 10), into the mux.
pub fn mwr_build_packets(ln: usize, seq: &mut u16, mux: &mut ccsds::PacketMux) {
    let mut scan = vec![0u8; MWR_LINE_BYTES];
    for c in 0..MWR_WIDTH {
        for i in 0..MWR_CHANNELS {
            let v = (test_pixel(i, c * 8, ln) as u32) << 6;
            scan[1799 + c * 40 + i * 2] = v as u8;
            scan[1799 + c * 40 + i * 2 + 1] = (v >> 8) as u8;
        }
    }
    const CHUNK: usize = 1000;
    let n_seg = MWR_LINE_BYTES.div_ceil(CHUNK);
    for k in 0..n_seg {
        let from = k * CHUNK;
        let take = CHUNK.min(MWR_LINE_BYTES - from);
        let flag = if n_seg == 1 {
            3
        } else if k == 0 {
            1
        } else if k == n_seg - 1 {
            2
        } else {
            0
        };
        let mut user = vec![0u8; 17];
        user.extend_from_slice(&scan[from..from + take]);
        user.extend_from_slice(&[0, 0]);
        mux.add(100, flag, *seq, &user);
        *seq = (*seq + 1) & 0x3FFF;
    }
}

pub(super) fn seviri_clock(scid: u16) -> Option<(f64, f64)> {
    match scid {
        322 => Some((18249.0 + 1310.0, 6442.0)),
        323 => Some((18249.0, 34738.0)),
        324 => Some((18249.0 + 731.0, 42207.0)),
        _ => None,
    }
}

pub fn seviri_sat_name(scid: u16) -> &'static str {
    match scid {
        321 => "Meteosat-8 (MSG-1)",
        322 => "Meteosat-9 (MSG-2)",
        323 => "Meteosat-10 (MSG-3)",
        324 => "Meteosat-11 (MSG-4)",
        _ => "",
    }
}

pub fn seviri_channel_swapped(chunk: usize) -> bool {
    matches!(chunk, 3 | 4 | 8 | 9 | 10)
}

pub(super) fn seviri_count(chunk: usize) -> usize {
    if chunk < 11 {
        3 * SEVIRI_NRM_WIDTH
    } else if chunk < 15 {
        2 * SEVIRI_HRV_WIDTH
    } else {
        SEVIRI_HRV_WIDTH
    }
}

/// Note: MSG's spacecraft IDs (321 .. 324) do not fit the 8-bit field of the VCDU; the C++ reads
/// v[0] << 2 | v[1] >> 6 unmasked, which gives 10 bits. The same is done here (see `msg_scid`).
pub fn seviri_decode(scid: u16, p: &Packet) -> Option<SeviriPacket> {
    let (offset, extra) = seviri_clock(scid)?;
    if p.apid != SEVIRI_APID || p.data.len() < 8 + 14377 {
        return None;
    }
    let d = &p.data;
    let days = (d[0] as u32) << 8 | d[1] as u32;
    let ms = u32::from_be_bytes([d[2], d[3], d[4], d[5]]);
    let t = offset * 86400.0 + days as f64 * 18.204444444 * 3600.0 + ms as f64 / 65536.0 + extra;
    let chunk = (p.seq & 15) as usize;
    let pos = t.rem_euclid(900.0);
    let n = seviri_count(chunk);
    let line = if chunk < 11 {
        (pos / (300.0 / 1494.0)) as usize
    } else {
        (pos / (100.0 / 1494.0)) as usize + (chunk - 11) * 2
    };
    let b = &d[8..];
    let mut px = Vec::with_capacity(n);
    let (mut acc, mut have, mut i) = (0u32, 0u32, 0usize);
    while px.len() < n {
        while have < 10 && i < b.len() {
            acc = acc << 8 | b[i] as u32;
            i += 1;
            have += 8;
        }
        if have < 10 {
            return None;
        }
        px.push((acc >> (have - 10) & 1023) as u16);
        have -= 10;
    }
    Some(SeviriPacket { chunk, line, px })
}

/// MSG spacecraft ID as the C++ reads it from a VCDU (10 bits).
pub fn msg_scid(v: &[u8]) -> u16 {
    (v[0] as u16) << 2 | (v[1] >> 6) as u16
}

/// One step (16 packets) for a scan position, into the mux.
pub fn seviri_build_step(scid: u16, line: usize, seq_count: &mut u16, mux: &mut ccsds::PacketMux) {
    let Some((offset, extra)) = seviri_clock(scid) else {
        return;
    };
    let base = (offset * 86400.0 + extra).rem_euclid(900.0);
    let want = (line as f64 + 0.25) * (300.0 / 1494.0);
    let s = (want - base + 900.0 * 4.0).rem_euclid(900.0);
    let ms = (s * 65536.0).round() as u32;
    for chunk in 0..16usize {
        let n = seviri_count(chunk);
        let mut pay = vec![0u8; 8 + 14378];
        pay[2..6].copy_from_slice(&ms.to_be_bytes());
        let (mut acc, mut have, mut w) = (0u64, 0u32, 8usize);
        for i in 0..n {
            let v = if chunk < 11 {
                let k = i / SEVIRI_NRM_WIDTH;
                let x = i % SEVIRI_NRM_WIDTH;
                let c = if seviri_channel_swapped(chunk) {
                    2 - k
                } else {
                    k
                };
                test_pixel(chunk, x, (line + c) % 400) & 1023
            } else {
                let k = i / SEVIRI_HRV_WIDTH;
                let x = i % SEVIRI_HRV_WIDTH;
                test_pixel(11, x, (line * 3 + (chunk - 11) * 2 + k) % 400) & 1023
            };
            acc = acc << 10 | v as u64;
            have += 10;
            while have >= 8 && w < pay.len() {
                pay[w] = (acc >> (have - 8)) as u8;
                w += 1;
                have -= 8;
            }
        }
        if have > 0 && w < pay.len() {
            pay[w] = (acc << (8 - have)) as u8;
        }
        let sc = (*seq_count & !15) | chunk as u16;
        mux.add(SEVIRI_APID, 3, sc & 0x3FFF, &pay);
    }
    *seq_count = (*seq_count + 16) & 0x3FFF;
}
