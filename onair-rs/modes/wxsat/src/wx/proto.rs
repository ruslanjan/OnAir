// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Layers above the demodulator of the wxsat links, both directions (port of core/src/wxsat/wxsat_proto.cpp
//! and the NOAA frame of core/src/hrpt/hrpt_proto.cpp).
//!
//! Frame formats, sync words, offsets, the GAC scrambler and the instrument layouts (AVHRR GAC, HIRS,
//! MSU-MR on HRPT, MSU-GS, MWR, SEVIRI) are taken from SatDump's plugins noaa_metop_support,
//! meteor_support, elektro_arktika_support, aws_support and meteosat_support.
//! Copyright (c) Aang23 and contributors, GPL-3.0. Written for OnAir; see THIRD_PARTY.md.

use crate::apt::test_pixel;
use crate::ccsds::{self, Packet};
use std::sync::LazyLock;

pub const HRPT_WIDTH: usize = 2048;
pub const HRPT_CHANNELS: usize = 5;
pub const NOAA_WORDS: usize = 11090;
pub const NOAA_IMAGE_WORD: usize = 750;
pub const NOAA_SYNC: [u16; 6] = [0x284, 0x16F, 0x35C, 0x19D, 0x20F, 0x095];
pub const LINE_MS: f64 = 1000.0 / 6.0;

pub const GAC_BITS: usize = 33270;
pub const GAC_BYTES: usize = 4159;
pub const GAC_WORDS: usize = 3327;
pub const GAC_IMAGE_WORD: usize = 1182;
pub const GAC_WIDTH: usize = 409;
pub const GAC_SYNC: u64 = 0xA116_FD71;
pub const DSB_BYTES: usize = 104;
pub const DSB_SYNC: u64 = 0xEDE2;
pub const CADU: usize = 1024;
pub const MSU_SYNC: u64 = 0x0218_a7a3_92dd_9abf;
pub const MSU_MR_FRAME: usize = 11850;
pub const MSU_MR_WIDTH: usize = 1572;
pub const MSU_MR_CHANNELS: usize = 6;
pub const MSU_GS_IR_FRAME: usize = 1820;
pub const MSU_GS_VIS_FRAME: usize = 15210;
pub const MSU_GS_IR_WIDTH: usize = 183 * 18;
pub const MSU_GS_IR_CHANNELS: usize = 7;
pub const MSU_GS_IR_LINES: usize = 3400;
pub const MSU_GS_VIS_FULL_WIDTH: usize = 6004;
pub const MSU_GS_VIS_LINES: usize = 17200;
pub const MSU_GS_VIS_DECIM: usize = 4;
pub const MSU_GS_VIS_WIDTH: usize = MSU_GS_VIS_FULL_WIDTH / MSU_GS_VIS_DECIM;
pub const AWS_CADU: usize = 1279;
pub const AWS_CODED: usize = 1275;
pub const AWS_VCDU: usize = 1115;
pub const AWS_INTERLEAVE: usize = 5;
pub const MWR_WIDTH: usize = 145;
pub const MWR_CHANNELS: usize = 19;
pub const MWR_LINE_BYTES: usize = 7599;
pub const AWS_SCID: u16 = 0x0C2;
pub const HIRS_WIDTH: usize = 56;
pub const HIRS_CHANNELS: usize = 20;
pub const METEOR_PAYLOAD: usize = 948;
pub const RDAS_PAYLOAD: usize = 1000;

// ------------------------------------------------------------------ bits
/// 10-bit words, MSB first.
pub fn unpack10(input: &[u8], n: usize) -> Vec<u16> {
    let mut w = vec![0u16; n];
    let mut bit = 0usize;
    for v in w.iter_mut() {
        let mut x = 0u16;
        for _ in 0..10 {
            let b = input
                .get(bit >> 3)
                .map(|&b| (b >> (7 - (bit & 7))) & 1)
                .unwrap_or(0);
            x = x << 1 | b as u16;
            bit += 1;
        }
        *v = x;
    }
    w
}

pub fn pack10(w: &[u16], out: &mut [u8]) {
    let mut bit = 0usize;
    for &v in w {
        for b in (0..10).rev() {
            if v >> b & 1 != 0 && bit >> 3 < out.len() {
                out[bit >> 3] |= 0x80 >> (bit & 7);
            }
            bit += 1;
        }
    }
}

fn words5(p: &[u8]) -> [u16; 4] {
    [
        (p[0] as u16) << 2 | (p[1] >> 6) as u16,
        ((p[1] & 63) as u16) << 4 | (p[2] >> 4) as u16,
        ((p[2] & 15) as u16) << 6 | (p[3] >> 2) as u16,
        ((p[3] & 3) as u16) << 8 | p[4] as u16,
    ]
}

fn put5(p: &mut [u8], v: &[u16]) {
    p[0] = (v[0] >> 2) as u8;
    p[1] = ((v[0] & 3) << 6 | v[1] >> 4) as u8;
    p[2] = ((v[1] & 15) << 4 | v[2] >> 6) as u8;
    p[3] = ((v[2] & 63) << 2 | v[3] >> 8) as u8;
    p[4] = v[3] as u8;
}

// ------------------------------------------------------------------ NOAA HRPT frames
pub fn noaa_sync60() -> u64 {
    NOAA_SYNC.iter().fold(0u64, |v, &w| v << 10 | w as u64)
}

pub struct NoaaLine {
    pub day: u32,
    pub ms: u32,
    pub px: Vec<u16>,
}

/// None when more than 12 of the 60 sync bits are wrong.
pub fn decode_noaa_frame(w: &[u16]) -> Option<NoaaLine> {
    if w.len() < NOAA_WORDS {
        return None;
    }
    let err: u32 = (0..6)
        .map(|i| ((w[i] ^ NOAA_SYNC[i]) & 0x3FF).count_ones())
        .sum();
    if err > 12 {
        return None;
    }
    let mut px = vec![0u16; HRPT_CHANNELS * HRPT_WIDTH];
    for x in 0..HRPT_WIDTH {
        for c in 0..HRPT_CHANNELS {
            px[c * HRPT_WIDTH + x] = w[NOAA_IMAGE_WORD + x * HRPT_CHANNELS + c] & 0x3FF;
        }
    }
    Some(NoaaLine {
        day: (w[8] >> 1 & 0x1FF) as u32,
        ms: ((w[9] & 0x7F) as u32) << 20 | ((w[10] & 0x3FF) as u32) << 10 | (w[11] & 0x3FF) as u32,
        px,
    })
}

pub fn encode_noaa_frame(l: &NoaaLine) -> Vec<u16> {
    let mut w = vec![0u16; NOAA_WORDS];
    w[..6].copy_from_slice(&NOAA_SYNC);
    w[8] = ((l.day & 0x1FF) << 1) as u16;
    w[9] = (l.ms >> 20 & 0x7F) as u16;
    w[10] = (l.ms >> 10 & 0x3FF) as u16;
    w[11] = (l.ms & 0x3FF) as u16;
    for x in 0..HRPT_WIDTH {
        for c in 0..HRPT_CHANNELS {
            w[NOAA_IMAGE_WORD + x * HRPT_CHANNELS + c] = l.px[c * HRPT_WIDTH + x] & 0x3FF;
        }
    }
    w
}

pub fn noaa_scid(w: &[u16]) -> u32 {
    ((w[6] & 0x078) >> 3 & 15) as u32
}

pub fn noaa_sat_name(id: u32) -> &'static str {
    match id {
        7 => "NOAA-15",
        13 => "NOAA-18",
        15 => "NOAA-19",
        _ => "",
    }
}

/// The TIP blocks of a NOAA minor frame: HRPT only on frames whose number is 1; GAC blocks 1-5 of every frame.
pub fn noaa_tip_blocks(w: &[u16], gac: bool) -> Vec<[u8; DSB_BYTES]> {
    if !gac && (w[6] >> 7) & 3 != 1 {
        return Vec::new();
    }
    (0..5)
        .map(|i| {
            let mut f = [0u8; DSB_BYTES];
            for (j, b) in f.iter_mut().enumerate() {
                *b = (w[104 * (i + 1) + j - 1] >> 2) as u8;
            }
            f
        })
        .collect()
}

// ------------------------------------------------------------------ GAC
static GAC_PN: LazyLock<Vec<u8>> = LazyLock::new(|| {
    let mut s = vec![0u8; 1023];
    s[..11].copy_from_slice(&[0, 0, 0, 0, 0, 1, 1, 1, 0, 1, 0]);
    for n in 11..1022 {
        s[n] = s[n - 1] ^ s[n - 5] ^ s[n - 6] ^ s[n - 8] ^ s[n - 11];
    }
    s
});

/// Scramble / descramble a whole GAC frame from bit 60 on.
pub fn gac_scramble(f: &mut [u8]) {
    for b in 60..(GAC_BYTES * 8).min(f.len() * 8) {
        if GAC_PN[(b - 60) % 1023] != 0 {
            f[b >> 3] ^= 0x80 >> (b & 7);
        }
    }
}

pub fn gac_decode_line(w: &[u16]) -> Vec<u16> {
    let mut px = vec![0u16; HRPT_CHANNELS * GAC_WIDTH];
    for c in 0..HRPT_CHANNELS {
        for x in 0..GAC_WIDTH {
            px[c * GAC_WIDTH + x] = w[GAC_IMAGE_WORD + c + x * HRPT_CHANNELS];
        }
    }
    px
}

pub fn gac_build_frame(line: usize, scid: u32) -> Vec<u8> {
    let mut w = vec![0u16; GAC_WORDS];
    w[..6].copy_from_slice(&[0x284, 0x16F, 0x35C, 0x19D, 0x20F, 0x095]);
    w[6] = ((scid & 15) << 3 | 1 << 7) as u16;
    for c in 0..HRPT_CHANNELS {
        for x in 0..GAC_WIDTH {
            w[GAC_IMAGE_WORD + c + x * HRPT_CHANNELS] = test_pixel(c, x, line);
        }
    }
    for i in 0..5 {
        let minor = (line * 5 + i) % 320;
        let el = (line * 5 + i) % HIRS_WIDTH;
        let h: Vec<u16> = (0..HIRS_CHANNELS)
            .map(|k| 0x1000 | test_pixel(k, el, line))
            .collect();
        let tip = encode_hirs_tip(scid, minor, el, &h);
        for (j, &t) in tip.iter().enumerate() {
            w[104 * (i + 1) + j - 1] = (t as u16) << 2;
        }
    }
    let mut out = vec![0u8; GAC_BYTES];
    pack10(&w, &mut out);
    gac_scramble(&mut out);
    out
}

// ------------------------------------------------------------------ TIP / HIRS
const HIRS_POS: [usize; 36] = [
    16, 17, 22, 23, 26, 27, 30, 31, 34, 35, 38, 39, 42, 43, 54, 55, 58, 59, 62, 63, 66, 67, 70, 71,
    74, 75, 78, 79, 82, 83, 84, 85, 88, 89, 92, 93,
];
const HIRS_CH: [usize; 20] = [
    0, 16, 1, 2, 12, 3, 17, 10, 18, 6, 7, 19, 9, 13, 5, 4, 14, 11, 15, 8,
];

/// TIP minor frames -> HIRS lines.
#[derive(Clone, Debug)]
pub struct HirsDecoder {
    pub line: usize,
    aux: u32,
    have_any: bool,
    cur: Vec<u16>,
}

impl Default for HirsDecoder {
    fn default() -> Self {
        HirsDecoder {
            line: 0,
            aux: 0,
            have_any: false,
            cur: vec![0; HIRS_CHANNELS * HIRS_WIDTH],
        }
    }
}

impl HirsDecoder {
    /// A finished line (channel major) and its number.
    pub fn push(&mut self, b: &[u8; DSB_BYTES]) -> Option<(usize, Vec<u16>)> {
        let mut d = [0u8; 36];
        for i in 0..36 {
            d[i] = b[HIRS_POS[i]];
        }
        let el = ((d[2] % 32) as usize) << 1 | (d[3] >> 7) as usize;
        let enc = d[0];
        if el < HIRS_WIDTH && d[35] & 2 != 0 {
            self.aux += 1;
            let mut tmp = [0u8; 33];
            for i in 0..33 {
                tmp[i] = d[3 + i] << 2 | if i + 1 < 33 { d[3 + i + 1] >> 6 } else { 0 };
            }
            let mut bit = 0usize;
            for &ch in HIRS_CH.iter() {
                let mut v: i32 = 0;
                for _ in 0..13 {
                    v = v << 1 | ((tmp[bit >> 3] >> (7 - (bit & 7))) & 1) as i32;
                    bit += 1;
                }
                if enc < 57 || enc == 68 || enc == 156 || enc == 59 || enc == 99 {
                    v = if (v >> 12) == 1 {
                        (v & 0xFFF) + 4096
                    } else {
                        4096 - (v & 0xFFF)
                    };
                }
                self.cur[ch * HIRS_WIDTH + (55 - el)] = v.clamp(0, 65535) as u16;
            }
            self.have_any = true;
        }
        let next = ((b[22] % 32) as usize) << 1 | (b[23] >> 7) as usize;
        if self.have_any && (next == 55 || (enc == 0 && self.aux > 10)) {
            let out = std::mem::replace(&mut self.cur, vec![0; HIRS_CHANNELS * HIRS_WIDTH]);
            let l = self.line;
            self.line += 1;
            self.aux = 0;
            self.have_any = false;
            return Some((l, out));
        }
        None
    }
}

pub fn encode_hirs_tip(scid: u32, minor: usize, el: usize, words: &[u16]) -> [u8; DSB_BYTES] {
    let mut t = [0x55u8; DSB_BYTES];
    t[0] = 0xED;
    t[1] = 0xE2;
    t[2] = (scid & 15) as u8;
    t[4] = (minor >> 8 & 1) as u8;
    t[5] = minor as u8;
    let mut d = [0u8; 36];
    d[0] = 10;
    d[2] = (el >> 1) as u8;
    d[3] = ((el & 1) << 7) as u8;
    let mut tmp = [0u8; 33];
    let mut bit = 0usize;
    for w in words.iter().take(20) {
        for k in (0..13).rev() {
            if w >> k & 1 != 0 {
                tmp[bit >> 3] |= 0x80 >> (bit & 7);
            }
            bit += 1;
        }
    }
    for i in 0..33 {
        d[3 + i] |= tmp[i] >> 2;
        if i + 1 < 33 {
            d[3 + i + 1] |= tmp[i] << 6;
        }
    }
    d[35] |= 2;
    for i in 0..36 {
        t[HIRS_POS[i]] = d[i];
    }
    t[22] = (d[2] & 0xE0) | (el >> 1) as u8;
    t[23] = (d[3] & 0x7F) | ((el & 1) << 7) as u8;
    t
}

// ------------------------------------------------------------------ Meteor HRPT
const MET_OFF: [usize; 4] = [22, 278, 534, 790];
const MET_LEN: [usize; 4] = [238, 238, 238, 234];

pub fn meteor_payload(c: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(METEOR_PAYLOAD);
    for s in 0..4 {
        out.extend_from_slice(&c[MET_OFF[s]..MET_OFF[s] + MET_LEN[s]]);
    }
    out
}

pub fn meteor_build_cadu(pl: &[u8], counter: u32) -> Vec<u8> {
    let mut c = vec![0x55u8; CADU];
    c[..4].copy_from_slice(&ccsds::ASM.to_be_bytes());
    c[4] = (counter >> 16) as u8;
    c[5] = (counter >> 8) as u8;
    c[6] = counter as u8;
    let mut p = 0;
    for s in 0..4 {
        c[MET_OFF[s]..MET_OFF[s] + MET_LEN[s]].copy_from_slice(&pl[p..p + MET_LEN[s]]);
        p += MET_LEN[s];
    }
    c
}

pub fn msu_mr_decode_frame(b: &[u8]) -> Vec<u16> {
    let mut px = vec![0u16; MSU_MR_CHANNELS * MSU_MR_WIDTH];
    for ch in 0..MSU_MR_CHANNELS {
        for l in 0..393 {
            let at = 50 + l * 30 + ch * 5;
            let w = words5(&b[at..at + 5]);
            px[ch * MSU_MR_WIDTH + l * 4..ch * MSU_MR_WIDTH + l * 4 + 4].copy_from_slice(&w);
        }
    }
    px
}

pub fn msu_mr_build_frame(line: usize) -> Vec<u8> {
    let mut f = vec![0u8; MSU_MR_FRAME];
    f[..8].copy_from_slice(&MSU_SYNC.to_be_bytes());
    f[8] = (10 + line / 3600) as u8;
    f[9] = (line / 60 % 60) as u8;
    f[10] = (line % 60) as u8;
    for ch in 0..MSU_MR_CHANNELS {
        for l in 0..393 {
            let v: Vec<u16> = (0..4).map(|i| test_pixel(ch, l * 4 + i, line)).collect();
            let at = 50 + l * 30 + ch * 5;
            put5(&mut f[at..at + 5], &v);
        }
    }
    f
}

// ------------------------------------------------------------------ RDAS
pub fn rdas_vcid(c: &[u8]) -> usize {
    let a = (c[5] >> 1 & 7) as usize;
    let b = (c[11] >> 1 & 7) as usize;
    for v in [2, 3, 4, 5] {
        if a == v || b == v {
            return v;
        }
    }
    a
}

pub fn rdas_build_cadu(vcid: usize, counter: u32, pl: &[u8]) -> Vec<u8> {
    let mut c = vec![0u8; CADU];
    c[..4].copy_from_slice(&ccsds::ASM.to_be_bytes());
    c[4] = 0x40;
    c[5] = (vcid << 1) as u8;
    c[6] = (counter >> 16) as u8;
    c[7] = (counter >> 8) as u8;
    c[8] = counter as u8;
    c[11] = (vcid << 1) as u8;
    c[24..24 + RDAS_PAYLOAD].copy_from_slice(&pl[..RDAS_PAYLOAD]);
    ccsds::pn_xor(&mut c[4..]);
    c
}

const IR_OFF: [usize; 7] = [113, 305, 497, 689, 881, 1073, 1265];

pub struct MsuGsIr {
    pub counter: usize,
    pub segment: usize,
    pub seg: Vec<u16>,
}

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

/// MWR: packets of APID 100 into scans (19 x 145, channel major, 16 bit).
#[derive(Clone, Debug, Default)]
pub struct MwrDecoder {
    wip: Vec<u8>,
    pub lines: usize,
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

// ------------------------------------------------------------------ SEVIRI (MSG raw)
pub const SEVIRI_APID: u16 = 2046;
pub const SEVIRI_PKT: usize = 14378 + 8;
pub const SEVIRI_NRM_WIDTH: usize = 3834;
pub const SEVIRI_HRV_WIDTH: usize = 5751;
pub const SEVIRI_NRM_CHANNELS: usize = 11;
pub const SEVIRI_NRM_LINES: usize = 4482;
pub const SEVIRI_HRV_LINES: usize = 13500;
pub const SEVIRI_NRM_OUT_W: usize = SEVIRI_NRM_WIDTH / 2;
pub const SEVIRI_HRV_OUT_W: usize = SEVIRI_HRV_WIDTH / 3;
pub const SEVIRI_NRM_OUT_H: usize = SEVIRI_NRM_LINES / 2;
pub const SEVIRI_HRV_OUT_H: usize = SEVIRI_HRV_LINES / 3;

fn seviri_clock(scid: u16) -> Option<(f64, f64)> {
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

pub struct SeviriPacket {
    pub chunk: usize,
    pub line: usize,
    pub px: Vec<u16>,
}

fn seviri_count(chunk: usize) -> usize {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn noaa_frame_round_trip() {
        let px: Vec<u16> = (0..HRPT_CHANNELS * HRPT_WIDTH)
            .map(|i| (i % 1024) as u16)
            .collect();
        let l = NoaaLine {
            day: 100,
            ms: 36_000_000,
            px: px.clone(),
        };
        let w = encode_noaa_frame(&l);
        let mut b = vec![0u8; NOAA_WORDS * 10 / 8 + 1];
        pack10(&w, &mut b);
        let w2 = unpack10(&b, NOAA_WORDS);
        let d = decode_noaa_frame(&w2).unwrap();
        assert_eq!((d.day, d.ms), (100, 36_000_000));
        assert_eq!(d.px, px);
    }

    #[test]
    fn gac_and_hirs() {
        let mut f = gac_build_frame(3, 15);
        gac_scramble(&mut f);
        let w = unpack10(&f, GAC_WORDS);
        assert_eq!(noaa_scid(&w), 15);
        let px = gac_decode_line(&w);
        assert_eq!(px[GAC_WIDTH + 7], test_pixel(1, 7, 3));
        let mut h = HirsDecoder::default();
        let mut got = None;
        for el in 0..HIRS_WIDTH {
            let words: Vec<u16> = (0..20).map(|k| 0x1000 | test_pixel(k, el, 0)).collect();
            if let Some(l) = h.push(&encode_hirs_tip(15, el, el, &words)) {
                got = Some(l);
            }
        }
        let (_, l) = got.unwrap();
        assert_eq!(l[HIRS_WIDTH + 55 - 9], 4096 + test_pixel(2, 9, 0));
    }

    #[test]
    fn msu_frames() {
        let f = msu_mr_build_frame(5);
        let px = msu_mr_decode_frame(&f);
        assert_eq!(px[3 * MSU_MR_WIDTH + 100], test_pixel(3, 100, 5));
        let f = msu_gs_ir_build(77, 4);
        let o = msu_gs_ir_decode(&f).unwrap();
        assert_eq!((o.counter, o.segment), (77, 4));
        assert_eq!(o.seg[2 * 183 + 10], test_pixel(2, 2 * 183 + 10, 77));
        let f = msu_gs_vis_build(40);
        let (c, a, _) = msu_gs_vis_decode(&f).unwrap();
        assert_eq!(c, 40);
        assert_eq!(a[800], test_pixel(0, 100, 10));
    }
}
