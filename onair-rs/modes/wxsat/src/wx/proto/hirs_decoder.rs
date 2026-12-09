// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frame formats, sync words, offsets, the GAC scrambler and the instrument layouts (AVHRR GAC, HIRS,
// MSU-MR on HRPT, MSU-GS, MWR, SEVIRI) are taken from SatDump's plugins noaa_metop_support,
// meteor_support, elektro_arktika_support, aws_support and meteosat_support.
// Copyright (c) Aang23 and contributors, GPL-3.0. Written for OnAir; see THIRD_PARTY.md.

use super::*;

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

pub(super) fn words5(p: &[u8]) -> [u16; 4] {
    [
        (p[0] as u16) << 2 | (p[1] >> 6) as u16,
        ((p[1] & 63) as u16) << 4 | (p[2] >> 4) as u16,
        ((p[2] & 15) as u16) << 6 | (p[3] >> 2) as u16,
        ((p[3] & 3) as u16) << 8 | p[4] as u16,
    ]
}

pub(super) fn put5(p: &mut [u8], v: &[u16]) {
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
