// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The layers above the demodulator of the table links, in both directions so the test signals are built with the code that
//! checks them (port of core/src/sd3/sd3_proto.cpp): frames with Reed-Solomon and the randomiser, AOS / TM frame ids, space
//! packets across M_PDU zones, the CRCs, GVAR blocks, and the frames of the UHF cubesats (Geoscan, Lucky-7, Spino).
//!
//! Frame layouts, sync words, scramblers and the GVAR format are taken from SatDump's plugins goes_support, gk2a_support,
//! cubesat_support, spacex_support and resources/pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23 and
//! contributors). Written for OnAir; see THIRD_PARTY.md.

use crate::links::Link;
use crate::rs::Rs;
use onair_mode_wxsat::ccsds::pn_xor;
use std::sync::LazyLock;

// ------------------------------------------------------------------ frames of a table link

fn rs_e(l: &Link) -> usize {
    if l.rs_type == 239 { 8 } else { 16 }
}

fn rs_n(l: &Link, bytes: usize) -> usize {
    ((bytes.saturating_sub(4)) / l.rs_i.max(1)).min(255)
}

/// Bytes a frame carries for data (without the sync word and the check symbols).
pub fn info_bytes(l: &Link) -> usize {
    let bytes = l.frame_bytes();
    if l.rs_i == 0 {
        return bytes.saturating_sub(4);
    }
    let n = rs_n(l, bytes);
    l.rs_i * n.saturating_sub(2 * rs_e(l))
}

/// The frame (sync word first): randomiser and Reed-Solomon undone. Some(symbols corrected), None when a word was not
/// corrected.
pub fn decode_frame(l: &Link, f: &mut [u8]) -> Option<usize> {
    if f.len() <= 4 {
        return None;
    }
    if l.derand && !l.derand_after_rs {
        pn_xor(&mut f[4..]);
    }
    let mut ok = true;
    let mut corrected = 0;
    if l.rs_i > 0 {
        let n = rs_n(l, f.len());
        let e = rs_e(l);
        if n <= 2 * e {
            return None;
        }
        let rs = Rs::new(e, n);
        let mut w = vec![0u8; n];
        for c in 0..l.rs_i {
            for (j, wj) in w.iter_mut().enumerate() {
                *wj = f[4 + c + j * l.rs_i];
            }
            match rs.decode(&mut w, l.dual) {
                Some(k) => {
                    corrected += k;
                    for (j, &wj) in w.iter().enumerate() {
                        f[4 + c + j * l.rs_i] = wj;
                    }
                }
                None => ok = false,
            }
        }
    }
    if l.derand && l.derand_after_rs {
        pn_xor(&mut f[4..]);
    }
    ok.then_some(corrected)
}

/// The opposite: `f` holds the sync word and the information bytes; the check symbols are filled in and the randomiser applied.
pub fn encode_frame(l: &Link, f: &mut Vec<u8>) {
    let bytes = l.frame_bytes();
    f.resize(bytes, 0);
    if bytes <= 4 {
        return;
    }
    if l.rs_i > 0 {
        if l.derand && l.derand_after_rs {
            pn_xor(&mut f[4..]);
        }
        let e = rs_e(l);
        let n = rs_n(l, bytes);
        let rs = Rs::new(e, n);
        let mut w = vec![0u8; n];
        for c in 0..l.rs_i {
            for j in 0..n - 2 * e {
                w[j] = f[4 + c + j * l.rs_i];
            }
            rs.encode(&mut w, l.dual);
            for (j, &wj) in w.iter().enumerate() {
                f[4 + c + j * l.rs_i] = wj;
            }
        }
        if l.derand && !l.derand_after_rs {
            pn_xor(&mut f[4..]);
        }
    } else if l.derand {
        pn_xor(&mut f[4..]);
    }
    f[..4].copy_from_slice(&l.sync.to_be_bytes());
}

/// (spacecraft id, virtual channel) of the frame after the sync word: an AOS (version 2) or a TM (version 1) header.
pub fn frame_ids(f: &[u8]) -> Option<(u32, u32)> {
    if f.len() < 10 {
        return None;
    }
    match f[4] >> 6 {
        1 => Some((
            ((f[4] & 0x3F) as u32) << 2 | (f[5] >> 6) as u32,
            (f[5] & 0x3F) as u32,
        )),
        0 => Some((
            ((f[4] & 0x3F) as u32) << 4 | (f[5] >> 4) as u32,
            ((f[5] >> 1) & 7) as u32,
        )),
        _ => None,
    }
}

// ------------------------------------------------------------------ CRCs

/// CRC-32 (HDLC / Ethernet, reflected 0xEDB88320, start and final XOR 0xFFFFFFFF).
pub fn crc32_hdlc(p: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in p {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    c ^ 0xFFFF_FFFF
}

/// CRC-16, MSB first, no final XOR, of polynomial `poly` from `init`.
pub fn crc16_msb(p: &[u8], poly: u16, init: u16) -> u16 {
    let mut c = init;
    for &b in p {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ poly
            } else {
                c << 1
            };
        }
    }
    c
}

/// CRC-16 CCITT (0x1021, MSB first, no final XOR).
pub fn crc16_ccitt(p: &[u8], init: u16) -> u16 {
    crc16_msb(p, 0x1021, init)
}

// ------------------------------------------------------------------ AOS M_PDU -> space packets

/// One space packet.
#[derive(Clone, Debug, Default)]
pub struct Packet {
    pub apid: u16,
    pub seq_flag: u8,
    pub seq: u16,
    pub sec_hdr: bool,
    /// The whole packet, the 6 byte header first.
    pub raw: Vec<u8>,
}

/// AOS M_PDU to space packets, one per virtual channel. The CADU: sync word 4, VCDU header 6, first header pointer 2, then
/// `mpdu` data bytes.
#[derive(Clone, Debug)]
pub struct AosDemux {
    mpdu: usize,
    sec_extends: bool,
    buf: Vec<u8>,
    have: bool,
    last_count: Option<u32>,
    pub dropped: u64,
}

const MAX_PACKET: usize = 70_000;

impl AosDemux {
    pub fn new(mpdu: usize, sec_extends: bool) -> Self {
        AosDemux {
            mpdu,
            sec_extends,
            buf: Vec::new(),
            have: false,
            last_count: None,
            dropped: 0,
        }
    }
    pub fn reset(&mut self) {
        self.buf.clear();
        self.have = false;
        self.last_count = None;
    }

    fn parse(&mut self, limit: Option<usize>, out: &mut Vec<Packet>) {
        let mut at = 0usize;
        loop {
            if limit.is_some_and(|l| at >= l) || self.buf.len() - at < 6 {
                break;
            }
            let h = &self.buf[at..];
            if h[0] >> 5 != 0 {
                // not a version-0 space packet: resync at the next pointer
                self.have = false;
                self.buf.clear();
                return;
            }
            let sec = (h[0] >> 3) & 1 != 0;
            let total = 6
                + ((h[4] as usize) << 8 | h[5] as usize)
                + 1
                + if self.sec_extends && sec { 8 } else { 0 };
            if self.buf.len() - at < total {
                break;
            }
            if limit.is_some_and(|l| at + total > l) {
                break;
            }
            let p = Packet {
                apid: ((h[0] as u16 & 7) << 8) | h[1] as u16,
                seq_flag: h[2] >> 6,
                seq: ((h[2] as u16 & 0x3F) << 8) | h[3] as u16,
                sec_hdr: sec,
                raw: h[..total].to_vec(),
            };
            if p.apid != 2047 {
                out.push(p);
            }
            at += total;
        }
        if let Some(l) = limit
            && at < l
            && l <= self.buf.len()
        {
            // padding or a broken packet: restart where the frame says
            self.dropped += 1;
            at = l;
        }
        self.buf.drain(..at.min(self.buf.len()));
        if self.buf.len() > MAX_PACKET {
            self.buf.clear();
            self.have = false;
        }
    }

    /// One CADU (at least 12 + mpdu bytes); the packets completed go to `out`.
    pub fn push(&mut self, c: &[u8], out: &mut Vec<Packet>) {
        if c.len() < 12 + self.mpdu {
            return;
        }
        let count = (c[6] as u32) << 16 | (c[7] as u32) << 8 | c[8] as u32;
        if let Some(lc) = self.last_count
            && count != (lc + 1) & 0xFF_FFFF
        {
            self.dropped += 1;
            self.have = false;
            self.buf.clear();
        }
        self.last_count = Some(count);
        let fhp = ((c[10] as usize & 7) << 8) | c[11] as usize;
        let d = &c[12..12 + self.mpdu];
        if self.have {
            let boundary = (fhp < 2047 && fhp < self.mpdu).then(|| self.buf.len() + fhp);
            self.buf.extend_from_slice(d);
            self.parse(boundary, out);
            self.parse(None, out);
            return;
        }
        if fhp >= 2047 || fhp >= self.mpdu {
            return;
        }
        self.buf.clear();
        self.buf.extend_from_slice(&d[fhp..]);
        self.have = true;
        self.parse(None, out);
    }
}

/// Builds one AOS CADU from the packet stream at `pos` (`starts`: where packets begin in the stream, ascending).
#[allow(clippy::too_many_arguments)]
pub fn build_aos_frame(
    scid: u32,
    vcid: u32,
    counter: u32,
    mpdu: usize,
    stream: &[u8],
    pos: &mut usize,
    cadu: &mut [u8],
    starts: &[usize],
) {
    cadu.fill(0);
    cadu[..4].copy_from_slice(&crate::links::ASM.to_be_bytes());
    cadu[4] = (0x40 | (scid >> 2)) as u8;
    cadu[5] = (((scid & 3) << 6) | (vcid & 0x3F)) as u8;
    cadu[6] = (counter >> 16) as u8;
    cadu[7] = (counter >> 8) as u8;
    cadu[8] = counter as u8;
    let mut fhp = 2047usize;
    let i = starts.partition_point(|&s| s < *pos);
    if let Some(&s) = starts.get(i)
        && s < *pos + mpdu
    {
        fhp = s - *pos;
    }
    cadu[10] = (fhp >> 8) as u8;
    cadu[11] = fhp as u8;
    let n = mpdu
        .min(stream.len().saturating_sub(*pos))
        .min(cadu.len() - 12);
    if n > 0 {
        cadu[12..12 + n].copy_from_slice(&stream[*pos..*pos + n]);
    }
    *pos += mpdu;
}

// ------------------------------------------------------------------ GVAR

pub const GVAR_BYTES: usize = 32786;
pub const GVAR_VIS_WIDTH: usize = 20944;
pub const GVAR_IR_WIDTH: usize = 5236;
pub const GVAR_LINES: usize = 1354;
/// The 64-bit GVAR sync word (SatDump gvar_deframer.h).
pub const GVAR_SYNC: u64 = 0x1BE7_D01F_BF80_FFFE;
/// The 10-bit words after the three headers.
const GVAR_DATA_WORDS: usize = (GVAR_BYTES - (8 + 30 * 3)) / 5 * 4;

static GVAR_TAB: LazyLock<Vec<u8>> = LazyLock::new(|| {
    let mut t = vec![0u8; GVAR_BYTES];
    let mut sh: u16 = 0b101_0011_1011_0101;
    let (mut cur, mut have, mut oo) = (0u8, 0, 0usize);
    for i in 0..262_288 {
        let out = ((sh >> 14) ^ (sh >> 7)) & 1;
        sh = (sh << 1) | out;
        if i >= 10032 {
            cur = (cur << 1) | out as u8;
            have += 1;
            if have == 8 {
                if oo < t.len() {
                    t[oo] = cur;
                }
                oo += 1;
                have = 0;
            }
        }
    }
    t
});

/// The GVAR scrambler, the same in both directions, from byte 8 on.
pub fn gvar_scramble(f: &mut [u8]) {
    let tab = &*GVAR_TAB;
    for (i, b) in f.iter_mut().skip(8).take(GVAR_BYTES - 8).enumerate() {
        *b = if i % 2 == 1 {
            (tab[i] ^ *b) ^ 0xFF
        } else {
            tab[i] ^ *b
        };
    }
}

/// The block header.
#[derive(Clone, Copy, Debug, Default)]
pub struct GvarBlock {
    pub id: u8,
    pub word_size: u8,
    pub word_count: u16,
    pub count: u16,
    pub crc_ok: bool,
}

fn gvar_crc(d: &[u8]) -> u16 {
    crc16_msb(d, 0x1021, 0xFFFF)
}

/// The triple header at 8, 38, 68: the CRC-good copy, else a majority vote.
pub fn gvar_header(f: &[u8]) -> GvarBlock {
    let mut hdr = [[0u8; 30]; 3];
    for (c, h) in hdr.iter_mut().enumerate() {
        h.copy_from_slice(&f[8 + 30 * c..38 + 30 * c]);
        h[0] &= 0x0F;
    }
    let mut use_ = None;
    for h in &hdr {
        let mut t = *h;
        t[28] = !t[28];
        t[29] = !t[29];
        if gvar_crc(&t) == 0 {
            use_ = Some(*h);
            break;
        }
    }
    let crc_ok = use_.is_some();
    let u = use_.unwrap_or_else(|| {
        let mut v = [0u8; 30];
        for i in 0..30 {
            v[i] = (hdr[0][i] & hdr[1][i]) | (hdr[0][i] & hdr[2][i]) | (hdr[1][i] & hdr[2][i]);
        }
        v
    });
    GvarBlock {
        id: u[0],
        word_size: u[1],
        word_count: (u[2] as u16) << 8 | u[3] as u16,
        count: (u[12] as u16) << 8 | u[13] as u16,
        crc_ok,
    }
}

fn unpack_words(d: &[u8], n: usize, w: &mut [u16]) {
    let mut pos = 0;
    let mut i = 0;
    while i + 4 <= n && pos + 4 < d.len() && i + 3 < w.len() {
        w[i] = (d[pos] as u16) << 2 | (d[pos + 1] >> 6) as u16;
        w[i + 1] = ((d[pos + 1] % 64) as u16) << 4 | (d[pos + 2] >> 4) as u16;
        w[i + 2] = ((d[pos + 2] % 16) as u16) << 6 | (d[pos + 3] >> 2) as u16;
        w[i + 3] = ((d[pos + 3] % 4) as u16) << 8 | d[pos + 4] as u16;
        pos += 5;
        i += 4;
    }
}

fn pack_words(w: &[u16], n: usize, d: &mut [u8]) {
    let mut pos = 0;
    let mut i = 0;
    while i + 4 <= n && pos + 4 < d.len() && i + 3 < w.len() {
        d[pos] = (w[i] >> 2) as u8;
        d[pos + 1] = ((w[i] << 6) | (w[i + 1] >> 4)) as u8;
        d[pos + 2] = ((w[i + 1] << 4) | (w[i + 2] >> 6)) as u8;
        d[pos + 3] = ((w[i + 2] << 2) | (w[i + 3] >> 8)) as u8;
        d[pos + 4] = w[i + 3] as u8;
        pos += 5;
        i += 4;
    }
}

/// The line counter of a picture block, None above the full disk.
pub fn gvar_counter(f: &[u8]) -> Option<usize> {
    let mut w = [0u16; 16];
    unpack_words(&f[98..], 16, &mut w);
    let c = (((w[5] as usize) << 10) | w[6] as usize) & 0x7FF;
    (c <= GVAR_LINES).then_some(c)
}

/// The words of one infrared line.
pub fn gvar_ir_words(f: &[u8]) -> usize {
    let mut w = [0u16; 16];
    unpack_words(&f[98..], 16, &mut w);
    let n = (((w[11] as usize) << 10) | w[12] as usize) & 0x1FFF;
    if !(GVAR_IR_WIDTH..=6565).contains(&n) {
        6530
    } else {
        n
    }
}

/// The visible line of a block (GVAR_VIS_WIDTH pixels, 10 bit).
pub fn gvar_vis_pixels(f: &[u8], px: &mut [u16]) {
    let mut w = vec![0u16; GVAR_VIS_WIDTH + 16];
    let mut pos = 116;
    let mut i = 0;
    while i < GVAR_VIS_WIDTH + 10 && pos + 5 < f.len() {
        let mut sh = [0u8; 5];
        for (k, s) in sh.iter_mut().enumerate() {
            *s = (f[pos + k] << 6) | (f[pos + k + 1] >> 2);
        }
        w[i] = (sh[0] as u16) << 2 | (sh[1] >> 6) as u16;
        w[i + 1] = ((sh[1] % 64) as u16) << 4 | (sh[2] >> 4) as u16;
        w[i + 2] = ((sh[2] % 16) as u16) << 6 | (sh[3] >> 2) as u16;
        w[i + 3] = ((sh[3] % 4) as u16) << 8 | sh[4] as u16;
        pos += 5;
        i += 4;
    }
    for (i, p) in px.iter_mut().take(GVAR_VIS_WIDTH).enumerate() {
        *p = w[i + 1];
    }
}

/// Two lines of each of the two infrared channels of a block.
pub fn gvar_ir_pixels(f: &[u8], words: usize, out: &mut [Vec<u16>; 4]) {
    let mut w = vec![0u16; GVAR_DATA_WORDS + 8];
    unpack_words(&f[98..], GVAR_DATA_WORDS, &mut w);
    for o in out.iter_mut() {
        o.resize(GVAR_IR_WIDTH, 0);
    }
    for i in 0..GVAR_IR_WIDTH {
        let at = |k: usize| w.get(16 + words * k + i).copied().unwrap_or(0);
        out[0][i] = at(0);
        out[1][i] = at(1);
        out[2][i] = at(2);
        out[3][i] = if i >= 5206 - 60 { out[2][i] } else { at(3) };
    }
}

/// Builds a block: `pixel(channel, line, x)` gives the 10-bit pixels (channels 0..3 infrared, 4 visible).
pub fn gvar_build_frame(
    block_id: u8,
    counter: usize,
    pixel: &dyn Fn(usize, usize, usize) -> u16,
    scid: u16,
    f: &mut [u8],
) {
    f.fill(0);
    f[..8].copy_from_slice(&GVAR_SYNC.to_be_bytes());
    let mut h = [0u8; 30];
    h[0] = block_id;
    h[1] = 10;
    h[2] = 0x28;
    h[3] = 0x42;
    h[8] = 1;
    let crc = gvar_crc(&h[..28]);
    h[28] = !(crc >> 8) as u8;
    h[29] = !crc as u8;
    for c in 0..3 {
        f[8 + 30 * c..38 + 30 * c].copy_from_slice(&h);
    }
    const WORDS: usize = 6530;
    let mut doc = [0u16; 16];
    doc[0] = scid & 0x3FF;
    doc[5] = (counter >> 10) as u16 & 0x3FF;
    doc[6] = (counter & 0x3FF) as u16;
    doc[11] = (WORDS >> 10) as u16;
    doc[12] = (WORDS & 0x3FF) as u16;
    if block_id == 1 || block_id == 2 {
        let mut w = vec![0u16; GVAR_DATA_WORDS + 8];
        w[..16].copy_from_slice(&doc);
        let c0 = (block_id as usize - 1) * 2;
        for i in 0..GVAR_IR_WIDTH {
            w[16 + i] = pixel(c0, counter * 2, i);
            w[16 + WORDS + i] = pixel(c0, counter * 2 + 1, i);
            w[16 + WORDS * 2 + i] = pixel(c0 + 1, counter * 2, i);
            if i < 5206 - 60 {
                w[16 + WORDS * 3 + i] = pixel(c0 + 1, counter * 2 + 1, i);
            }
        }
        pack_words(&w, GVAR_DATA_WORDS, &mut f[98..]);
    } else if (3..=10).contains(&block_id) {
        pack_words(&doc, 16, &mut f[98..]);
        let mut w = vec![0u16; GVAR_VIS_WIDTH + 16];
        let y = counter * 8 + (block_id as usize - 3);
        for i in 0..GVAR_VIS_WIDTH {
            w[i + 1] = pixel(4, y, i);
        }
        // 116 bytes and 6 bits in: the words are packed from there
        let mut p = vec![0u8; (GVAR_VIS_WIDTH + 16) * 10 / 8 + 8];
        pack_words(&w, GVAR_VIS_WIDTH + 10, &mut p);
        for i in 0..p.len() - 1 {
            if 116 + i + 1 >= GVAR_BYTES {
                break;
            }
            f[116 + i] = (f[116 + i] & 0xFC) | (p[i] >> 6);
            f[116 + i + 1] = p[i] << 2;
        }
    }
    gvar_scramble(f);
}

// ------------------------------------------------------------------ UHF cubesats

pub const GEOSCAN_DATA: usize = 66;
pub const LUCKY7_BITS: usize = 312;

static PN9: LazyLock<Vec<u8>> = LazyLock::new(|| {
    let mut t = vec![0u8; 1024];
    let mut b: u16 = 0x1FF;
    for i in 0..8192 {
        let bit = (b & 1) as u8;
        let x = (b & 1) ^ ((b >> 5) & 1);
        b = if x != 0 { (b >> 1) | 0x0100 } else { b >> 1 };
        t[i >> 3] |= bit << (i & 7);
    }
    t
});

/// Descramble and check the 66 bytes after the Geoscan sync word; false: CRC failed.
pub fn geoscan_frame(d: &mut [u8]) -> bool {
    if d.len() < GEOSCAN_DATA {
        return false;
    }
    for (b, t) in d.iter_mut().zip(PN9.iter()).take(GEOSCAN_DATA) {
        *b ^= t;
    }
    let a = crc16_msb(&d[..GEOSCAN_DATA - 2], 0x8005, 0xFFFF);
    a == (d[GEOSCAN_DATA - 2] as u16) << 8 | d[GEOSCAN_DATA - 1] as u16
}

/// 64 payload bytes -> the 66 bytes after the sync word.
pub fn geoscan_build(payload: &[u8], out: &mut [u8]) {
    out[..GEOSCAN_DATA - 2].copy_from_slice(&payload[..GEOSCAN_DATA - 2]);
    let a = crc16_msb(&out[..GEOSCAN_DATA - 2], 0x8005, 0xFFFF);
    out[GEOSCAN_DATA - 2] = (a >> 8) as u8;
    out[GEOSCAN_DATA - 1] = a as u8;
    for (b, t) in out.iter_mut().zip(PN9.iter()).take(GEOSCAN_DATA) {
        *b ^= t;
    }
}

const SI4462: [u8; 64] = [
    0x87, 0xb8, 0x59, 0xb7, 0xa1, 0xcc, 0x24, 0x57, 0x5e, 0x4b, 0x9c, 0x0e, 0xe9, 0xea, 0x50, 0x2a,
    0xbe, 0xb4, 0x1b, 0xb6, 0xb0, 0x5d, 0xf1, 0xe6, 0x9a, 0xe3, 0x45, 0xfd, 0x2c, 0x53, 0x18, 0x0c,
    0xca, 0xc9, 0xfb, 0x49, 0x37, 0xe5, 0xa8, 0x51, 0x3b, 0x2f, 0x61, 0xaa, 0x72, 0x18, 0x84, 0x02,
    0x23, 0x23, 0xab, 0x63, 0x89, 0x51, 0xb3, 0xe7, 0x8b, 0x72, 0x90, 0x4c, 0xe8, 0xfb, 0xc1, 0xff,
];

/// Lucky-7: descramble and check the 39 bytes (sync first); the payload is 35 bytes at offset 2. false: CRC failed.
pub fn lucky7_frame(b: &mut [u8; 39]) -> bool {
    for i in 0..37 {
        b[2 + i] ^= SI4462[i];
    }
    let a = crc16_msb(&b[2..37], 0x8005, 0xFFFF);
    a == (b[37] as u16) << 8 | b[38] as u16
}

/// 35 payload bytes -> the 39 bytes of a Lucky-7 frame.
pub fn lucky7_build(payload: &[u8; 35]) -> [u8; 39] {
    let mut out = [0u8; 39];
    out[0] = 0x2D;
    out[1] = 0xD4;
    out[2..37].copy_from_slice(payload);
    let a = crc16_msb(&out[2..37], 0x8005, 0xFFFF);
    out[37] = (a >> 8) as u8;
    out[38] = a as u8;
    for i in 0..37 {
        out[2 + i] ^= SI4462[i];
    }
    out
}

/// What a Lucky-7 payload carries.
pub fn lucky7_kind(p: &[u8]) -> &'static str {
    match p.get(1).copied().unwrap_or(0) {
        0 => "telemetry",
        v if v & 0xC0 == 0xC0 => "picture",
        v if v & 0x20 == 0x20 => "dosimetry",
        _ => "other",
    }
}

/// Spino frames: the sync word, a 16 byte header, a 16-bit little endian size, the body and a CRC-16 CCITT (from 0, little endian).
#[derive(Clone, Debug, Default)]
pub struct SpinoDeframer {
    sr: u32,
    inside: bool,
    bit: u32,
    by: u8,
    f: Vec<u8>,
    pub bad: u64,
}

impl SpinoDeframer {
    pub fn reset(&mut self) {
        self.sr = 0;
        self.inside = false;
        self.bit = 0;
        self.f.clear();
    }
    /// One bit; Some(frame without the sync word) when a frame with a good CRC is complete.
    pub fn push(&mut self, bit: u8) -> Option<Vec<u8>> {
        let bit = bit & 1;
        self.sr = (self.sr << 1) | bit as u32;
        if self.inside {
            self.by = (self.by << 1) | bit;
            self.bit += 1;
            if self.bit == 8 {
                self.f.push(self.by);
                self.bit = 0;
            }
            if self.f.len() >= 18 {
                let size = (self.f[17] as usize) << 8 | self.f[16] as usize;
                if size > 4096 {
                    self.inside = false;
                    self.f.clear();
                    self.bad += 1;
                    return None;
                }
                if self.f.len() >= size + 16 {
                    let n = self.f.len();
                    let crc = (self.f[n - 1] as u16) << 8 | self.f[n - 2] as u16;
                    let good = crc == crc16_ccitt(&self.f[..n - 2], 0);
                    self.inside = false;
                    let f = std::mem::take(&mut self.f);
                    if good {
                        return Some(f);
                    }
                    self.bad += 1;
                }
            }
            return None;
        }
        if self.sr == crate::links::SPINO_SYNC {
            self.inside = true;
            self.bit = 0;
            self.f.clear();
        }
        None
    }
}

/// A Spino frame with its sync word.
pub fn spino_build(head16: &[u8], body: &[u8]) -> Vec<u8> {
    let mut f = crate::links::SPINO_SYNC.to_be_bytes().to_vec();
    let mut frame = head16.to_vec();
    frame.resize(16, 0);
    let size = 2 + body.len() + 2;
    frame.push(size as u8);
    frame.push((size >> 8) as u8);
    frame.extend_from_slice(body);
    let c = crc16_ccitt(&frame, 0);
    frame.push(c as u8);
    frame.push((c >> 8) as u8);
    f.extend_from_slice(&frame);
    f
}

/// Hex of the first `max` bytes.
pub fn hex(p: &[u8], max: usize) -> String {
    let mut s = String::with_capacity(p.len().min(max) * 2);
    for b in p.iter().take(max) {
        s.push_str(&format!("{b:02X}"));
    }
    if p.len() > max {
        s.push('…');
    }
    s
}

/// Big-endian u32 at `at` (0 when the bytes are not there).
pub fn be32_at(p: &[u8], at: usize) -> u32 {
    p.get(at..at + 4)
        .map(|p| u32::from_be_bytes([p[0], p[1], p[2], p[3]]))
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::links::{Profile, SBAND};

    #[test]
    fn frames_round_trip() {
        let mut links: Vec<Link> = SBAND.to_vec();
        links.extend(Profile::Cda.links());
        links.extend(Profile::Cdas.links());
        links.extend(Profile::Erminaz.links());
        for l in links {
            let mut f = vec![0u8; 4];
            for i in 0..info_bytes(&l) {
                f.push((i * 31 + 7) as u8);
            }
            encode_frame(&l, &mut f);
            assert_eq!(f.len(), l.frame_bytes(), "{}", l.id);
            let mut g = f.clone();
            if l.rs_i > 0 {
                g[10] ^= 0x55;
                g[l.frame_bytes() - 3] ^= 0x11;
            }
            let r = decode_frame(&l, &mut g);
            assert!(r.is_some(), "{}", l.id);
            for i in 0..info_bytes(&l).min(200) {
                assert_eq!(g[4 + i], (i * 31 + 7) as u8, "{} byte {i}", l.id);
            }
        }
    }

    #[test]
    fn gvar_round_trip() {
        let pix = |ch: usize, y: usize, x: usize| ((x * 3 + y * 5 + ch * 7) & 0x3FF) as u16;
        let mut f = vec![0u8; GVAR_BYTES];
        gvar_build_frame(1, 77, &pix, 90, &mut f);
        gvar_scramble(&mut f);
        let b = gvar_header(&f);
        assert!(b.crc_ok);
        assert_eq!(b.id, 1);
        assert_eq!(gvar_counter(&f), Some(77));
        let mut ir: [Vec<u16>; 4] = Default::default();
        gvar_ir_pixels(&f, gvar_ir_words(&f), &mut ir);
        assert_eq!(ir[0][100], pix(0, 154, 100));
        assert_eq!(ir[1][100], pix(0, 155, 100));
        assert_eq!(ir[2][100], pix(1, 154, 100));
        gvar_build_frame(5, 12, &pix, 90, &mut f);
        gvar_scramble(&mut f);
        let mut px = vec![0u16; GVAR_VIS_WIDTH];
        gvar_vis_pixels(&f, &mut px);
        assert_eq!(gvar_counter(&f), Some(12));
        for x in [0, 1, 500, GVAR_VIS_WIDTH - 1] {
            assert_eq!(px[x], pix(4, 12 * 8 + 2, x));
        }
    }

    #[test]
    fn cubesat_frames() {
        let payload: Vec<u8> = (0..64).map(|i| i as u8 * 3).collect();
        let mut out = [0u8; GEOSCAN_DATA];
        geoscan_build(&payload, &mut out);
        assert!(geoscan_frame(&mut out));
        assert_eq!(&out[..64], &payload[..]);
        let p: [u8; 35] = core::array::from_fn(|i| i as u8);
        let mut f = lucky7_build(&p);
        assert!(lucky7_frame(&mut f));
        assert_eq!(&f[2..37], &p[..]);
        let s = spino_build(&[0xAA; 16], &[1, 2, 3, 4, 5]);
        let mut d = SpinoDeframer::default();
        let mut got = None;
        for b in [0u8; 8].iter().chain(s.iter()) {
            for k in (0..8).rev() {
                if let Some(f) = d.push((b >> k) & 1) {
                    got = Some(f);
                }
            }
        }
        assert_eq!(got.unwrap()[18..23], [1, 2, 3, 4, 5]);
    }
}
