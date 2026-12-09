// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frame layouts, sync words, scramblers and the GVAR format are taken from SatDump's plugins goes_support, gk2a_support,
// cubesat_support, spacex_support and resources/pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23 and
// contributors). Written for OnAir; see THIRD_PARTY.md.

use super::*;

// ------------------------------------------------------------------ frames of a table link

pub(super) fn rs_e(l: &Link) -> usize {
    if l.rs_type == 239 { 8 } else { 16 }
}

pub(super) fn rs_n(l: &Link, bytes: usize) -> usize {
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

    pub(super) fn parse(&mut self, limit: Option<usize>, out: &mut Vec<Packet>) {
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

pub(super) fn gvar_crc(d: &[u8]) -> u16 {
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
