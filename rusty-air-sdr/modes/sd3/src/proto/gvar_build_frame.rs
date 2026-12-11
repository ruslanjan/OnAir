// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frame layouts, sync words, scramblers and the GVAR format are taken from SatDump's plugins goes_support, gk2a_support,
// cubesat_support, spacex_support and resources/pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23 and
// contributors). Written for RustyAirSDR; see THIRD_PARTY.md.

use super::*;

pub(super) fn unpack_words(d: &[u8], n: usize, w: &mut [u16]) {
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

pub(super) fn pack_words(w: &[u16], n: usize, d: &mut [u8]) {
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
