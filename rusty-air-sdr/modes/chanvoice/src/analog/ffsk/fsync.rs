// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Kenwood FleetSync I and II: code words, encoder and decoder.

use super::*;

pub(super) const FS_SYNC: u16 = 0xA23E;
pub(super) const FS_LEAD: usize = 4;
pub(super) const FS1_BITS: usize = FS_LEAD + 64;
pub(super) const FS2_BITS: usize = FS_LEAD + 4 * 64;
pub(super) const FS_POLY: u16 = 0x6815;
pub(super) const FS_PARITY: [u16; 8] = [
    0x4045, 0x2067, 0x1076, 0x083b, 0x0458, 0x022c, 0x0116, 0x008b,
];
pub(super) const FS_REPAIR: [u16; 15] = [
    0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x17, 0x2e, 0x5c, 0xb8, 0x67, 0xce, 0x8b,
];

/// One FleetSync burst.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FsyncMessage {
    pub fleet: u32,
    pub unit: u32,
    pub fs2: bool,
    pub word1: u32,
    pub word2: u32,
}

impl FsyncMessage {
    pub fn text(&self) -> String {
        format!(
            "{} fleet {} unit {}",
            if self.fs2 {
                "FleetSync II"
            } else {
                "FleetSync"
            },
            self.fleet,
            self.unit
        )
    }
}

/// The block check over the two words.
pub fn fsync_crc(w1: u32, w2: u32) -> u16 {
    let (mut parity, mut sr) = (0u16, 0u16);
    for bit in 0..48 {
        let cur = if bit < 32 {
            (w1 >> (31 - bit)) & 1
        } else {
            (w2 >> (31 - (bit - 32))) & 1
        } as u16;
        parity ^= cur;
        if cur ^ ((sr >> 15) & 1) != 0 {
            sr ^= FS_POLY;
        }
        sr <<= 1;
    }
    for bit in 48..63 {
        if (w2 >> (31 - (bit - 32))) & 1 != 0 {
            parity ^= 1;
        }
    }
    sr ^= 0x0002;
    sr.wrapping_add(parity)
}

pub(super) fn repair15(v: u16) -> Option<u16> {
    let mut s = 0u16;
    for (i, p) in FS_PARITY.iter().enumerate() {
        if (p & v).count_ones() & 1 != 0 {
            s |= 1 << i;
        }
    }
    if s == 0 {
        return Some(v);
    }
    FS_REPAIR
        .iter()
        .position(|&r| r == s)
        .map(|i| v ^ (1 << (14 - i)))
}

pub(super) fn encode15(nib: u16) -> Option<u16> {
    for d in 0u16..128 {
        let mut par = 0u16;
        for k in 0..7 {
            if d & (1 << k) != 0 {
                par ^= FS_REPAIR[14 - k];
            }
        }
        let mut w = d;
        for i in 0..8 {
            if par & (1 << i) != 0 {
                w |= 1 << (14 - i);
            }
        }
        if repair15(w) != Some(w) {
            continue;
        }
        if (w >> 8) & 0xF == nib {
            return Some(w);
        }
    }
    None
}

pub(super) fn pack(b: &[u8]) -> u32 {
    b.iter().fold(0, |v, &x| (v << 1) | (x & 1) as u32)
}

pub(super) fn fields(w1: u32, w2: u32, fs2: bool) -> FsyncMessage {
    FsyncMessage {
        fleet: ((w1 >> 8) & 0xFF) + 99,
        unit: ((w1 & 0xFF) << 4) + ((w2 >> 28) & 0xF) + 999,
        fs2,
        word1: w1,
        word2: w2,
    }
}

/// Decode the bits after the sync word (68, or 260 for FleetSync II).
pub fn fsync_decode_bits(b: &[u8]) -> Option<FsyncMessage> {
    if b.len() < FS1_BITS {
        return None;
    }
    let (w1, w2) = (
        pack(&b[FS_LEAD..FS_LEAD + 32]),
        pack(&b[FS_LEAD + 32..FS_LEAD + 64]),
    );
    if fsync_crc(w1, w2) == (w2 & 0xFFFF) as u16 {
        return Some(fields(w1, w2, false));
    }
    if b.len() < FS2_BITS {
        return None;
    }
    let mut nib = [[0u32; 8]; 2];
    for blk in 0..4 {
        let p = &b[FS_LEAD + blk * 64..];
        let (bw1, bw2) = (pack(&p[..32]), pack(&p[32..64]));
        let h = [
            bw1 as u16,
            (bw1 >> 16) as u16,
            bw2 as u16,
            (bw2 >> 16) as u16,
        ];
        for k in 0..4 {
            let c = repair15(h[k])?;
            nib[blk / 2][(blk % 2) * 4 + k] = ((c >> 8) & 0xF) as u32;
        }
    }
    let a = nib[0].iter().fold(0u32, |v, &n| (v << 4) | n);
    let c = nib[1].iter().fold(0u32, |v, &n| (v << 4) | n);
    (fsync_crc(a, c) == (c & 0xFFFF) as u16).then(|| fields(a, c, true))
}

pub(super) fn put(v: &mut Vec<u8>, x: u32, n: usize) {
    for i in (0..n).rev() {
        v.push(((x >> i) & 1) as u8);
    }
}

/// The bits after the sync word for a fleet and unit.
pub fn fsync_payload_bits(fleet: u32, unit: u32, fs2: bool) -> Vec<u8> {
    let f = fleet.saturating_sub(99).min(255);
    let u = unit.saturating_sub(999).min(4095);
    let w1 = (f << 8) | (u >> 4);
    let mut w2 = (u & 0xF) << 28;
    let chk = (0u32..65536)
        .find(|&c| fsync_crc(w1, w2 | c) == c as u16)
        .unwrap_or(0);
    w2 |= chk;
    let mut v = Vec::new();
    put(&mut v, 0, FS_LEAD);
    if !fs2 {
        put(&mut v, w1, 32);
        put(&mut v, w2, 32);
        return v;
    }
    for blk in 0..4 {
        let w = if blk < 2 { w1 } else { w2 };
        let sh = if blk % 2 == 1 { 0 } else { 16 };
        let mut cw = [0u16; 4];
        for (k, c) in cw.iter_mut().enumerate() {
            *c = encode15(((w >> (sh + 12 - 4 * k)) & 0xF) as u16).unwrap_or(0);
        }
        put(&mut v, ((cw[1] as u32) << 16) | cw[0] as u32, 32);
        put(&mut v, ((cw[3] as u32) << 16) | cw[2] as u32, 32);
    }
    v
}

/// The burst as 48 kHz audio: `lead_bits` alternating bits, the sync, the payload and 4 bits of mark.
pub fn fsync_encode(fleet: u32, unit: u32, fs2: bool, amp: f32, lead_bits: usize) -> Vec<f32> {
    let mut bits: Vec<u8> = (0..lead_bits)
        .map(|i| ((lead_bits - 1 - i) & 1) as u8)
        .collect();
    put(&mut bits, FS_SYNC as u32, 16);
    bits.extend(fsync_payload_bits(fleet, unit, fs2));
    bits.extend([1, 1, 1, 1]);
    tones(
        bits.into_iter()
            .map(|b| if b != 0 { 1200.0 } else { 1800.0 }),
        amp,
    )
}

#[derive(Clone, Copy)]
pub(super) struct FsPhase {
    pub(super) reg: u64,
    pub(super) capture: bool,
    pub(super) inverted: bool,
    pub(super) got: usize,
    pub(super) buf: [u8; FS2_BITS],
}

impl Default for FsPhase {
    fn default() -> Self {
        FsPhase {
            reg: 0,
            capture: false,
            inverted: false,
            got: 0,
            buf: [0; FS2_BITS],
        }
    }
}

/// FleetSync decoder on 48 kHz flat discriminator audio.
pub struct FsyncDecoder {
    pub(super) sl: Slicer,
    pub(super) ph: [FsPhase; PHASES],
    pub(super) last: Option<(FsyncMessage, u64)>,
    pub crc_bad: u64,
    pub(super) out: Vec<FsyncMessage>,
}

impl Default for FsyncDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl FsyncDecoder {
    pub fn new() -> Self {
        FsyncDecoder {
            sl: Slicer::new(),
            ph: [FsPhase::default(); PHASES],
            last: None,
            crc_bad: 0,
            out: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        self.sl.reset();
        self.ph = [FsPhase::default(); PHASES];
        self.last = None;
    }

    pub fn feed(&mut self, x: &[f32]) -> Vec<FsyncMessage> {
        const PRE: u64 = (1 << 24) - 1;
        for &v in x {
            let (ph, last, out, bad) = (
                &mut self.ph,
                &mut self.last,
                &mut self.out,
                &mut self.crc_bad,
            );
            self.sl.push(v, |p, hi, t| {
                let s = &mut ph[p];
                let bit = u8::from(!hi);
                if !s.capture {
                    s.reg = ((s.reg << 1) | bit as u64) & MASK40;
                    let pre = (s.reg >> 16) & PRE;
                    let dpre = (pre ^ 0xAAAAAA)
                        .count_ones()
                        .min((pre ^ (!0xAAAAAAu64 & PRE)).count_ones());
                    if dpre > 3 {
                        return;
                    }
                    let syn = (s.reg & 0xFFFF) as u16;
                    if (syn ^ FS_SYNC).count_ones() <= 1 {
                        s.capture = true;
                        s.inverted = false;
                        s.got = 0;
                    } else if (syn ^ !FS_SYNC).count_ones() <= 1 {
                        s.capture = true;
                        s.inverted = true;
                        s.got = 0;
                    }
                    return;
                }
                s.buf[s.got] = if s.inverted { bit ^ 1 } else { bit };
                s.got += 1;
                if s.got != FS1_BITS && s.got != FS2_BITS {
                    return;
                }
                if let Some(m) = fsync_decode_bits(&s.buf[..s.got]) {
                    s.capture = false;
                    s.reg = 0;
                    if let Some((lm, lt)) = last
                        && lm.word1 == m.word1
                        && lm.word2 == m.word2
                        && t.saturating_sub(*lt) < 1440
                    {
                        return;
                    }
                    *last = Some((m, t));
                    out.push(m);
                } else if s.got == FS2_BITS {
                    *bad += 1;
                    s.capture = false;
                    s.reg = 0;
                }
            });
        }
        std::mem::take(&mut self.out)
    }
}
