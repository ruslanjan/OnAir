// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MOBITEX frame hunter over hard bits (after core/src/mobitex/mobitex_rx.cpp).
//!
//! A frame as the hunter reads it, after a bit-sync preamble of at least 16 alternating bits:
//! * sync word, 16 bits: learned (a word that follows a preamble in `LEARN_FRAMES` good frames becomes a known sync);
//! * header, 36 bits: three Hamming(12,8) words: base id, control, block count (1 to 32);
//! * blocks, 240 bits each: 18 data bytes and a CRC-16 X.25 (big endian), Hamming(12,8) per byte pair, block-interleaved.

use super::fec::{crc16_x25, decode12, interleave_index};

const HEADER_BITS: u64 = 36;
const BLOCK_BITS: u64 = 240;
/// The largest block count of a header.
pub const MAX_BLOCKS: usize = 32;
/// Good frames with the same sync word before that word is a known sync.
pub const LEARN_FRAMES: u32 = 3;
/// Candidates followed at once (a preamble in noise is rare; this bounds the work on junk).
const MAX_CANDS: usize = 48;
/// Known syncs kept.
const MAX_SYNCS: usize = 16;

/// One frame with at least one good block.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub sync: u16,
    pub base: u8,
    pub control: u8,
    pub blocks: usize,
    /// Blocks whose CRC-16 checked.
    pub crc_ok: usize,
    /// The CRC result of each block.
    pub good: Vec<bool>,
    /// 18 bytes per block, in block order (a block with a bad CRC as decoded).
    pub data: Vec<u8>,
    /// Absolute bit index (of this hunter) just after the frame.
    pub end_bit: u64,
}

#[derive(Debug, Clone, Copy)]
struct Cand {
    start: u64,
    sync: u16,
    blocks: usize,
    base: u8,
    control: u8,
}

/// The hunter of one symbol phase.
#[derive(Debug, Clone, Default)]
pub struct Hunter {
    hist: u64,
    total: u64,
    base: u64,
    buf: Vec<u8>,
    cands: Vec<Cand>,
    votes: Vec<(u16, u32)>,
    syncs: Vec<u16>,
}

fn alternating16(p: u64) -> bool {
    let p = p & 0xFFFF;
    ((p ^ (p >> 1)) & 0x7FFF) == 0x7FFF
}

impl Hunter {
    pub fn new() -> Self {
        Self::default()
    }

    /// The sync words learned so far.
    pub fn syncs(&self) -> &[u16] {
        &self.syncs
    }

    fn bit_at(&self, abs: u64) -> u8 {
        abs.checked_sub(self.base)
            .and_then(|i| self.buf.get(i as usize))
            .copied()
            .unwrap_or(0)
    }

    /// One hard bit; a finished frame with at least one good block is returned.
    pub fn push_bit(&mut self, bit: u8, out: &mut Vec<Frame>) {
        let bit = bit & 1;
        self.buf.push(bit);
        self.hist = (self.hist << 1) | u64::from(bit);
        self.total += 1;
        // the 16 bits before the newest 16 alternate (the preamble); the newest 16 are the candidate sync (an alternating one is still preamble)
        if self.total >= 32
            && alternating16(self.hist >> 16)
            && !alternating16(self.hist)
            && self.cands.len() < MAX_CANDS
        {
            self.cands.push(Cand {
                start: self.total,
                sync: (self.hist & 0xFFFF) as u16,
                blocks: 0,
                base: 0,
                control: 0,
            });
        }
        let mut i = 0;
        while i < self.cands.len() {
            let mut c = self.cands[i];
            let done = self.advance(&mut c, out);
            if done {
                self.cands.remove(i);
            } else {
                self.cands[i] = c;
                i += 1;
            }
        }
        // keep only what the open candidates need (and a little history)
        if self.buf.len() > 16384 {
            let keep = self
                .cands
                .iter()
                .map(|c| c.start)
                .min()
                .unwrap_or(self.total);
            let n = (keep - self.base) as usize;
            self.buf.drain(..n.min(self.buf.len()));
            self.base += n as u64;
        }
    }

    fn advance(&mut self, c: &mut Cand, out: &mut Vec<Frame>) -> bool {
        if c.blocks == 0 {
            if self.total < c.start + HEADER_BITS {
                return false;
            }
            let mut v = [0u8; 3];
            for (k, vk) in v.iter_mut().enumerate() {
                let mut cw = 0u16;
                for j in 0..12 {
                    cw = (cw << 1) | u16::from(self.bit_at(c.start + (12 * k + j) as u64));
                }
                let (m, st) = decode12(cw);
                if st == 2 {
                    return true;
                }
                *vk = m;
            }
            if v[2] < 1 || v[2] as usize > MAX_BLOCKS {
                return true;
            }
            c.base = v[0];
            c.control = v[1];
            c.blocks = v[2] as usize;
            return false;
        }
        let first = c.start + HEADER_BITS;
        let end = first + c.blocks as u64 * BLOCK_BITS;
        if self.total < end {
            return false;
        }
        let mut f = Frame {
            sync: c.sync,
            base: c.base,
            control: c.control,
            blocks: c.blocks,
            crc_ok: 0,
            good: Vec::with_capacity(c.blocks),
            data: Vec::with_capacity(18 * c.blocks),
            end_bit: end,
        };
        for b in 0..c.blocks {
            let (d, ok) = self.decode_block(first + b as u64 * BLOCK_BITS);
            f.data.extend_from_slice(&d);
            f.good.push(ok);
            f.crc_ok += usize::from(ok);
        }
        if f.crc_ok == 0 {
            return true;
        }
        match self.votes.iter_mut().find(|(s, _)| *s == c.sync) {
            Some(v) => v.1 += 1,
            None => {
                if self.votes.len() >= 64 {
                    self.votes.remove(0);
                }
                self.votes.push((c.sync, 1));
            }
        }
        if self
            .votes
            .iter()
            .any(|&(s, n)| s == c.sync && n >= LEARN_FRAMES)
        {
            self.add_sync(c.sync);
        }
        out.push(f);
        true
    }

    /// Adds a known sync word.
    pub fn add_sync(&mut self, s: u16) {
        if !self.syncs.contains(&s) && self.syncs.len() < MAX_SYNCS {
            self.syncs.push(s);
        }
    }

    fn decode_block(&self, first: u64) -> ([u8; 18], bool) {
        let mut by = [0u8; 30];
        for i in 0..240 {
            let bit = self.bit_at(first + interleave_index(i) as u64);
            by[i >> 3] |= bit << (7 - (i & 7));
        }
        let mut d = [0u8; 20];
        for (k, t) in by.chunks_exact(3).enumerate() {
            let w0 = (u16::from(t[0]) << 4) | (u16::from(t[1]) >> 4);
            let w1 = ((u16::from(t[1]) & 0xF) << 8) | u16::from(t[2]);
            d[2 * k] = decode12(w0).0;
            d[2 * k + 1] = decode12(w1).0;
        }
        let mut o = [0u8; 18];
        o.copy_from_slice(&d[..18]);
        (
            o,
            crc16_x25(&d[..18]) == (u16::from(d[18]) << 8 | u16::from(d[19])),
        )
    }
}
