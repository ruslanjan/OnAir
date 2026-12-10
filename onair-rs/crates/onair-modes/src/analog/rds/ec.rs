// SPDX-License-Identifier: GPL-3.0-or-later
//! Error correction of the RDS blocks (port of `correct` and `seenBefore` in
//! `core/src/fm/fm_rds.cpp`).
//!
//! A burst of one or two wrong bits (one wrong symbol before the differential
//! decoding) is corrected by its syndrome. A correction can be wrong, so a
//! group with a corrected block is used only when the same group came before.
//! The soft correction (two wrong symbols) and the voting of repeated blocks of
//! the C++ are not ported.

use super::{OFFSET_C2, POLY};

/// Remainder of `v` (bit i = coefficient of x^i, `nbits` long) by the generator.
pub(super) const fn rem(mut v: u32, nbits: u32) -> u32 {
    let mut i = nbits;
    while i > 10 {
        i -= 1;
        if (v >> i) & 1 != 0 {
            v ^= POLY << (i - 10);
        }
    }
    v
}

/// The burst errors of one and two bits: (syndrome, error pattern). All have
/// different syndromes. Longer bursts are left out: they would turn too many
/// bad blocks into wrong ones.
pub(super) const BURSTS: [(u32, u32); 51] = {
    let mut t = [(0, 0); 51];
    let mut i = 0;
    while i < 26 {
        t[i] = (rem(1 << i, 26), 1 << i);
        i += 1;
    }
    while i < 51 {
        let pat = 3 << (i - 26);
        t[i] = (rem(pat, 26), pat);
        i += 1;
    }
    t
};

/// The block with its burst error removed, when the syndrome is that of a
/// burst at block position `pos` (0 = A, 1 = B, 2 = C or C', 3 = D).
pub(super) fn correct(block: u32, syn: u32, pos: usize) -> Option<u32> {
    let offs = [super::offset_of_pos(pos), OFFSET_C2];
    let n = if pos == 2 { 2 } else { 1 };
    for off in &offs[..n] {
        let s = syn ^ off;
        if let Some(&(_, pat)) = BURSTS.iter().find(|&&(bs, _)| bs == s) {
            return Some(block ^ pat);
        }
    }
    None
}

/// Hash step of the received words of the corrected blocks of a group
/// (never 0: 0 means "no corrected block").
pub(super) fn raw_hash(hash: u32, raw: u32, pos: usize) -> u32 {
    (hash.wrapping_mul(0x9E37_79B1) ^ raw.wrapping_add((pos as u32).wrapping_mul(0x400_0001))) | 1
}

#[derive(Debug, Clone, Copy, Default)]
struct Sig {
    b: u16,
    c: u16,
    d: u16,
    c_ok: bool,
    /// Hash of the received words of the corrected blocks, 0 = clean.
    raw: u32,
}

/// A whole cycle of groups of a station (PS, 16 RT segments, the rest).
const SIGS: usize = 64;

/// The last groups, to confirm a group that has a corrected block.
#[derive(Debug, Clone)]
pub(super) struct Seen {
    sigs: [Sig; SIGS],
    n: usize,
    pos: usize,
}

impl Default for Seen {
    fn default() -> Self {
        Seen {
            sigs: [Sig::default(); SIGS],
            n: 0,
            pos: 0,
        }
    }
}

impl Seen {
    /// Remember the group; true when the same group came before. `err` is 0
    /// (clean), 1 (corrected) or 2 (bad) for each block; `raw` is 0 for a
    /// clean group, else the hash of what was received.
    pub(super) fn seen_before(&mut self, b: &[u16; 4], err: &[u8; 4], raw: u32) -> bool {
        let c_ok = err[2] < 2;
        let s = Sig {
            b: b[1],
            c: if c_ok { b[2] } else { 0 },
            d: b[3],
            c_ok,
            raw,
        };
        // The same B and D, and the same C when both have one. Two corrected
        // copies confirm each other only when what was received differs: the
        // same damage twice (interference that repeats) would give the same
        // wrong correction twice.
        for o in &mut self.sigs[..self.n] {
            if o.b != s.b || o.d != s.d || (o.c_ok && s.c_ok && o.c != s.c) {
                continue;
            }
            if err[2] == 1 && !o.c_ok {
                continue; // a corrected C needs a copy that had a C
            }
            if o.raw != 0 && o.raw == s.raw {
                return false;
            }
            if s.c_ok && !o.c_ok {
                *o = s;
            }
            if s.raw == 0 {
                o.raw = 0;
            }
            return true;
        }
        self.sigs[self.pos] = s;
        self.pos = (self.pos + 1) % SIGS;
        self.n = (self.n + 1).min(SIGS);
        false
    }
}
