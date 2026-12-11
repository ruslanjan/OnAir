// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The SUBSET-026 header and packet layouts are read from the openETCS XML transcription of chapter 7 (THIRD_PARTY.md).

//! The bit stream decoder that finds telegrams.

use super::*;

pub(super) const HIST: usize = 8192;

pub(super) struct Fmt {
    pub(super) lng: bool,
    pub(super) n: usize,
    pub(super) r: usize,
    pub(super) rem: Poly,
    pub(super) xp: Poly,
    pub(super) zero: Vec<bool>,
    pub(super) last_found: u64,
}

/// Streaming receiver: feed bits, get telegrams. A rolling parity check tries every bit position at a low cost.
pub struct Stream {
    pub(super) hist: Vec<u8>,
    pub(super) total: u64,
    pub(super) burst_bits: u64,
    pub parity_hits: u64,
    pub(super) fm: [Fmt; 2],
    pub last: Telegram,
}

impl Default for Stream {
    fn default() -> Self {
        Self::new()
    }
}

impl Stream {
    pub fn new() -> Stream {
        let mk = |lng: bool| {
            let n = if lng { LONG } else { SHORT };
            let mut xp: Poly = 1;
            for _ in 0..n - 1 {
                mulx(&mut xp, poly_g(lng), 75);
            }
            Fmt {
                lng,
                n,
                r: if lng { 77 } else { 121 },
                rem: 0,
                xp,
                zero: vec![false; HIST],
                last_found: 0,
            }
        };
        Stream {
            hist: vec![0; HIST],
            total: 0,
            burst_bits: 0,
            parity_hits: 0,
            fm: [mk(true), mk(false)],
            last: Telegram::default(),
        }
    }

    /// A new burst: the 7500 bit rule starts again.
    pub fn reset(&mut self) {
        self.burst_bits = 0;
    }

    /// True when a telegram was completed with this bit (it is in `last`).
    pub fn bit(&mut self, b: u8) -> bool {
        let b = b & 1;
        let mut found = false;
        let t = self.total;
        let mask = HIST as u64 - 1;
        self.hist[(t & mask) as usize] = b;
        self.total += 1;
        self.burst_bits += 1;
        for i in 0..2 {
            let f = &mut self.fm[i];
            let g = poly_g(f.lng);
            if t >= f.n as u64 && self.hist[((t - f.n as u64) & mask) as usize] != 0 {
                f.rem ^= f.xp;
            }
            mulx(&mut f.rem, g, 75);
            f.rem ^= b as u128;
            let z = t + 1 >= f.n as u64 && f.rem == 0;
            f.zero[(t & mask) as usize] = z;
            if z {
                self.parity_hits += 1;
            }
            let r = if self.burst_bits > 7500 { f.n } else { f.r };
            if t + 1 < (f.n + r) as u64
                || t + 1 - f.last_found < f.n as u64
                || !f.zero[((t - r as u64) & mask) as usize]
            {
                continue;
            }
            let s0 = t + 1 - (f.n + r) as u64;
            let w: Vec<u8> = (0..(f.n + r) as u64)
                .map(|j| self.hist[((s0 + j) & mask) as usize])
                .collect();
            if let Some(tg) = decode_window(&w, f.lng) {
                self.last = tg;
                f.last_found = t + 1;
                found = true;
            }
        }
        found
    }
}
