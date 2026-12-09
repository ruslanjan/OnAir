// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the scrambler, the code
// polynomials, the puncture patterns and the interleaver equations come from src/decode.c, the check sums from src/frame.c and
// src/pids.c. The Viterbi decoder and the Reed-Solomon code are OnAir's own. Port of `core/src/hdr/hdr_fec.cpp`.

use super::*;

// ---------------------------------------------------------------- interleavers

pub(super) const PM_V: [usize; 20] = [
    10, 2, 18, 6, 14, 8, 16, 0, 12, 4, 11, 3, 19, 7, 15, 9, 17, 1, 13, 5,
];

pub const BL_DELAY: [usize; 3] = [2, 1, 5];
pub const ML_DELAY: [usize; 3] = [11, 6, 7];
pub const BU_DELAY: [usize; 3] = [10, 8, 9];
pub const MU_DELAY: [usize; 3] = [4, 3, 0];
pub const EL_DELAY: [usize; 2] = [0, 1];
pub const EU_DELAY: [usize; 4] = [2, 3, 5, 4];
pub const PIDS_IL_DELAY: [usize; 12] = [0, 1, 12, 13, 6, 5, 18, 17, 11, 7, 23, 19];
pub const PIDS_IU_DELAY: [usize; 12] = [2, 4, 14, 16, 3, 8, 15, 20, 9, 10, 21, 22];

/// nrsc5 interleaver_i: where the i-th transmitted P1 bit goes in the 16 x 32 x 720 matrix of an FM L1 frame.
pub fn fm_p1_pos() -> &'static [u32] {
    static V: OnceLock<Vec<u32>> = OnceLock::new();
    V.get_or_init(|| {
        let (j, b, c) = (20, 16, 36);
        (0..P1_ENC_FM)
            .map(|i| {
                let part = PM_V[i % 20];
                let block = ((i / j) + part * 7) % b;
                let k = i / (j * b);
                let row = (k * 11) % 32;
                let col = (k * 11 + k / (32 * 9)) % c;
                ((block * 32 + row) * (j * c) + part * c + col) as u32
            })
            .collect()
    })
}

/// nrsc5 interleaver_ii: the position within a block of the i-th of the 200 PIDS bits.
pub fn fm_pids_pos() -> &'static [u32] {
    static V: OnceLock<Vec<u32>> = OnceLock::new();
    V.get_or_init(|| {
        let (j, b, c, bn) = (20, 16, 36, PIDS_ENC_FM);
        (0..bn)
            .map(|i| {
                let part = PM_V[i % 20];
                let k = ((i / j) % (bn / j)) + (P1_ENC_FM / (j * b));
                let row = (k * 11) % 32;
                let col = (k * 11 + k / (32 * 9)) % c;
                (row * (j * c) + part * c + col) as u32
            })
            .collect()
    })
}

pub(super) fn px_n(frame_len: usize) -> usize {
    if frame_len == P3_LEN_MP3 {
        147_456
    } else {
        73_728
    }
}

/// nrsc5 interleaver_iv positions.
pub(super) fn px_pos(frame_len: usize) -> &'static [u32] {
    static V2: OnceLock<Vec<u32>> = OnceLock::new();
    static V3: OnceLock<Vec<u32>> = OnceLock::new();
    let mp3 = frame_len == P3_LEN_MP3;
    let cell = if mp3 { &V3 } else { &V2 };
    cell.get_or_init(|| {
        let j = if mp3 { 4 } else { 2 };
        let (b, c) = (32usize, 36usize);
        let m = if mp3 { 2 } else { 4 };
        let n = px_n(frame_len);
        let bk_bits = 32 * c;
        let bk_adj = 32 * c - 1;
        let mut pt = [0usize; 4];
        (0..n)
            .map(|g| {
                let part = ((g + 2 * (m / 4)) / m) % j;
                let pti = pt[part];
                pt[part] += 1;
                let block = (pti + part * 7 - bk_adj * (pti / bk_bits)) % b;
                let row = ((11 * pti) % bk_bits) / c;
                let col = (pti * 11) % c;
                ((block * 32 + row) * (j * c) + part * c + col) as u32
            })
            .collect()
    })
}

/// FM extended hybrid P3 deinterleaver (nrsc5 interleaver_iv): every call carries 2 blocks.
#[derive(Default)]
pub struct PxDeinterleaver {
    pub(super) len: usize,
    pub(super) n: usize,
    pub(super) i: usize,
    pub(super) ready: bool,
    pub(super) mem: Vec<f32>,
}

impl PxDeinterleaver {
    pub fn reset(&mut self, frame_len: usize) {
        self.len = frame_len;
        self.n = px_n(frame_len);
        self.i = 0;
        self.ready = false;
        self.mem = vec![0.0; self.n];
    }
    pub fn frame_len(&self) -> usize {
        self.len
    }
    /// 2 * len soft bits in, 3 * len depunctured values out; false until filled once.
    pub fn push(&mut self, input: &[f32], out: &mut Vec<f32>) -> bool {
        if self.len == 0 {
            return false;
        }
        let pos = px_pos(self.len);
        if self.i == self.n {
            self.i = 0;
            self.ready = true;
        }
        out.clear();
        out.resize(self.len * 3, 0.0);
        let mut o = 0;
        for &x in input.iter().take(2 * self.len) {
            if self.i >= self.n {
                self.i = 0;
                self.ready = true;
            }
            out[o] = self.mem[pos[self.i] as usize];
            o += 1;
            if o % 6 == 1 || o % 6 == 4 {
                out[o] = 0.0;
                o += 1;
            }
            self.mem[self.i] = x;
            self.i += 1;
        }
        self.ready
    }
}

/// The transmit side of [`PxDeinterleaver`].
#[derive(Default)]
pub struct PxInterleaver {
    pub(super) len: usize,
    pub(super) n: usize,
    pub(super) g: i64,
    pub(super) t: i64,
    pub(super) ring: Vec<u8>,
}

impl PxInterleaver {
    pub fn reset(&mut self, frame_len: usize) {
        self.len = frame_len;
        self.n = px_n(frame_len);
        self.g = 0;
        self.t = 0;
        self.ring = vec![0; 2 * self.n + 8 * frame_len];
    }
    pub fn wants_frame(&self) -> bool {
        self.g < self.t + 2 * self.len as i64 + self.n as i64
    }
    pub fn add_frame(&mut self, kept: &[u8]) {
        let pos = px_pos(self.len);
        let r = self.ring.len() as i64;
        let n = self.n as i64;
        for &bit in kept.iter().take(2 * self.len) {
            let e = self.g / n;
            let g = self.g % n;
            let k = pos[g as usize] as i64;
            let w = (if k < g { e } else { e - 1 }) * n + k;
            if w >= self.t {
                self.ring[(w % r) as usize] = bit;
            }
            self.g += 1;
        }
    }
    pub fn call(&mut self, out: &mut [u8]) {
        let r = self.ring.len() as i64;
        for o in out.iter_mut().take(2 * self.len) {
            let c = &mut self.ring[(self.t % r) as usize];
            *o = *c;
            *c = 0;
            self.t += 1;
        }
    }
}

/// AM: matrix position (block * 32 + row) * 25 + column and the bit of the word.
#[derive(Debug, Clone, Copy)]
pub struct AmBit {
    pub elem: u32,
    pub bit: u8,
}

pub struct AmMaps {
    pub bl: Vec<AmBit>,
    pub ml: Vec<AmBit>,
    pub bu: Vec<AmBit>,
    pub mu: Vec<AmBit>,
    pub el: Vec<AmBit>,
    pub eu: Vec<AmBit>,
    pub pids_row_l: Vec<usize>,
    pub pids_bit_l: Vec<usize>,
    pub pids_row_u: Vec<usize>,
    pub pids_bit_u: Vec<usize>,
    pub train_row: [Vec<usize>; AM_COLS],
}

/// nrsc5 interleaver_ma1() and decode_process_pids_am() (1012s section 10.4).
pub fn am_maps() -> &'static AmMaps {
    static M: OnceLock<AmMaps> = OnceLock::new();
    M.get_or_init(|| {
        let at = |b: usize, k: usize, p: usize| {
            let col = (9 * k) % 25;
            let row = (11 * col + 16 * (k / 25) + 11 * (k / 50)) % 32;
            AmBit {
                elem: ((b * 32 + row) * AM_COLS + col) as u32,
                bit: p as u8,
            }
        };
        let mut a = AmMaps {
            bl: Vec::with_capacity(18000),
            ml: Vec::with_capacity(18000),
            bu: Vec::with_capacity(18000),
            mu: Vec::with_capacity(18000),
            el: Vec::with_capacity(12000),
            eu: Vec::with_capacity(24000),
            pids_row_l: Vec::new(),
            pids_bit_l: Vec::new(),
            pids_row_u: Vec::new(),
            pids_bit_u: Vec::new(),
            train_row: Default::default(),
        };
        for n in 0..18000 {
            a.bl.push(at(n / 2250, (n + n / 750 + 1) % 750, n % 3));
            a.ml.push(at((3 * n + 3) % 8, (n + n / 3000 + 3) % 750, 3 + n % 3));
            a.bu.push(at(n / 2250, (n + n / 750) % 750, n % 3));
            a.mu.push(at((3 * n) % 8, (n + n / 3000 + 2) % 750, 3 + n % 3));
        }
        for n in 0..12000 {
            a.el.push(at((3 * n + n / 3000) % 8, (n + n / 6000) % 750, n % 2));
        }
        for n in 0..24000 {
            a.eu.push(at(
                (3 * n + n / 3000 + 2 * (n / 12000)) % 8,
                (n + n / 6000) % 750,
                n % 4,
            ));
        }
        for n in 0..120 {
            let p = n % 4;
            let k = (n + n / 60 + 11) % 30;
            a.pids_row_l.push((11 * (k + k / 15) + 3) % 32);
            a.pids_bit_l.push(p);
            let k = (n + n / 60) % 30;
            a.pids_row_u.push((11 * (k + k / 15) + 3) % 32);
            a.pids_bit_u.push(p);
        }
        for k in 750..800 {
            let col = (9 * k) % 25;
            let row = (11 * col + 16 * (k / 25) + 11 * (k / 50)) % 32;
            a.train_row[col].push(row);
        }
        a
    })
}
