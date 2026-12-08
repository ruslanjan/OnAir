// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DTMB forward error correction: the quasi-cyclic LDPC codes (encoder and layered min-sum decoder), BCH(762,752), the scrambler,
//! the 4QAM-NR soft decoder and the convolutional interleaver.

use crate::defs::*;
use crate::ldpc_tables::{LDPC_04, LDPC_06, LDPC_08};
use std::sync::OnceLock;

/// A 127 bit block.
type Bits = u128;
const MASK: Bits = (1u128 << 127) - 1;
const Z: usize = LDPC_Z;

/// Result bit i = v bit (i + s) mod 127.
#[inline]
fn rotr(v: Bits, s: usize) -> Bits {
    if s == 0 {
        v
    } else {
        ((v >> s) | (v << (127 - s))) & MASK
    }
}

#[derive(Clone, Copy)]
struct Edge {
    col: usize,
    shift: usize,
}

/// One of the three LDPC codes.
pub struct LdpcCode {
    c: usize,
    e: usize,
    rows: Vec<Vec<Edge>>,
    edge_base: Vec<usize>,
    edges: usize,
    gap: Vec<usize>,
    order: Vec<(usize, usize)>,
    left: Vec<usize>,
    ainv: Vec<[u64; 6]>,
}

/// The shared code of a rate (built on first use).
pub fn ldpc_code(r: Rate) -> &'static LdpcCode {
    static C: OnceLock<[LdpcCode; 3]> = OnceLock::new();
    let c = C.get_or_init(|| {
        [
            LdpcCode::new(Rate::R04),
            LdpcCode::new(Rate::R06),
            LdpcCode::new(Rate::R08),
        ]
    });
    &c[r as usize]
}

impl LdpcCode {
    fn new(r: Rate) -> LdpcCode {
        let (tab, c): (&[(u8, u8, u8)], usize) = match r {
            Rate::R04 => (&LDPC_04, 35),
            Rate::R06 => (&LDPC_06, 23),
            Rate::R08 => (&LDPC_08, 11),
        };
        let mut rows = vec![Vec::new(); c];
        for &(row, col, shift) in tab {
            rows[row as usize].push(Edge {
                col: col as usize,
                shift: shift as usize,
            });
        }
        let mut edge_base = vec![0usize; c + 1];
        for i in 0..c {
            edge_base[i + 1] = edge_base[i] + rows[i].len();
        }
        let mut code = LdpcCode {
            c,
            e: 59 - c,
            rows,
            edge_base,
            edges: tab.len(),
            gap: Vec::new(),
            order: Vec::new(),
            left: Vec::new(),
            ainv: Vec::new(),
        };
        code.plan_encoder();
        code
    }

    pub fn info_bits(&self) -> usize {
        self.e * Z
    }

    /// Parity part D of H = [D | C]: an order in which each block row yields one new unknown block; the few that cannot be peeled
    /// (the gap) are solved at the end from the rows that were not used, with a small dense GF(2) inverse.
    fn plan_encoder(&mut self) {
        let c = self.c;
        let mut solved = vec![false; c];
        let mut used = vec![false; c];
        let mut n_solved = 0;
        while n_solved < c {
            let mut progress = true;
            while progress {
                progress = false;
                for r in 0..c {
                    if used[r] {
                        continue;
                    }
                    let mut unknown = 0;
                    let mut count = 0;
                    for e in &self.rows[r] {
                        if e.col < c && !solved[e.col] {
                            unknown = e.col;
                            count += 1;
                        }
                    }
                    if count == 1 {
                        solved[unknown] = true;
                        used[r] = true;
                        self.order.push((r, unknown));
                        n_solved += 1;
                        progress = true;
                    }
                }
            }
            if n_solved >= c {
                break;
            }
            let mut cnt = vec![0usize; c];
            for r in 0..c {
                if used[r] {
                    continue;
                }
                for e in &self.rows[r] {
                    if e.col < c && !solved[e.col] {
                        cnt[e.col] += 1;
                    }
                }
            }
            let mut best = usize::MAX;
            for j in 0..c {
                if !solved[j] && (best == usize::MAX || cnt[j] > cnt[best]) {
                    best = j;
                }
            }
            self.gap.push(best);
            solved[best] = true;
            n_solved += 1;
        }
        self.left = (0..c).filter(|&r| !used[r]).collect();
        let g = self.gap.len();
        assert!(
            self.left.len() == g && g * Z <= 384,
            "DTMB LDPC: encoder plan failed"
        );
        let bits_n = g * Z;
        let mut aug = vec![[0u64; 12]; bits_n];
        let zero_s = vec![0 as Bits; c];
        let mut gv = vec![0 as Bits; g];
        let mut p = Vec::new();
        let mut resid = Vec::new();
        for cj in 0..bits_n {
            gv.iter_mut().for_each(|x| *x = 0);
            gv[cj / Z] = 1u128 << (cj % Z);
            self.run(&zero_s, &gv, &mut p, &mut resid);
            for (li, &v) in resid.iter().enumerate() {
                for i in 0..Z {
                    if (v >> i) & 1 != 0 {
                        aug[li * Z + i][cj / 64] |= 1u64 << (cj % 64);
                    }
                }
            }
        }
        for (i, row) in aug.iter_mut().enumerate() {
            row[6 + i / 64] |= 1u64 << (i % 64);
        }
        for col in 0..bits_n {
            let piv = (col..bits_n).find(|&r| (aug[r][col / 64] >> (col % 64)) & 1 != 0);
            let piv = piv.expect("DTMB LDPC: gap matrix is singular");
            aug.swap(piv, col);
            let pr = aug[col];
            for (r, row) in aug.iter_mut().enumerate() {
                if r != col && (row[col / 64] >> (col % 64)) & 1 != 0 {
                    for w in 0..12 {
                        row[w] ^= pr[w];
                    }
                }
            }
        }
        self.ainv = aug
            .iter()
            .map(|r| [r[6], r[7], r[8], r[9], r[10], r[11]])
            .collect();
    }

    fn run(&self, s: &[Bits], g: &[Bits], p: &mut Vec<Bits>, resid: &mut Vec<Bits>) {
        let c = self.c;
        p.clear();
        p.resize(c, 0);
        for (i, &gi) in self.gap.iter().enumerate() {
            p[gi] = g[i];
        }
        for &(r, j) in &self.order {
            let mut acc = s[r];
            let mut sj = 0;
            for e in &self.rows[r] {
                if e.col >= c {
                    continue;
                }
                if e.col == j {
                    sj = e.shift;
                    continue;
                }
                acc ^= rotr(p[e.col], e.shift);
            }
            p[j] = rotr(acc, (Z - sj) % Z);
        }
        resid.clear();
        for &r in &self.left {
            let mut acc = s[r];
            for e in &self.rows[r] {
                if e.col < c {
                    acc ^= rotr(p[e.col], e.shift);
                }
            }
            resid.push(acc);
        }
    }

    /// Systematic encoding: `info` holds info_bits() bits (one per byte); returns the whole 7493 bit word (all parity bits, then
    /// the information).
    pub fn encode_full(&self, info: &[u8]) -> Vec<u8> {
        let c = self.c;
        let m: Vec<Bits> = (0..self.e)
            .map(|j| {
                let mut b: Bits = 0;
                for i in 0..Z {
                    if info[j * Z + i] & 1 != 0 {
                        b |= 1u128 << i;
                    }
                }
                b
            })
            .collect();
        let s: Vec<Bits> = (0..c)
            .map(|r| {
                let mut acc = 0;
                for e in &self.rows[r] {
                    if e.col >= c {
                        acc ^= rotr(m[e.col - c], e.shift);
                    }
                }
                acc
            })
            .collect();
        let gn = self.gap.len();
        let mut g = vec![0 as Bits; gn];
        let mut p = Vec::new();
        let mut resid = Vec::new();
        self.run(&s, &g, &mut p, &mut resid);
        let mut bvec = [0u64; 6];
        for (li, &v) in resid.iter().enumerate() {
            for i in 0..Z {
                if (v >> i) & 1 != 0 {
                    let ri = li * Z + i;
                    bvec[ri / 64] |= 1u64 << (ri % 64);
                }
            }
        }
        for (gi, gv) in g.iter_mut().enumerate() {
            let mut v: Bits = 0;
            for i in 0..Z {
                let row = &self.ainv[gi * Z + i];
                let mut acc = 0u64;
                for w in 0..6 {
                    acc ^= row[w] & bvec[w];
                }
                if acc.count_ones() & 1 != 0 {
                    v |= 1u128 << i;
                }
            }
            *gv = v;
        }
        self.run(&s, &g, &mut p, &mut resid);
        let mut word = Vec::with_capacity(LDPC_VARS);
        for v in 0..c * Z {
            word.push(((p[v / Z] >> (v % Z)) & 1) as u8);
        }
        word.extend_from_slice(&info[..self.e * Z]);
        word
    }

    /// The 7488 transmitted bits: the parity bits from the sixth on, then the information bits.
    pub fn encode(&self, info: &[u8]) -> Vec<u8> {
        let mut w = self.encode_full(info);
        w.drain(..5);
        w
    }

    /// Unsatisfied checks of a full 7493 bit word.
    pub fn syndrome_weight(&self, word: &[u8]) -> usize {
        let mut bad = 0;
        for r in 0..self.c {
            for i in 0..Z {
                let mut x = 0;
                for e in &self.rows[r] {
                    x ^= word[e.col * Z + (i + e.shift) % Z];
                }
                bad += (x & 1) as usize;
            }
        }
        bad
    }
}

/// Result of one LDPC decoding.
#[derive(Clone, Copy, Debug, Default)]
pub struct LdpcResult {
    pub ok: bool,
    pub iterations: u32,
}

const CLIP: f32 = 1000.0;
const L: usize = 128;

/// Layered normalised min-sum decoder; one per thread.
pub struct LdpcDecoder {
    code: &'static LdpcCode,
    lv: Vec<f32>,
    r: Vec<f32>,
    q: Vec<f32>,
    hard: [Bits; 59],
    have: u64,
}

impl LdpcDecoder {
    pub fn new(code: &'static LdpcCode) -> Self {
        let max_deg = code.rows.iter().map(|r| r.len()).max().unwrap_or(1);
        LdpcDecoder {
            code,
            lv: vec![0.0; 59 * L],
            r: vec![0.0; code.edges * L],
            q: vec![0.0; max_deg * L],
            hard: [0; 59],
            have: 0,
        }
    }

    fn hard_of(&mut self, col: usize) -> Bits {
        if (self.have >> col) & 1 == 0 {
            let u = &self.lv[col * L..col * L + Z];
            let mut w: Bits = 0;
            for (i, &x) in u.iter().enumerate() {
                w |= ((x < 0.0) as u128) << i;
            }
            self.hard[col] = w;
            self.have |= 1u64 << col;
        }
        self.hard[col]
    }

    /// Unsatisfied block rows (stops at the first with `stop_at_first`).
    fn checks(&mut self, stop_at_first: bool) -> usize {
        self.have = 0;
        let mut bad = 0;
        let code = self.code;
        for row in &code.rows {
            let mut acc: Bits = 0;
            for e in row {
                acc ^= rotr(self.hard_of(e.col), e.shift);
            }
            if acc != 0 {
                bad += 1;
                if stop_at_first {
                    break;
                }
            }
        }
        bad
    }

    fn syndrome_bits(&mut self) -> usize {
        self.have = 0;
        let code = self.code;
        let mut w = 0;
        for row in &code.rows {
            let mut acc: Bits = 0;
            for e in row {
                acc ^= rotr(self.hard_of(e.col), e.shift);
            }
            w += acc.count_ones() as usize;
        }
        w
    }

    fn emit(&self, info: &mut [u8]) {
        let c = self.code.c;
        for j in 0..self.code.e {
            let lv = &self.lv[(c + j) * L..];
            for i in 0..Z {
                info[j * Z + i] = (lv[i] < 0.0) as u8;
            }
        }
    }

    /// llr[0 .. 7488]: log-likelihood ratios of the transmitted bits, positive favours zero. `info` receives info_bits() bits.
    /// Stops at the first iteration whose parity checks all hold; plainly hopeless words are given up early.
    pub fn decode(
        &mut self,
        llr: &[f32],
        info: &mut [u8],
        max_iter: u32,
        alpha: f32,
    ) -> LdpcResult {
        let code = self.code;
        let (c, _e) = (code.c, code.e);
        let mut res = LdpcResult::default();
        if llr.len() < LDPC_SENT || info.len() < code.info_bits() {
            return res;
        }
        for col in 0..59 {
            let lv = &mut self.lv[col * L..col * L + L];
            for i in 0..Z {
                let v = col * Z + i;
                let x = if v < 5 { 0.0 } else { llr[v - 5] };
                lv[i] = if x.is_finite() {
                    x.clamp(-CLIP, CLIP)
                } else {
                    0.0
                };
            }
            lv[Z] = 0.0;
        }
        let zeros = llr[..LDPC_SENT]
            .iter()
            .filter(|&&x| x == 0.0 || !x.is_finite())
            .count();
        if zeros > LDPC_SENT / 3 {
            self.emit(info);
            res.iterations = 1;
            return res;
        }
        if self.checks(true) == 0 {
            res.ok = true;
            res.iterations = 1;
            self.emit(info);
            return res;
        }
        let mut min1 = [0f32; L];
        let mut min2 = [0f32; L];
        let mut sg = [0u32; L];
        for iter in 1..=max_iter {
            for row in 0..c {
                let edges = &code.rows[row];
                let deg = edges.len();
                let eb = code.edge_base[row];
                // gather the totals of the row's columns in check order
                for (b, ed) in edges.iter().enumerate() {
                    let sh = ed.shift;
                    let src = &self.lv[ed.col * L..ed.col * L + L];
                    let qb = &mut self.q[b * L..b * L + L];
                    qb[..Z - sh].copy_from_slice(&src[sh..Z]);
                    qb[Z - sh..Z].copy_from_slice(&src[..sh]);
                    qb[Z] = 0.0;
                }
                // pass 1: two smallest magnitudes and the sign product
                for b in 0..deg {
                    let qb = &self.q[b * L..b * L + L];
                    let ro = &self.r[(eb + b) * L..(eb + b) * L + L];
                    if b == 0 {
                        for i in 0..L {
                            let q = qb[i] - if iter == 1 { 0.0 } else { ro[i] };
                            min1[i] = q.abs();
                            min2[i] = f32::MAX;
                            sg[i] = q.to_bits() & 0x8000_0000;
                        }
                    } else {
                        for i in 0..L {
                            let q = qb[i] - if iter == 1 { 0.0 } else { ro[i] };
                            let a = q.abs();
                            min2[i] = min2[i].min(a.max(min1[i]));
                            min1[i] = min1[i].min(a);
                            sg[i] ^= q.to_bits() & 0x8000_0000;
                        }
                    }
                }
                // pass 2: new check messages and totals
                for (b, ed) in edges.iter().enumerate() {
                    let qb = &mut self.q[b * L..b * L + L];
                    let rn = &mut self.r[(eb + b) * L..(eb + b) * L + L];
                    for i in 0..L {
                        let q = qb[i] - if iter == 1 { 0.0 } else { rn[i] };
                        let a = q.abs();
                        let m = if a == min1[i] { min2[i] } else { min1[i] } * alpha;
                        let sign = sg[i] ^ (q.to_bits() & 0x8000_0000);
                        let v = f32::from_bits(m.to_bits() | sign);
                        rn[i] = v;
                        qb[i] = q + v;
                    }
                    let sh = ed.shift;
                    let lv = &mut self.lv[ed.col * L..ed.col * L + L];
                    for i in 0..Z - sh {
                        lv[i + sh] = qb[i].clamp(-CLIP, CLIP);
                    }
                    for i in Z - sh..Z {
                        lv[i + sh - Z] = qb[i].clamp(-CLIP, CLIP);
                    }
                }
            }
            let bad = self.checks(iter != 4 && iter < 12);
            res.iterations = iter;
            if bad == 0 {
                res.ok = true;
                break;
            }
            // words plainly not converging are given up early
            if iter == 4 || iter == 12 {
                let w = self.syndrome_bits();
                if w > if iter == 4 { c * Z / 4 } else { c * Z / 5 } {
                    break;
                }
            }
        }
        self.emit(info);
        res
    }
}

// ---------------------------------------------------------------- BCH(762,752)
const BCH_POLY: u32 = 0x409; // x^10 + x^3 + 1

fn bch_rem(bits: &[u8], extra_zeros: usize) -> u32 {
    let mut rem = 0u32;
    for i in 0..bits.len() + extra_zeros {
        rem = (rem << 1) | bits.get(i).map_or(0, |&b| (b & 1) as u32);
        if rem & 0x400 != 0 {
            rem ^= BCH_POLY;
        }
    }
    rem
}

fn bch_syndromes() -> &'static [i16; 1024] {
    static T: OnceLock<[i16; 1024]> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = [-1i16; 1024];
        // the syndrome of an error at position p is x^(761 - p) mod g
        let mut r = 1u32;
        for p in (0..BCH_N).rev() {
            t[r as usize] = p as i16;
            r <<= 1;
            if r & 0x400 != 0 {
                r ^= BCH_POLY;
            }
        }
        t
    })
}

/// Systematic: 752 message bits then 10 parity bits. One bit per byte.
pub fn bch_encode(msg: &[u8], word: &mut [u8]) {
    word[..BCH_K].copy_from_slice(&msg[..BCH_K]);
    let rem = bch_rem(&msg[..BCH_K], 10);
    for i in 0..10 {
        word[BCH_K + i] = ((rem >> (9 - i)) & 1) as u8;
    }
}

/// 0: clean, 1: one bit corrected in place, -1: not correctable.
pub fn bch_decode(word: &mut [u8]) -> i32 {
    let syn = bch_rem(&word[..BCH_N], 0);
    if syn == 0 {
        return 0;
    }
    let p = bch_syndromes()[syn as usize];
    if p < 0 {
        return -1;
    }
    word[p as usize] ^= 1;
    1
}

// ---------------------------------------------------------------- scrambler
/// PRBS of 1 + x^14 + x^15, restarted at the start of every signal frame's payload.
pub struct Scrambler {
    s: u32,
}

impl Default for Scrambler {
    fn default() -> Self {
        Scrambler { s: 0xA9 }
    }
}

impl Scrambler {
    pub fn reset(&mut self) {
        self.s = 0xA9;
    }
    pub fn next_bit(&mut self) -> u8 {
        let b = ((self.s >> 13) ^ (self.s >> 14)) & 1;
        self.s = ((self.s << 1) & 0x7FFF) | b;
        b as u8
    }
}

// ---------------------------------------------------------------- 4QAM-NR
/// Soft decoding of one block: 16 LLRs (x0 .. x7, y0 .. y7; positive favours zero) -> 8 LLRs of x0 .. x7 (max-log).
pub fn nr_soft_decode(l: &[f32], out: &mut [f32]) {
    let mut a_lo = [0f32; 16];
    let mut a_hi = [0f32; 16];
    let mut b_lo = [0f32; 16];
    let mut b_hi = [0f32; 16];
    for v in 1..16usize {
        let bit = v.trailing_zeros() as usize;
        let prev = v & (v - 1);
        a_lo[v] = a_lo[prev] + l[7 - bit];
        a_hi[v] = a_hi[prev] + l[7 - (bit + 4)];
        b_lo[v] = b_lo[prev] + l[15 - bit];
        b_hi[v] = b_hi[prev] + l[15 - (bit + 4)];
    }
    let mut cost = [0f32; 256];
    for h in 0..16 {
        for j in 0..16 {
            let v = h * 16 + j;
            let y = nr_parity(v as u8) as usize;
            cost[v] = a_hi[h] + a_lo[j] + b_hi[y >> 4] + b_lo[y & 15];
        }
    }
    let mut row_min = [f32::MAX; 16];
    let mut col_min = [f32::MAX; 16];
    for h in 0..16 {
        for j in 0..16 {
            let c = cost[h * 16 + j];
            row_min[j] = row_min[j].min(c);
            col_min[h] = col_min[h].min(c);
        }
    }
    for bit in 0..8 {
        let (src, sh) = if bit < 4 {
            (&row_min, bit)
        } else {
            (&col_min, bit - 4)
        };
        let mut m0 = f32::MAX;
        let mut m1 = f32::MAX;
        for (v, &c) in src.iter().enumerate() {
            if (v >> sh) & 1 != 0 {
                m1 = m1.min(c);
            } else {
                m0 = m0.min(c);
            }
        }
        out[7 - bit] = m1 - m0;
    }
}

// ---------------------------------------------------------------- convolutional interleaver
/// 52 branches, branch b holds b * M elements (the deinterleaver (51 - b) * M); the input is switched over the branches in turn.
pub struct ConvInterleaver<T: Copy + Default> {
    m: usize,
    base: Vec<usize>,
    len: Vec<usize>,
    pos: Vec<usize>,
    buf: Vec<T>,
    branch: usize,
}

impl<T: Copy + Default> ConvInterleaver<T> {
    pub fn new(m: usize, inverse: bool) -> Self {
        let mut base = vec![0; BRANCHES];
        let mut len = vec![0; BRANCHES];
        let mut total = 0;
        for b in 0..BRANCHES {
            len[b] = if inverse { BRANCHES - 1 - b } else { b } * m;
            base[b] = total;
            total += len[b];
        }
        ConvInterleaver {
            m,
            base,
            len,
            pos: vec![0; BRANCHES],
            buf: vec![T::default(); total],
            branch: 0,
        }
    }

    pub fn reset(&mut self, fill: T) {
        self.buf.iter_mut().for_each(|v| *v = fill);
        self.pos.iter_mut().for_each(|p| *p = 0);
        self.branch = 0;
    }

    /// Elements an element is delayed by after interleaving and deinterleaving: 51 * 52 * M.
    pub fn total_delay(&self) -> usize {
        (BRANCHES - 1) * BRANCHES * self.m
    }

    pub fn process(&mut self, input: &[T], out: &mut [T]) {
        for (i, o) in input.iter().zip(out.iter_mut()) {
            let b = self.branch;
            let len = self.len[b];
            if len == 0 {
                *o = *i;
            } else {
                let cell = &mut self.buf[self.base[b] + self.pos[b]];
                *o = *cell;
                *cell = *i;
                self.pos[b] += 1;
                if self.pos[b] == len {
                    self.pos[b] = 0;
                }
            }
            self.branch += 1;
            if self.branch == BRANCHES {
                self.branch = 0;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn prng(s: &mut u32) -> u32 {
        *s ^= *s << 13;
        *s ^= *s >> 17;
        *s ^= *s << 5;
        *s
    }

    #[test]
    fn ldpc_round_trip() {
        let mut s = 7u32;
        for r in [Rate::R04, Rate::R06, Rate::R08] {
            let code = ldpc_code(r);
            let info: Vec<u8> = (0..code.info_bits())
                .map(|_| (prng(&mut s) & 1) as u8)
                .collect();
            let w = code.encode_full(&info);
            assert_eq!(w.len(), LDPC_VARS);
            assert_eq!(code.syndrome_weight(&w), 0, "{r:?}");
            // noisy LLRs with a few wrong signs
            let sent = &w[5..];
            let llr: Vec<f32> = sent
                .iter()
                .map(|&b| {
                    let v = if b == 0 { 2.0 } else { -2.0 };
                    if prng(&mut s).is_multiple_of(50) {
                        -v * 0.5
                    } else {
                        v
                    }
                })
                .collect();
            let mut dec = LdpcDecoder::new(code);
            let mut out = vec![0u8; code.info_bits()];
            let res = dec.decode(&llr, &mut out, 50, 0.6);
            assert!(res.ok, "{r:?}");
            assert_eq!(out, info);
        }
    }

    #[test]
    fn bch_and_interleaver() {
        let mut s = 3u32;
        let msg: Vec<u8> = (0..BCH_K).map(|_| (prng(&mut s) & 1) as u8).collect();
        let mut w = vec![0u8; BCH_N];
        bch_encode(&msg, &mut w);
        assert_eq!(bch_decode(&mut w.clone()), 0);
        for p in [0, 100, 761] {
            let mut e = w.clone();
            e[p] ^= 1;
            assert_eq!(bch_decode(&mut e), 1);
            assert_eq!(e, w);
        }
        let mut il = ConvInterleaver::<u32>::new(2, false);
        let mut de = ConvInterleaver::<u32>::new(2, true);
        let d = il.total_delay();
        let x: Vec<u32> = (1..=(d as u32 + 500)).collect();
        let mut y = vec![0; x.len()];
        let mut z = vec![0; x.len()];
        il.process(&x, &mut y);
        de.process(&y, &mut z);
        assert_eq!(&z[d..], &x[..x.len() - d]);
        // NR decoding of a clean block
        let xb = 0x5Au8;
        let y = nr_parity(xb);
        let mut l = [0f32; 16];
        for i in 0..8 {
            l[i] = if (xb >> (7 - i)) & 1 != 0 { -1.0 } else { 1.0 };
            l[8 + i] = if (y >> (7 - i)) & 1 != 0 { -1.0 } else { 1.0 };
        }
        let mut o = [0f32; 8];
        nr_soft_decode(&l, &mut o);
        for i in 0..8 {
            assert_eq!(o[i] < 0.0, (xb >> (7 - i)) & 1 != 0);
        }
    }
}
