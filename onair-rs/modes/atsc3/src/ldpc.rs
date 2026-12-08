// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 LDPC codes (A/322 6.1.3 and Annex A), 16200 and 64800 bits. Type A (the low rates) has a dual-diagonal
//! part and an identity part, the parity bits of the first part interleaved; Type B is the accumulator chain of
//! DVB-S2. After `core/src/atsc3/atsc3_ldpc.cpp`: the encoder as there; the decoder is a layered normalised min-sum
//! on the check -> variable lists (one decoder for both types).

use crate::tables::{ldpc16::*, ldpc64::*};
use std::sync::{Arc, Mutex, OnceLock};

const TYPE_A16: [(usize, usize, usize, usize, usize); 4] = [
    (2, 3240, 10800, 9, 30),
    (3, 1080, 11880, 3, 33),
    (4, 1080, 10800, 3, 30),
    (5, 720, 10080, 2, 28),
];
const TYPE_A64: [(usize, usize, usize, usize, usize); 5] = [
    (2, 1800, 54360, 5, 151),
    (3, 1800, 50040, 5, 139),
    (4, 1800, 45720, 5, 127),
    (5, 1440, 41760, 4, 116),
    (7, 1080, 33480, 3, 93),
];
const QB16: [usize; 14] = [0, 0, 0, 0, 0, 0, 27, 24, 21, 18, 15, 12, 9, 6];
const QB64: [usize; 14] = [0, 0, 0, 0, 0, 0, 108, 0, 84, 72, 60, 48, 36, 24];

fn table(n: usize, rate15: usize) -> Option<(&'static [i32], &'static [i32])> {
    Some(match (n, rate15) {
        (16200, 2) => (&L16_ROWS2[..], &L16_LEN2[..]),
        (16200, 3) => (&L16_ROWS3[..], &L16_LEN3[..]),
        (16200, 4) => (&L16_ROWS4[..], &L16_LEN4[..]),
        (16200, 5) => (&L16_ROWS5[..], &L16_LEN5[..]),
        (16200, 6) => (&L16_ROWS6[..], &L16_LEN6[..]),
        (16200, 7) => (&L16_ROWS7[..], &L16_LEN7[..]),
        (16200, 8) => (&L16_ROWS8[..], &L16_LEN8[..]),
        (16200, 9) => (&L16_ROWS9[..], &L16_LEN9[..]),
        (16200, 10) => (&L16_ROWS10[..], &L16_LEN10[..]),
        (16200, 11) => (&L16_ROWS11[..], &L16_LEN11[..]),
        (16200, 12) => (&L16_ROWS12[..], &L16_LEN12[..]),
        (16200, 13) => (&L16_ROWS13[..], &L16_LEN13[..]),
        (64800, 2) => (&L64_ROWS2[..], &L64_LEN2[..]),
        (64800, 3) => (&L64_ROWS3[..], &L64_LEN3[..]),
        (64800, 4) => (&L64_ROWS4[..], &L64_LEN4[..]),
        (64800, 5) => (&L64_ROWS5[..], &L64_LEN5[..]),
        (64800, 6) => (&L64_ROWS6[..], &L64_LEN6[..]),
        (64800, 7) => (&L64_ROWS7[..], &L64_LEN7[..]),
        (64800, 8) => (&L64_ROWS8[..], &L64_LEN8[..]),
        (64800, 9) => (&L64_ROWS9[..], &L64_LEN9[..]),
        (64800, 10) => (&L64_ROWS10[..], &L64_LEN10[..]),
        (64800, 11) => (&L64_ROWS11[..], &L64_LEN11[..]),
        (64800, 12) => (&L64_ROWS12[..], &L64_LEN12[..]),
        (64800, 13) => (&L64_ROWS13[..], &L64_LEN13[..]),
        _ => return None,
    })
}

/// One code.
pub struct Ldpc {
    pub n: usize,
    pub k: usize,
    m: usize,
    type_a: bool,
    m1: usize,
    m2: usize,
    q1: usize,
    q2: usize,
    qb: usize,
    rows: Vec<Vec<u32>>,
    chk_start: Vec<u32>,
    pub(crate) chk_var: Vec<u32>,
}

/// Work buffers of the decoder.
#[derive(Default)]
pub struct LdpcWork {
    total: Vec<f32>,
    msg: Vec<f32>,
    v: Vec<f32>,
}

impl Ldpc {
    /// The code of `n` (16200 or 64800) bits and rate rate15 / 15, 2 <= rate15 <= 13.
    pub fn new(n: usize, rate15: usize) -> Option<Ldpc> {
        let (tab, lens) = table(n, rate15)?;
        let k = n / 15 * rate15;
        let m = n - k;
        let ta: &[(usize, usize, usize, usize, usize)] =
            if n == 16200 { &TYPE_A16 } else { &TYPE_A64 };
        let mut c = Ldpc {
            n,
            k,
            m,
            type_a: false,
            m1: 0,
            m2: 0,
            q1: 0,
            q2: 0,
            qb: 0,
            rows: Vec::new(),
            chk_start: Vec::new(),
            chk_var: Vec::new(),
        };
        if let Some(t) = ta.iter().find(|t| t.0 == rate15) {
            c.type_a = true;
            c.m1 = t.1;
            c.m2 = t.2;
            c.q1 = t.3;
            c.q2 = t.4;
        } else {
            c.qb = if n == 16200 {
                QB16[rate15]
            } else {
                QB64[rate15]
            };
            if c.qb == 0 {
                return None;
            }
        }
        let mut pos = 0usize;
        for &l in lens {
            let l = l as usize;
            let r: Vec<u32> = tab.get(pos..pos + l)?.iter().map(|&v| v as u32).collect();
            if r.iter().any(|&a| a as usize >= m) {
                return None;
            }
            c.rows.push(r);
            pos += l;
        }
        let need = if c.type_a { (k + c.m1) / 360 } else { k / 360 };
        if c.rows.len() != need {
            return None;
        }
        c.build_graph();
        Some(c)
    }

    pub fn type_a(&self) -> bool {
        self.type_a
    }
    /// Q of Type B codes (parity interleaver), 0 for Type A.
    pub fn type_b_q(&self) -> usize {
        self.qb
    }

    fn acc_addr(&self, x: usize, mm: usize) -> usize {
        if self.type_a {
            if x < self.m1 {
                (x + mm * self.q1) % self.m1
            } else {
                self.m1 + (x - self.m1 + mm * self.q2) % self.m2
            }
        } else {
            (x + mm * self.qb) % self.m
        }
    }

    /// `bits[..k]` in, `bits` extended to n (systematic, parity in the order of A/322 before any permutation).
    pub fn encode(&self, bits: &mut Vec<u8>) {
        bits.resize(self.n, 0);
        let (k, m) = (self.k, self.m);
        let mut p = vec![0u8; m];
        if self.type_a {
            let (m1, q1, q2) = (self.m1, self.q1, self.q2);
            for i in 0..k {
                if bits[i] & 1 != 0 {
                    for &x in &self.rows[i / 360] {
                        p[self.acc_addr(x as usize, i % 360)] ^= 1;
                    }
                }
            }
            for i in 1..m1 {
                p[i] ^= p[i - 1];
            }
            for s in 0..360 {
                for t in 0..q1 {
                    bits[k + 360 * t + s] = p[q1 * s + t];
                }
            }
            for u in 0..m1 {
                if bits[k + u] == 0 {
                    continue;
                }
                for &x in &self.rows[k / 360 + u / 360] {
                    p[self.acc_addr(x as usize, u % 360)] ^= 1;
                }
            }
            for s in 0..360 {
                for t in 0..q2 {
                    bits[k + m1 + 360 * t + s] = p[m1 + q2 * s + t];
                }
            }
        } else {
            for i in 0..k {
                if bits[i] & 1 != 0 {
                    for &x in &self.rows[i / 360] {
                        p[self.acc_addr(x as usize, i % 360)] ^= 1;
                    }
                }
            }
            for i in 1..m {
                p[i] ^= p[i - 1];
            }
            bits[k..].copy_from_slice(&p);
        }
    }

    fn build_graph(&mut self) {
        let (k, m) = (self.k, self.m);
        let mut chk: Vec<Vec<u32>> = vec![Vec::new(); m];
        if self.type_a {
            let (m1, m2, q1, q2) = (self.m1, self.m2, self.q1, self.q2);
            let var_chain = |i: usize| k + 360 * (i % q1) + i / q1;
            let var_id = |j: usize| k + m1 + 360 * (j % q2) + j / q2;
            for b in 0..k + m1 {
                for &x in &self.rows[b / 360] {
                    chk[self.acc_addr(x as usize, b % 360)].push(b as u32);
                }
            }
            for c in 0..m1 {
                chk[c].push(var_chain(c) as u32);
                if c > 0 {
                    chk[c].push(var_chain(c - 1) as u32);
                }
            }
            for j in 0..m2 {
                chk[m1 + j].push(var_id(j) as u32);
            }
        } else {
            for b in 0..k {
                for &x in &self.rows[b / 360] {
                    chk[self.acc_addr(x as usize, b % 360)].push(b as u32);
                }
            }
            for c in 0..m {
                chk[c].push((k + c) as u32);
                if c > 0 {
                    chk[c].push((k + c - 1) as u32);
                }
            }
        }
        // the checks in the order of the quasi-cyclic structure (c = r + j q): neighbouring checks read neighbouring
        // information bits, which keeps the decoder's reads in cache; a layered decoder may take the checks in any order
        let mut order: Vec<usize> = Vec::with_capacity(m);
        let mut by_q = |base: usize, len: usize, q: usize| {
            if q > 0 && len == q * 360 {
                for r in 0..q {
                    for j in 0..360 {
                        order.push(base + r + j * q);
                    }
                }
            } else {
                order.extend(base..base + len);
            }
        };
        if self.type_a {
            by_q(0, self.m1, self.q1);
            by_q(self.m1, self.m2, self.q2);
        } else {
            by_q(0, m, self.qb);
        }
        self.chk_start = Vec::with_capacity(m + 1);
        self.chk_start.push(0);
        for &o in &order {
            let c = &chk[o];
            self.chk_var.extend_from_slice(c);
            self.chk_start.push(self.chk_var.len() as u32);
        }
    }

    /// True when every parity check holds for the hard decisions `hard` (n bits).
    pub fn check(&self, hard: &[u8]) -> bool {
        if hard.len() < self.n {
            return false;
        }
        (0..self.m).all(|c| {
            let (s, e) = (self.chk_start[c] as usize, self.chk_start[c + 1] as usize);
            self.chk_var[s..e]
                .iter()
                .fold(0u8, |a, &v| a ^ hard[v as usize])
                == 0
        })
    }

    /// Layered normalised min-sum; `llr` > 0 means bit 0. Fills `hard` (n bits); returns the iterations taken when
    /// every check holds.
    pub fn decode(
        &self,
        llr: &[f32],
        max_iter: usize,
        alpha: f32,
        hard: &mut Vec<u8>,
        w: &mut LdpcWork,
    ) -> Option<usize> {
        hard.clear();
        hard.resize(self.n, 0);
        if llr.len() < self.n {
            return None;
        }
        w.total.clear();
        w.total.extend(llr[..self.n].iter().map(|&v| {
            if v.is_finite() {
                v.clamp(-1e4, 1e4)
            } else {
                0.0
            }
        }));
        w.msg.clear();
        w.msg.resize(self.chk_var.len(), 0.0);
        w.v.resize(256, 0.0);
        for (h, &t) in hard.iter_mut().zip(&w.total) {
            *h = (t < 0.0) as u8;
        }
        if self.check(hard) {
            return Some(0);
        }
        let total = &mut w.total;
        let msg = &mut w.msg;
        let vbuf = &mut w.v;
        for it in 1..=max_iter {
            // checks that held when they were processed (with the posteriors of that moment): when all of them did,
            // the full check below decides
            let mut unsatisfied = 0usize;
            for c in 0..self.m {
                let (s, e) = (self.chk_start[c] as usize, self.chk_start[c + 1] as usize);
                let vars = &self.chk_var[s..e];
                let m = &mut msg[s..e];
                let d = vars.len();
                if vbuf.len() < d {
                    vbuf.resize(d, 0.0);
                }
                let vb = &mut vbuf[..d];
                let mut min1 = f32::MAX;
                let mut min2 = f32::MAX;
                let mut idx = 0usize;
                let mut neg = false;
                for (j, ((&var, &mj), vj)) in
                    vars.iter().zip(m.iter()).zip(vb.iter_mut()).enumerate()
                {
                    let v = total[var as usize] - mj;
                    *vj = v;
                    let a = v.abs();
                    neg ^= v < 0.0;
                    let lt1 = a < min1;
                    min2 = if lt1 { min1 } else { min2.min(a) };
                    idx = if lt1 { j } else { idx };
                    min1 = min1.min(a);
                }
                let m1 = alpha * min1;
                let m2 = alpha * min2;
                let mut parity = false;
                for (j, ((&var, mj), &v)) in
                    vars.iter().zip(m.iter_mut()).zip(vb.iter()).enumerate()
                {
                    let mag = if j == idx { m2 } else { m1 };
                    let nm = if neg ^ (v < 0.0) { -mag } else { mag };
                    let t = v + nm;
                    total[var as usize] = t;
                    *mj = nm;
                    parity ^= t < 0.0;
                }
                unsatisfied += parity as usize;
            }
            if unsatisfied == 0 {
                for (h, &t) in hard.iter_mut().zip(total.iter()) {
                    *h = (t < 0.0) as u8;
                }
                if self.check(hard) {
                    return Some(it);
                }
            }
        }
        for (h, &t) in hard.iter_mut().zip(total.iter()) {
            *h = (t < 0.0) as u8;
        }
        None
    }
}

/// The code of a size and rate, built once (None for an undefined one).
pub fn ldpc_code(n: usize, rate15: usize) -> Option<Arc<Ldpc>> {
    type Cache = Mutex<Vec<(usize, usize, Option<Arc<Ldpc>>)>>;
    static CACHE: OnceLock<Cache> = OnceLock::new();
    let c = CACHE.get_or_init(|| Mutex::new(Vec::new()));
    if let Ok(g) = c.lock()
        && let Some(e) = g.iter().find(|e| e.0 == n && e.1 == rate15)
    {
        return e.2.clone();
    }
    let code = Ldpc::new(n, rate15).map(Arc::new);
    if let Ok(mut g) = c.lock() {
        g.push((n, rate15, code.clone()));
    }
    code
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Noise;

    #[test]
    fn every_code_encodes_and_decodes() {
        let mut w = LdpcWork::default();
        let mut nz = Noise::new(5);
        for n in [16200usize, 64800] {
            for r in 2..=13 {
                let c = ldpc_code(n, r).unwrap_or_else(|| panic!("code {n} {r}"));
                let mut bits: Vec<u8> = (0..c.k).map(|_| (nz.next_u64() & 1) as u8).collect();
                c.encode(&mut bits);
                assert!(c.check(&bits), "{n} {r}: encoder output fails the checks");
                // BPSK at a comfortable SNR
                let sigma = 0.5f32;
                let llr: Vec<f32> = bits
                    .iter()
                    .map(|&b| {
                        let x = if b == 0 { 1.0 } else { -1.0 } + sigma * nz.gauss();
                        2.0 * x / (sigma * sigma)
                    })
                    .collect();
                let mut hard = Vec::new();
                assert!(
                    c.decode(&llr, 50, 0.8, &mut hard, &mut w).is_some(),
                    "{n} {r}"
                );
                assert_eq!(hard, bits, "{n} {r}");
            }
        }
    }
}
