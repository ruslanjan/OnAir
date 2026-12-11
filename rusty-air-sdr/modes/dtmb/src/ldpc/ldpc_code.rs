// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl LdpcCode {
    pub(super) fn new(r: Rate) -> LdpcCode {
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
    pub(super) fn plan_encoder(&mut self) {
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

    pub(super) fn run(&self, s: &[Bits], g: &[Bits], p: &mut Vec<Bits>, resid: &mut Vec<Bits>) {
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
