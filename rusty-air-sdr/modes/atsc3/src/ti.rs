// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 time interleaving (A/322 7.1): the convolutional time interleaver (CTI) both ways, and the cell and
//! twisted block interleavers of the hybrid time interleaver (HTI, intra-subframe). After `core/src/atsc3/atsc3_ti.cpp`.

use crate::util::{C32, bb_scramble_sequence, c32};
use std::collections::VecDeque;

/// L1D_plp_CTI_depth (Table 9.24) to rows; `extended`: L1D_plp_TI_extended_interleaving.
pub fn cti_rows(code: u32, extended: bool) -> usize {
    if extended {
        match code {
            2 => 1254,
            3 => 1448,
            _ => 0,
        }
    } else {
        [512, 724, 887, 1024]
            .get(code as usize)
            .copied()
            .unwrap_or(0)
    }
}

/// The interleaver: line k holds k cells, initially a PRBS sequence mapped with the PLP's constellation.
pub struct CtiInterleaver {
    rows: usize,
    row: usize,
    lines: Vec<VecDeque<C32>>,
}

impl CtiInterleaver {
    pub fn new(rows: usize, eta: usize, cons: &[C32], start_row: usize) -> Self {
        let rows = rows.max(1);
        let need = rows * (rows - 1) / 2;
        let bits = bb_scramble_sequence(need * eta);
        let mut lines = vec![VecDeque::new(); rows];
        let mut q = 0;
        for (k, line) in lines.iter_mut().enumerate().skip(1) {
            for _ in 0..k {
                let mut label = 0usize;
                for b in 0..eta {
                    label = (label << 1) | bits[q * eta + b] as usize;
                }
                line.push_front(cons.get(label).copied().unwrap_or(c32(0.0, 0.0)));
                q += 1;
            }
        }
        CtiInterleaver {
            rows,
            row: start_row % rows,
            lines,
        }
    }
    pub fn push(&mut self, x: C32) -> C32 {
        let mut out = x;
        if self.row > 0 {
            let l = &mut self.lines[self.row];
            out = l.pop_front().unwrap_or(x);
            l.push_back(x);
        }
        self.row = (self.row + 1) % self.rows;
        out
    }
}

/// The de-interleaver: line k holds rows - 1 - k cells.
pub struct CtiDeinterleaver {
    rows: usize,
    row: usize,
    lines: Vec<VecDeque<C32>>,
}

impl CtiDeinterleaver {
    pub fn new(rows: usize, start_row: usize) -> Self {
        let rows = rows.max(1);
        CtiDeinterleaver {
            rows,
            row: start_row % rows,
            lines: (0..rows)
                .map(|k| VecDeque::from(vec![c32(0.0, 0.0); rows - 1 - k]))
                .collect(),
        }
    }
    pub fn rows(&self) -> usize {
        self.rows
    }
    pub fn row(&self) -> usize {
        self.row
    }
    pub fn latency(&self) -> usize {
        self.rows * (self.rows - 1)
    }
    pub fn push(&mut self, x: C32) -> C32 {
        let l = &mut self.lines[self.row];
        let out = if let Some(v) = l.pop_front() {
            l.push_back(x);
            v
        } else {
            x
        };
        self.row = (self.row + 1) % self.rows;
        out
    }
}

fn log2ceil(n: usize) -> usize {
    let mut b = 0;
    while (1usize << b) < n {
        b += 1;
    }
    b
}

/// L_r(q) of the HTI cell interleaver for FEC block r.
pub fn hti_cell_permutation(cells: usize, r: usize) -> Vec<usize> {
    let nr = log2ceil(cells).max(2);
    let mut l0 = Vec::with_capacity(cells);
    let mut lo: u32 = 0;
    for i in 0..1usize << nr {
        if i == 2 {
            lo = 1;
        } else if i > 2 {
            let fb = match nr {
                11 => lo ^ (lo >> 3),
                12 => lo ^ (lo >> 2),
                13 => lo ^ (lo >> 1) ^ (lo >> 4) ^ (lo >> 6),
                14 => lo ^ (lo >> 1) ^ (lo >> 4) ^ (lo >> 5) ^ (lo >> 9) ^ (lo >> 11),
                _ => lo ^ (lo >> 1) ^ (lo >> 2) ^ (lo >> 12),
            } & 1;
            lo = (lo >> 1) | (fb << (nr - 2));
        }
        let v = (((i & 1) as u32) << (nr - 1)) | lo;
        if (v as usize) < cells {
            l0.push(v as usize);
        }
    }
    let (mut k, mut p) = (0usize, 0usize);
    for _ in 0..=r {
        p = cells;
        while p >= cells {
            let mut v = 0usize;
            for j in 0..nr {
                v |= ((k >> j) & 1) << (nr - 1 - j);
            }
            p = v;
            k += 1;
        }
    }
    if l0.len() != cells {
        return (0..cells).collect();
    }
    l0.iter().map(|&v| (v + p) % cells).collect()
}

fn hti_twisted_read_order(nr: usize, n_fec: usize, n_max: usize) -> Vec<usize> {
    let n_max = n_max.max(n_fec).max(1);
    let n_virtual = n_max - n_fec;
    let mut order = Vec::with_capacity(n_fec * nr);
    for i in 0..nr * n_max {
        let rr = i % nr;
        let t = rr % n_max;
        let c = (t + i / nr) % n_max;
        let theta = nr * c + rr;
        if theta >= n_virtual * nr {
            order.push(theta - n_virtual * nr);
        }
    }
    order
}

/// HTI: FEC blocks of one TI block in, interleaved cells out.
pub fn hti_interleave(x: &[C32], cells: usize, n_fec: usize, n_max: usize, ci: bool) -> Vec<C32> {
    let mut y = x.to_vec();
    if ci {
        for r in 0..n_fec {
            let perm = hti_cell_permutation(cells, r);
            for q in 0..cells {
                y[r * cells + q] = x[r * cells + perm[q]];
            }
        }
    }
    hti_twisted_read_order(cells, n_fec, n_max)
        .iter()
        .map(|&o| y.get(o).copied().unwrap_or(c32(0.0, 0.0)))
        .collect()
}

/// The reverse of [`hti_interleave`].
pub fn hti_deinterleave(x: &[C32], cells: usize, n_fec: usize, n_max: usize, ci: bool) -> Vec<C32> {
    let order = hti_twisted_read_order(cells, n_fec, n_max);
    let mut y = vec![c32(0.0, 0.0); order.len()];
    for (i, &o) in order.iter().enumerate() {
        if let Some(v) = x.get(i) {
            y[o] = *v;
        }
    }
    if !ci {
        return y;
    }
    let mut out = y.clone();
    for r in 0..n_fec {
        let perm = hti_cell_permutation(cells, r);
        for q in 0..cells {
            out[r * cells + perm[q]] = y[r * cells + q];
        }
    }
    out
}

/// FEC blocks in TI block s (A/322 7.1.5.1).
pub fn hti_blocks_in_ti_block(n_fec_if: usize, n_ti: usize, s: usize) -> usize {
    if n_ti <= 1 {
        return n_fec_if;
    }
    let (base, rem) = (n_fec_if / n_ti, n_fec_if % n_ti);
    if s < n_ti - rem { base } else { base + 1 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cti_round_trip() {
        let rows = 16;
        let cons = crate::bicm::qpsk_points();
        let mut i = CtiInterleaver::new(rows, 2, &cons, 5);
        let mut d = CtiDeinterleaver::new(rows, 5);
        let lat = d.latency();
        let x: Vec<C32> = (0..2000).map(|k| c32(k as f32, 0.0)).collect();
        let y: Vec<C32> = x.iter().map(|&v| d.push(i.push(v))).collect();
        assert_eq!(&y[lat..], &x[..2000 - lat]);
    }

    #[test]
    fn hti_round_trip() {
        let cells = 3240;
        let x: Vec<C32> = (0..cells * 3).map(|k| c32(k as f32, 1.0)).collect();
        let y = hti_interleave(&x, cells, 3, 4, true);
        assert_eq!(hti_deinterleave(&y, cells, 3, 4, true), x);
    }
}
