// SPDX-License-Identifier: BSD-2-Clause AND MIT AND GPL-3.0-or-later
// CATS LDPC decoder (port of core/src/cats/cats_ldpc.cpp): the CCSDS TC128/TC256/TC512 and TM2048/TM8192 (rate 1/2) sparse parity
// checks, expanded at first use, and a normalized min-sum decoder written for RustyAirSDR.
// The compact parity-check definitions (HI/HP prototypes, theta and phi constants) are taken from labrador-ldpc by Adam Greig
// (compact_parity_checks.rs, https://github.com/adamgreig/labrador-ldpc), which mirrors CCSDS 231.1-O-1 and 131.0-B.
// labrador-ldpc: Copyright 2017 Adam Greig. Permission is hereby granted, free of charge, to any person obtaining a copy of this
// software and associated documentation files (the "Software"), to deal in the Software without restriction, including without
// limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to
// permit persons to whom the Software is furnished to do so, subject to the following conditions: the above copyright notice and
// this permission notice shall be included in all copies or substantial portions of the Software. THE SOFTWARE IS PROVIDED "AS IS",
// WITHOUT WARRANTY OF ANY KIND; see the labrador-ldpc LICENSE for the full disclaimer.
// The generator matrices are in tables.rs (libCATS, BSD-2-Clause, credited there).
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors (the decoder)

//! LDPC decoding of the CATS codes: the parity checks built from the CCSDS prototypes, normalized min-sum.

use std::sync::OnceLock;

const HI: u8 = 1 << 6;
const HP: u8 = 2 << 6;
type Proto = [[[u8; 8]; 4]; 3];
#[rustfmt::skip]
const TC128: Proto = [
    [
        [0x40, 0x42, 0x4E, 0x46, 0x00, 0x40, 0x4D, 0x40],
        [0x46, 0x40, 0x40, 0x41, 0x40, 0x00, 0x40, 0x47],
        [0x44, 0x41, 0x40, 0x4E, 0x4B, 0x40, 0x00, 0x43],
        [0x40, 0x41, 0x49, 0x40, 0x4E, 0x41, 0x40, 0x00],
    ],
    [
        [0x47, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x4F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x4F, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x4D, 0x00, 0x00, 0x00, 0x00],
    ],
    [
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
    ],
];
#[rustfmt::skip]
const TC256: Proto = [
    [
        [0x40, 0x4F, 0x59, 0x40, 0x00, 0x54, 0x4C, 0x40],
        [0x5C, 0x40, 0x5D, 0x58, 0x40, 0x00, 0x41, 0x54],
        [0x48, 0x40, 0x40, 0x41, 0x5D, 0x40, 0x00, 0x55],
        [0x52, 0x5E, 0x40, 0x40, 0x59, 0x5A, 0x40, 0x00],
    ],
    [
        [0x5F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x5E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x5C, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x5E, 0x00, 0x00, 0x00, 0x00],
    ],
    [
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
    ],
];
#[rustfmt::skip]
const TC512: Proto = [
    [
        [0x40, 0x5E, 0x72, 0x59, 0x00, 0x6B, 0x7E, 0x40],
        [0x78, 0x40, 0x72, 0x57, 0x40, 0x00, 0x65, 0x5A],
        [0x50, 0x40, 0x40, 0x5B, 0x78, 0x40, 0x00, 0x6B],
        [0x63, 0x78, 0x7E, 0x40, 0x7A, 0x43, 0x40, 0x00],
    ],
    [
        [0x7F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x7D, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x77, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x4B, 0x00, 0x00, 0x00, 0x00],
    ],
    [
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
    ],
];
#[rustfmt::skip]
const TM_R12: Proto = [
    [
        [0x00, 0x00, 0x40, 0x00, 0x40, 0x00, 0x00, 0x00],
        [0x40, 0x40, 0x00, 0x40, 0x81, 0x00, 0x00, 0x00],
        [0x40, 0x84, 0x00, 0x86, 0x40, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
    ],
    [
        [0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x82, 0x00, 0x00, 0x00],
        [0x00, 0x85, 0x00, 0x87, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
    ],
    [
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x83, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
    ],
];
const THETA: [u8; 26] = [
    3, 0, 1, 2, 2, 3, 0, 1, 0, 1, 2, 0, 2, 3, 0, 1, 2, 0, 1, 2, 0, 1, 2, 1, 2, 3,
];
#[rustfmt::skip]
const PHI512: [[u16; 26]; 4] = [
    [16, 103, 105, 0, 50, 29, 115, 30, 92, 78, 70, 66, 39, 84, 79, 70, 29, 32, 45, 113, 86, 1, 42, 118, 33, 126],
    [0, 53, 74, 45, 47, 0, 59, 102, 25, 3, 88, 65, 62, 68, 91, 70, 115, 31, 121, 45, 56, 54, 108, 14, 30, 116],
    [0, 8, 119, 89, 31, 122, 1, 69, 92, 47, 11, 31, 19, 66, 49, 81, 96, 38, 83, 42, 58, 24, 25, 92, 38, 120],
    [0, 35, 97, 112, 64, 93, 99, 94, 103, 91, 3, 6, 39, 113, 92, 119, 74, 73, 116, 31, 127, 98, 23, 38, 18, 62],
];
#[rustfmt::skip]
const PHI2048: [[u16; 26]; 4] = [
    [108, 126, 238, 481, 96, 28, 59, 225, 323, 28, 386, 305, 34, 510, 147, 199, 347, 391, 165, 414, 97, 158, 86, 168, 506, 489],
    [0, 375, 436, 350, 260, 84, 318, 382, 169, 213, 67, 313, 242, 188, 1, 306, 397, 80, 33, 7, 447, 336, 424, 134, 152, 492],
    [0, 219, 16, 263, 415, 403, 184, 279, 198, 307, 432, 240, 454, 294, 479, 289, 373, 104, 141, 270, 439, 333, 399, 14, 277, 412],
    [0, 312, 503, 388, 48, 7, 185, 328, 254, 202, 285, 11, 168, 127, 8, 437, 475, 85, 419, 459, 468, 209, 311, 211, 510, 320],
];

struct Spec {
    m: usize,
    cols: usize,
    rows: usize,
    /// Data bits.
    pub k: usize,
    /// Code bits with the punctured ones (TM codes).
    pub n_tot: usize,
    proto: &'static Proto,
    phi: Option<&'static [[u16; 26]; 4]>,
}

const SPECS: [Spec; 5] = [
    Spec {
        m: 16,
        cols: 8,
        rows: 4,
        k: 64,
        n_tot: 128,
        proto: &TC128,
        phi: None,
    },
    Spec {
        m: 32,
        cols: 8,
        rows: 4,
        k: 128,
        n_tot: 256,
        proto: &TC256,
        phi: None,
    },
    Spec {
        m: 64,
        cols: 8,
        rows: 4,
        k: 256,
        n_tot: 512,
        proto: &TC512,
        phi: None,
    },
    Spec {
        m: 512,
        cols: 5,
        rows: 3,
        k: 1024,
        n_tot: 2560,
        proto: &TM_R12,
        phi: Some(&PHI512),
    },
    Spec {
        m: 2048,
        cols: 5,
        rows: 3,
        k: 4096,
        n_tot: 10240,
        proto: &TM_R12,
        phi: Some(&PHI2048),
    },
];

/// Code `id` (0 TC128, 1 TC256, 2 TC512, 3 TM2048, 4 TM8192): (data bits, decoder input length).
pub fn dims(id: usize) -> (usize, usize) {
    let s = &SPECS[id.min(4)];
    (s.k, s.n_tot)
}

/// The sparse parity-check matrix in two views: checks -> variables, variables -> edges.
struct Graph {
    nv: usize,
    nc: usize,
    row_start: Vec<usize>,
    col: Vec<usize>,
    var_start: Vec<usize>,
    var_edge: Vec<usize>,
}

fn build(id: usize) -> Graph {
    let sp = &SPECS[id];
    let m = sp.m;
    let lg = (m as f64 / 4.0).log2().round() as usize;
    let nv = sp.cols * m;
    let nc = sp.rows * m;
    let mut rows: Vec<Vec<usize>> = vec![Vec::new(); nc];
    for r in 0..sp.rows {
        for c in 0..sp.cols {
            for s in 0..3 {
                let v = sp.proto[s][r][c];
                if v == 0 {
                    continue;
                }
                let val = usize::from(v & 0x3F);
                for chk in 0..m {
                    let var = if v & 0xC0 == HI {
                        c * m + ((chk + val) & (m - 1))
                    } else if v & 0xC0 == HP {
                        let Some(phi) = sp.phi else { continue };
                        let q = chk >> lg;
                        c * m
                            + (((usize::from(THETA[val]) + q) % 4) << lg)
                            + ((usize::from(phi[q][val]) + chk) & (m / 4 - 1))
                    } else {
                        continue;
                    };
                    rows[r * m + chk].push(var);
                }
            }
        }
    }
    let mut g = Graph {
        nv,
        nc,
        row_start: vec![0],
        col: Vec::new(),
        var_start: Vec::new(),
        var_edge: Vec::new(),
    };
    for r in rows.iter_mut() {
        r.sort_unstable();
        let mut i = 0;
        while i < r.len() {
            if i + 1 < r.len() && r[i] == r[i + 1] {
                i += 2; // two edges to the same variable add to zero
                continue;
            }
            g.col.push(r[i]);
            i += 1;
        }
        g.row_start.push(g.col.len());
    }
    let mut cnt = vec![0usize; nv + 1];
    for &v in &g.col {
        cnt[v + 1] += 1;
    }
    for i in 0..nv {
        cnt[i + 1] += cnt[i];
    }
    let mut fill: Vec<usize> = cnt[..nv].to_vec();
    g.var_edge = vec![0; g.col.len()];
    for (e, &v) in g.col.iter().enumerate() {
        g.var_edge[fill[v]] = e;
        fill[v] += 1;
    }
    g.var_start = cnt;
    g
}

fn graph(id: usize) -> &'static Graph {
    static G: [OnceLock<Graph>; 5] = [const { OnceLock::new() }; 5];
    G[id].get_or_init(|| build(id))
}

/// Normalized min-sum decoding: `llr` (positive = bit 1, `dims(id).1` values) -> the data bits as bytes (MSB first); the second
/// value is true when every parity check holds.
pub fn decode(id: usize, llr: &[f32], max_iter: usize) -> (Vec<u8>, bool) {
    if id > 4 {
        return (Vec::new(), false);
    }
    let sp = &SPECS[id];
    let g = graph(id);
    if llr.len() < sp.n_tot {
        return (vec![0; sp.k / 8], false);
    }
    // inside the decoder a positive value means bit 0
    let ch: Vec<f32> = (0..g.nv)
        .map(|i| if llr[i].is_finite() { -llr[i] } else { 0.0 })
        .collect();
    let mut v2c: Vec<f32> = g.col.iter().map(|&c| ch[c]).collect();
    let mut c2v = vec![0f32; g.col.len()];
    let mut post = ch.clone();
    let syndrome_ok = |post: &[f32]| {
        (0..g.nc).all(|c| {
            let mut p = false;
            for e in g.row_start[c]..g.row_start[c + 1] {
                p ^= post[g.col[e]] < 0.0;
            }
            !p
        })
    };
    let mut ok = syndrome_ok(&post);
    const ALPHA: f32 = 0.8;
    let mut it = 0;
    while it < max_iter && !ok {
        for c in 0..g.nc {
            let (a, b) = (g.row_start[c], g.row_start[c + 1]);
            let (mut m1, mut m2, mut i1, mut neg) = (f32::MAX, f32::MAX, usize::MAX, false);
            for e in a..b {
                let v = v2c[e];
                let av = v.abs();
                neg ^= v < 0.0;
                if av < m1 {
                    m2 = m1;
                    m1 = av;
                    i1 = e;
                } else if av < m2 {
                    m2 = av;
                }
            }
            for e in a..b {
                let m = if e == i1 { m2 } else { m1 } * ALPHA;
                c2v[e] = if (v2c[e] < 0.0) != neg { -m } else { m };
            }
        }
        for v in 0..g.nv {
            let mut s = ch[v];
            for j in g.var_start[v]..g.var_start[v + 1] {
                s += c2v[g.var_edge[j]];
            }
            post[v] = s;
            for j in g.var_start[v]..g.var_start[v + 1] {
                let e = g.var_edge[j];
                v2c[e] = (s - c2v[e]).clamp(-100.0, 100.0);
            }
        }
        ok = syndrome_ok(&post);
        it += 1;
    }
    let mut data = vec![0u8; sp.k / 8];
    for i in 0..sp.k {
        if post[i] < 0.0 {
            data[i / 8] |= 0x80 >> (i % 8);
        }
    }
    (data, ok)
}
