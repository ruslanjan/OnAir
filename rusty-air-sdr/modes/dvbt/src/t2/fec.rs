// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T2 data-path FEC and mapping, port of `core/src/t2/t2fec.cpp`: block sizes, the bit interleaver, the
//! constellations (rotated, with the cyclic Q delay) and their max-log demapper, the cell and time interleavers and
//! the baseband scrambler.
use super::bch::Bch;
use super::tables::*;
use rusty_air_sdr_core::Complex32;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// The FEC of a PLP.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct PlpFec {
    pub short: bool,
    /// PLP_COD: 0 1/2, 1 3/5, 2 2/3, 3 3/4, 4 4/5, 5 5/6, 6 1/3, 7 2/5.
    pub rate: u8,
    /// PLP_MOD: 0 QPSK, 1 16-QAM, 2 64-QAM, 3 256-QAM.
    pub modulation: u8,
    pub rotation: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FecDims {
    pub n_ldpc: usize,
    pub k_ldpc: usize,
    pub k_bch: usize,
    pub t: usize,
    pub bits_per_cell: usize,
    pub cells_per_block: usize,
    pub q: usize,
}

const NORMAL_K: [usize; 6] = [32400, 38880, 43200, 48600, 51840, 54000];
const NORMAL_KBCH: [usize; 6] = [32208, 38688, 43040, 48408, 51648, 53840];
const NORMAL_Q: [usize; 6] = [90, 72, 60, 45, 36, 30];
const NORMAL_T: [usize; 6] = [12, 12, 10, 12, 12, 10];
const SHORT_K: [usize; 8] = [7200, 9720, 10800, 11880, 12600, 13320, 5400, 6480];
const SHORT_KBCH: [usize; 8] = [7032, 9552, 10632, 11712, 12432, 13152, 5232, 6312];
const SHORT_Q: [usize; 8] = [25, 18, 15, 12, 10, 8, 30, 27];

pub fn rate_name(r: u8) -> &'static str {
    ["1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "1/3", "2/5"]
        .get(r as usize)
        .copied()
        .unwrap_or("?")
}

pub fn mod_name(m: u8) -> &'static str {
    ["QPSK", "16-QAM", "64-QAM", "256-QAM"]
        .get(m as usize)
        .copied()
        .unwrap_or("?")
}

pub fn dims(f: &PlpFec) -> Option<FecDims> {
    if f.modulation > 3 || f.rate > 7 || (!f.short && f.rate > 5) {
        return None;
    }
    let r = f.rate as usize;
    let mut d = if !f.short {
        FecDims {
            n_ldpc: 64800,
            k_ldpc: NORMAL_K[r],
            k_bch: NORMAL_KBCH[r],
            q: NORMAL_Q[r],
            t: NORMAL_T[r],
            ..Default::default()
        }
    } else {
        FecDims {
            n_ldpc: 16200,
            k_ldpc: SHORT_K[r],
            k_bch: SHORT_KBCH[r],
            q: SHORT_Q[r],
            t: 12,
            ..Default::default()
        }
    };
    d.bits_per_cell = 2 * (f.modulation as usize + 1);
    d.cells_per_block = d.n_ldpc / d.bits_per_cell;
    Some(d)
}

/// The BCH code of a PLP (built once).
pub fn bch_for(short: bool, t: usize) -> Option<Arc<Bch>> {
    static CACHE: OnceLock<Mutex<Vec<(bool, usize, Arc<Bch>)>>> = OnceLock::new();
    let c = CACHE.get_or_init(|| Mutex::new(Vec::new()));
    if let Ok(g) = c.lock()
        && let Some(e) = g.iter().find(|e| e.0 == short && e.1 == t)
    {
        return Some(e.2.clone());
    }
    let b = Arc::new(Bch::new(short, t)?);
    if let Ok(mut g) = c.lock() {
        g.push((short, t, b.clone()));
    }
    Some(b)
}

/// map[p] = the codeword bit carried by label bit p (p = cell * bits_per_cell + position, 0 = MSB).
pub fn bit_map(f: &PlpFec) -> Arc<Vec<u32>> {
    static CACHE: OnceLock<Mutex<HashMap<(bool, u8, u8), Arc<Vec<u32>>>>> = OnceLock::new();
    let c = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    let key = (f.short, f.rate, f.modulation);
    if let Ok(g) = c.lock()
        && let Some(v) = g.get(&key)
    {
        return v.clone();
    }
    let v = Arc::new(bit_map_compute(f));
    if let Ok(mut g) = c.lock() {
        g.insert(key, v.clone());
    }
    v
}

const ROT_DEG: [f64; 4] = [29.0, 16.8, 8.6, 3.576334375];

fn const_table(m: u8) -> (&'static [[i8; 2]], f64) {
    match m {
        0 => (&CONST_QPSK, 2f64.sqrt()),
        1 => (&CONST_QAM16, 10f64.sqrt()),
        2 => (&CONST_QAM64, 42f64.sqrt()),
        _ => (&CONST_QAM256, 170f64.sqrt()),
    }
}

/// A constellation point (unit mean power).
pub fn qam_point(m: u8, rotated: bool, label: usize) -> Complex32 {
    let (t, norm) = const_table(m);
    let [a, b] = t[label % t.len()];
    let (re, im) = (a as f64 / norm, b as f64 / norm);
    if !rotated {
        return Complex32::new(re as f32, im as f32);
    }
    let (s, c) = ROT_DEG[m as usize % 4].to_radians().sin_cos();
    Complex32::new((re * c - im * s) as f32, (re * s + im * c) as f32)
}

/// Cells of a block from labels (with the cyclic Q delay when rotated).
pub fn qam_map_block(f: &PlpFec, labels: &[u16], cells: &mut Vec<Complex32>) {
    let n = labels.len();
    cells.clear();
    for j in 0..n {
        let p = qam_point(f.modulation, f.rotation, labels[j] as usize);
        if f.rotation {
            let q = qam_point(f.modulation, true, labels[(j + n - 1) % n] as usize);
            cells.push(Complex32::new(p.re, q.im));
        } else {
            cells.push(p);
        }
    }
}

/// The separable axes of a square constellation: which label bits move I and Q, and the levels.
struct AxisMap {
    nb: usize,
    re_bits: Vec<usize>,
    im_bits: Vec<usize>,
    re_level: Vec<f32>,
    im_level: Vec<f32>,
    /// Per axis bit: the level indices with that bit 0 / 1.
    sets0: Vec<[u8; 8]>,
    sets1: Vec<[u8; 8]>,
}

#[inline(always)]
fn axis_llr<const L: usize, const NB: usize>(
    y: f32,
    w: f32,
    lev: &[f32; L],
    s0: &[[u8; 8]; NB],
    s1: &[[u8; 8]; NB],
    out: &mut [f32; 4],
) {
    // per axis bit b (0 = most significant): min distance over the levels with bit 1 minus over bit 0
    let mut d = [0f32; L];
    for i in 0..L {
        let e = y - lev[i];
        d[i] = e * e;
    }
    for b in 0..NB {
        let mut m0 = 1e30f32;
        let mut m1 = 1e30f32;
        for j in 0..L / 2 {
            m0 = m0.min(d[(s0[b][j] as usize) % L]);
            m1 = m1.min(d[(s1[b][j] as usize) % L]);
        }
        out[b] = w * (m1 - m0);
    }
}

/// Max-log demapping of a block; `n0` the noise variance per real dimension of each cell. With `map` the LLRs go to
/// their codeword positions (`llr[map[p]]`), else in label-bit order. Positive = 0.
pub fn qam_demap_block(
    f: &PlpFec,
    cells: &[Complex32],
    n0: &[f32],
    llr: &mut [f32],
    map: Option<&[u32]>,
) {
    let a = axis_map(f.modulation);
    let nb = a.nb;
    let m = 2 * nb;
    let n = cells.len().min(n0.len());
    if llr.len() < n * m {
        return;
    }
    match nb {
        1 => demap_generic::<2, 1>(f, a, cells, n0, n, llr, map),
        2 => demap_generic::<4, 2>(f, a, cells, n0, n, llr, map),
        3 => demap_generic::<8, 3>(f, a, cells, n0, n, llr, map),
        _ => demap_generic::<16, 4>(f, a, cells, n0, n, llr, map),
    }
}

// ---------------------------------------------------------------- cell / time interleaver
struct CiParams {
    cell: usize,
    degree: usize,
    logic: &'static [u32],
}

fn ci_params(f: &PlpFec) -> CiParams {
    const L11: [u32; 2] = [0, 3];
    const L12: [u32; 2] = [0, 2];
    const L13: [u32; 4] = [0, 1, 4, 6];
    const L14: [u32; 6] = [0, 1, 4, 5, 9, 11];
    const L15: [u32; 4] = [0, 1, 2, 12];
    let (cell, degree, logic): (usize, usize, &'static [u32]) = if !f.short {
        match f.modulation {
            0 => (32400, 15, &L15),
            1 => (16200, 14, &L14),
            2 => (10800, 14, &L14),
            _ => (8100, 13, &L13),
        }
    } else {
        match f.modulation {
            0 => (8100, 13, &L13),
            1 => (4050, 12, &L12),
            2 => (2700, 12, &L12),
            _ => (2025, 11, &L11),
        }
    };
    CiParams {
        cell,
        degree,
        logic,
    }
}

fn ci_permutation(f: &PlpFec) -> Arc<Vec<u32>> {
    static CACHE: OnceLock<Mutex<HashMap<(bool, u8), Arc<Vec<u32>>>>> = OnceLock::new();
    let c = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    let key = (f.short, f.modulation);
    if let Ok(g) = c.lock()
        && let Some(v) = g.get(&key)
    {
        return v.clone();
    }
    let p = ci_params(f);
    let max_states = 1usize << p.degree;
    let mask = (1u32 << (p.degree - 1)) - 1;
    let mut perm = Vec::with_capacity(p.cell);
    let mut lfsr = 0u32;
    for i in 0..max_states {
        if i < 2 {
            lfsr = 0;
        } else if i == 2 {
            lfsr = 1;
        } else {
            let mut r = 0;
            for &l in p.logic {
                r ^= (lfsr >> l) & 1;
            }
            lfsr &= mask;
            lfsr >>= 1;
            lfsr |= r << (p.degree - 2);
        }
        lfsr |= ((i % 2) as u32) << (p.degree - 1);
        if (lfsr as usize) < p.cell {
            perm.push(lfsr);
        }
    }
    let v = Arc::new(perm);
    if let Ok(mut g) = c.lock() {
        g.insert(key, v.clone());
    }
    v
}

fn ci_shifts(p: &CiParams, nb: usize) -> Vec<usize> {
    let mut sh = Vec::with_capacity(nb);
    let mut n = 0usize;
    for _ in 0..nb {
        let mut shift = p.cell;
        while shift >= p.cell {
            let mut temp = n;
            shift = 0;
            for _ in 0..p.degree {
                shift |= temp & 1;
                shift <<= 1;
                temp >>= 1;
            }
            n += 1;
        }
        sh.push(shift);
    }
    sh
}

fn ti_layout(blocks: usize, ti: usize) -> (usize, usize, usize, usize) {
    match blocks.checked_div(ti) {
        None => (1, 1, 0, blocks),
        Some(q) => (q, blocks.div_ceil(ti), blocks % ti, ti - blocks % ti),
    }
}

/// Cell and time interleaving of `blocks` FEC blocks in `ti` time-interleaver blocks (0: none).
pub fn cell_interleave<T: Copy + Default>(
    f: &PlpFec,
    blocks: usize,
    ti_blocks: usize,
    input: &[T],
    out: &mut Vec<T>,
) {
    let p = ci_params(f);
    let perm = ci_permutation(f);
    let (small, big, num_big, num_small) = ti_layout(blocks, ti_blocks);
    out.clear();
    if input.len() < blocks * p.cell || perm.len() != p.cell {
        return;
    }
    let mut ti = vec![T::default(); blocks * p.cell];
    let mut index = 0;
    let mut src = 0;
    for s in 0..num_small + num_big {
        let nb = if s < num_small { small } else { big };
        let sh = ci_shifts(&p, nb);
        for &shr in &sh {
            for w in 0..p.cell {
                ti[(perm[w] as usize + shr) % p.cell + index] = input[src];
                src += 1;
            }
            index += p.cell;
        }
    }
    if ti_blocks != 0 {
        let mut ti_index = 0;
        for s in 0..num_small + num_big {
            let nb = if s < num_small { small } else { big };
            let cols = 5 * nb;
            let rows = p.cell / 5;
            for k in 0..rows {
                for w in 0..cols {
                    out.push(ti[ti_index + rows * w + k]);
                }
            }
            ti_index += rows * cols;
        }
    } else {
        *out = ti;
    }
}

/// The inverse of [`cell_interleave`]. `buf` is a work buffer.
pub fn cell_deinterleave<T: Copy + Default>(
    f: &PlpFec,
    blocks: usize,
    ti_blocks: usize,
    input: &[T],
    out: &mut Vec<T>,
    buf: &mut Vec<T>,
) {
    let p = ci_params(f);
    let perm = ci_permutation(f);
    let (small, big, num_big, num_small) = ti_layout(blocks, ti_blocks);
    out.clear();
    let total = blocks * p.cell;
    if input.len() < total || perm.len() != p.cell {
        return;
    }
    buf.clear();
    buf.resize(total, T::default());
    if ti_blocks != 0 {
        let mut ti_index = 0;
        let mut inp = 0;
        for s in 0..num_small + num_big {
            let nb = if s < num_small { small } else { big };
            let cols = 5 * nb;
            let rows = p.cell / 5;
            let dst = &mut buf[ti_index..ti_index + rows * cols];
            let src = &input[inp..inp + rows * cols];
            for k in 0..rows {
                let row = &src[k * cols..(k + 1) * cols];
                for (w, &v) in row.iter().enumerate() {
                    dst[rows * w + k] = v;
                }
            }
            inp += rows * cols;
            ti_index += rows * cols;
        }
    } else {
        buf.copy_from_slice(&input[..total]);
    }
    out.reserve(total);
    let cell = p.cell;
    let mut index = 0;
    for s in 0..num_small + num_big {
        let nb = if s < num_small { small } else { big };
        for shr in ci_shifts(&p, nb) {
            let src = &buf[index..index + cell];
            out.extend(perm.iter().map(|&pm| {
                let mut j = pm as usize + shr;
                if j >= cell {
                    j -= cell;
                }
                src[j]
            }));
            index += cell;
        }
    }
}

/// The BB scrambler sequence (bits).
pub fn bb_randomiser() -> &'static [u8] {
    static R: OnceLock<Vec<u8>> = OnceLock::new();
    R.get_or_init(|| {
        let mut v = vec![0u8; 64800];
        let mut sr = 0x4A80u32;
        for x in v.iter_mut() {
            let b = (sr ^ (sr >> 1)) & 1;
            *x = b as u8;
            sr >>= 1;
            if b != 0 {
                sr |= 0x4000;
            }
        }
        v
    })
}

mod bit_map_compute;
use bit_map_compute::*;

#[cfg(test)]
mod tests;
