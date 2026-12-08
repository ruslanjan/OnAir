// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-C2 bit-interleaved coding and modulation of the PLPs (EN 302 769 clause 6), port of
//! `core/src/dvbc2/dvbc2_bicm.cpp`: the FEC dimensions, the LDPC codes (DVB-T2's for 2/3 .. 5/6 from
//! `onair-mode-dvbt`, DVB-S2's for 8/9 and 9/10), the BCH codes, the bit interleaver with the demultiplexer
//! (tables 6, 7 and 10) and the 16 to 4096-QAM mapping with its max-log demapper.

use super::ldpc_s2::{N9_10, S8_9};
use onair_core::Complex32;
use onair_mode_dvbt::t2::bch::Bch;
use onair_mode_dvbt::t2::fec::{bb_randomiser, bch_for};
use onair_mode_dvbt::t2::ldpc::{LdpcCode, LdpcWork, ldpc_custom, ldpc_for};
use onair_mode_dvbt::t2::tables::*;
use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// PLP_MOD 1 16-QAM .. 5 4096-QAM (0 = QPSK, the headers); PLP_COD 1 2/3, 2 3/4, 3 4/5, 4 5/6, 5 8/9 (16K) / 9/10 (64K).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Fec {
    /// PLP_FEC_TYPE: 0 = 16 200 bits, 1 = 64 800.
    pub fec_type: u8,
    pub modulation: u8,
    pub cod: u8,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Dims {
    pub n_ldpc: usize,
    pub k_ldpc: usize,
    pub k_bch: usize,
    pub t: usize,
    pub q: usize,
    pub bits_per_cell: usize,
    pub cells: usize,
}

const NORMAL_K: [usize; 6] = [0, 43200, 48600, 51840, 54000, 58320];
const NORMAL_KBCH: [usize; 6] = [0, 43040, 48408, 51648, 53840, 58192];
const NORMAL_T: [usize; 6] = [0, 10, 12, 12, 10, 8];
const SHORT_K: [usize; 6] = [0, 10800, 11880, 12600, 13320, 14400];
const SHORT_KBCH: [usize; 6] = [0, 10632, 11712, 12432, 13152, 14232];
const XFEC_SHORT: [usize; 8] = [900, 4050, 2700, 2025, 1620, 1350, 1158, 1013];
const XFEC_NORMAL: [usize; 8] = [900, 16200, 10800, 8100, 6480, 5400, 4629, 4050];

// 1024 / 4096-QAM column twist (tables 6, 7) and demultiplexer (table 10: d_i mod N_substreams -> e)
const TWIST_1024N: [usize; 20] = [
    0, 1, 3, 4, 5, 6, 6, 9, 13, 14, 14, 16, 21, 21, 23, 25, 25, 26, 28, 30,
];
const TWIST_1024S: [usize; 20] = [0, 0, 0, 2, 2, 2, 2, 2, 5, 5, 5, 5, 5, 7, 7, 7, 7, 8, 8, 10];
const TWIST_4096N: [usize; 12] = [0, 0, 2, 2, 3, 4, 4, 5, 5, 7, 8, 9];
const TWIST_4096S: [usize; 24] = [
    0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 7, 9, 9, 9, 10, 10, 10, 10, 10, 11,
];
const DEMUX_1024N: [usize; 20] = [
    8, 16, 7, 19, 4, 15, 3, 12, 0, 11, 10, 9, 13, 2, 14, 5, 17, 6, 18, 1,
];
const DEMUX_1024S: [usize; 20] = [
    8, 3, 7, 10, 19, 4, 9, 5, 17, 6, 14, 11, 2, 18, 16, 15, 0, 1, 13, 12,
];
const DEMUX_4096N: [usize; 12] = [8, 0, 6, 1, 4, 5, 2, 3, 7, 10, 11, 9];
const DEMUX_4096S: [usize; 24] = [
    10, 15, 4, 19, 21, 16, 23, 18, 11, 14, 22, 5, 6, 17, 13, 20, 1, 3, 9, 2, 7, 8, 12, 0,
];

pub fn dims(f: &Fec) -> Option<Dims> {
    if !(1..=5).contains(&f.modulation) || !(1..=5).contains(&f.cod) {
        return None;
    }
    let c = f.cod as usize;
    let (n, k, kb, t) = if f.fec_type != 0 {
        (64800, NORMAL_K[c], NORMAL_KBCH[c], NORMAL_T[c])
    } else {
        (16200, SHORT_K[c], SHORT_KBCH[c], 12)
    };
    let bpc = 2 * (f.modulation as usize + 1);
    Some(Dims {
        n_ldpc: n,
        k_ldpc: k,
        k_bch: kb,
        t,
        q: (n - k) / 360,
        bits_per_cell: bpc,
        cells: n / bpc,
    })
}

/// Tables 11(a) and 11(b).
pub fn mod_cod_valid(f: &Fec) -> bool {
    if !(1..=5).contains(&f.modulation) {
        return false;
    }
    match f.cod {
        1 => f.modulation == 2,
        2 => f.modulation == 3 || f.modulation == 4,
        3 => matches!(f.modulation, 1 | 2 | 5),
        4 => f.modulation >= 3,
        5 => true,
        _ => false,
    }
}

pub fn mod_name(m: u8) -> &'static str {
    [
        "QPSK", "16-QAM", "64-QAM", "256-QAM", "1024-QAM", "4096-QAM",
    ]
    .get(m as usize)
    .copied()
    .unwrap_or("reserved")
}

pub fn cod_name(fec_type: u8, cod: u8) -> &'static str {
    if cod == 5 && fec_type == 0 {
        return "8/9";
    }
    ["reserved", "2/3", "3/4", "4/5", "5/6", "9/10"]
        .get(cod as usize)
        .copied()
        .unwrap_or("reserved")
}

/// Table 16(b): cells of an XFECFrame (900 for PLP_MOD 0, the stuffing), 0 for the reserved values.
pub fn xfec_frame_cells(fec_type: u8, m: u8) -> usize {
    let t = if fec_type != 0 {
        &XFEC_NORMAL
    } else {
        &XFEC_SHORT
    };
    if m <= 5 { t[m as usize] } else { 0 }
}

fn bit_map_compute(f: &Fec) -> Vec<u32> {
    let Some(d) = dims(f) else { return Vec::new() };
    let (n, nbch, q) = (d.n_ldpc, d.k_ldpc, d.q);
    let mut tu: Vec<u32> = (0..n as u32).collect();
    for t in 0..q {
        for s in 0..360 {
            tu[nbch + 360 * t + s] = (nbch + q * s + t) as u32;
        }
    }
    let sh = f.fec_type == 0;
    let inv = |t: &[usize]| -> Vec<usize> {
        let mut v = vec![0; t.len()];
        for (i, &x) in t.iter().enumerate() {
            v[x] = i;
        }
        v
    };
    let to = |t: &[u16]| -> Vec<usize> { t.iter().map(|&v| v as usize).collect() };
    let (twist, mux): (Vec<usize>, Vec<usize>) = match f.modulation {
        1 => (to(if sh { &TWIST_16S } else { &TWIST_16N }), to(&MUX_16)),
        2 => (to(if sh { &TWIST_64S } else { &TWIST_64N }), to(&MUX_64)),
        3 if !sh => (
            to(&TWIST_256N),
            to(if f.cod == 1 { &MUX_256_23 } else { &MUX_256 }),
        ),
        3 => (to(&TWIST_256S), to(&MUX_256S)),
        4 => (
            if sh {
                TWIST_1024S.to_vec()
            } else {
                TWIST_1024N.to_vec()
            },
            inv(if sh { &DEMUX_1024S } else { &DEMUX_1024N }),
        ),
        _ => (
            if sh {
                TWIST_4096S.to_vec()
            } else {
                TWIST_4096N.to_vec()
            },
            inv(if sh { &DEMUX_4096S } else { &DEMUX_4096N }),
        ),
    };
    let cols = twist.len();
    let rows = n / cols;
    let mut tv = vec![0u32; n];
    let mut idx = 0;
    for col in 0..cols {
        let mut off = twist[col];
        for _ in 0..rows {
            tv[off + rows * col] = tu[idx];
            idx += 1;
            off = (off + 1) % rows;
        }
    }
    idx = 0;
    for j in 0..rows {
        for c in 0..cols {
            tu[idx] = tv[rows * c + j];
            idx += 1;
        }
    }
    let mut out = vec![0u32; n];
    let mut o = 0;
    for g in 0..n / cols {
        for e in 0..cols {
            out[o] = tu[g * cols + mux[e]];
            o += 1;
        }
    }
    out
}

/// map[p] = the codeword bit carried by label bit p (p = cell * bits_per_cell + position, 0 = the MSB).
pub fn bit_map(f: &Fec) -> Arc<Vec<u32>> {
    static CACHE: OnceLock<Mutex<HashMap<Fec, Arc<Vec<u32>>>>> = OnceLock::new();
    let c = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    if let Ok(g) = c.lock()
        && let Some(v) = g.get(f)
    {
        return v.clone();
    }
    let v = Arc::new(bit_map_compute(f));
    if let Ok(mut g) = c.lock() {
        g.insert(*f, v.clone());
    }
    v
}

fn gray_inverse(mut g: u32) -> u32 {
    let mut b = 0;
    while g != 0 {
        b ^= g;
        g >>= 1;
    }
    b
}

/// The unnormalised level of one axis: n bits, the first the sign (1 = negative), the rest the reflected Gray code of
/// the distance from the outermost point (tables 12).
pub fn axis_level(n: u32, bits: u32) -> f32 {
    let m = 1u32 << n;
    let sign = (bits >> (n - 1)) & 1;
    let rest = bits & ((1 << (n - 1)) - 1);
    let mag = (m - 1 - 2 * gray_inverse(rest)) as f32;
    if sign != 0 { -mag } else { mag }
}

fn axis_norm(n: u32) -> f32 {
    let m = (1u32 << n) as f32;
    1.0 / (2.0 * (m * m - 1.0) / 3.0).sqrt()
}

/// The normalised cell of a label (PLP_MOD 0 QPSK .. 5 4096-QAM): the even label bits (from the MSB) on the real
/// axis, the odd ones on the imaginary axis (table 13).
pub fn cell_point(m: u8, label: u32) -> Complex32 {
    let n = m as u32 + 1;
    let bits = 2 * n;
    let (mut re, mut im) = (0u32, 0u32);
    for b in 0..bits {
        let bit = (label >> (bits - 1 - b)) & 1;
        if b & 1 != 0 {
            im = (im << 1) | bit;
        } else {
            re = (re << 1) | bit;
        }
    }
    let s = axis_norm(n);
    Complex32::new(axis_level(n, re) * s, axis_level(n, im) * s)
}

fn levels(m: u8) -> &'static [f32] {
    static L: OnceLock<Vec<Vec<f32>>> = OnceLock::new();
    &L.get_or_init(|| {
        (0..6u32)
            .map(|m| {
                let n = m + 1;
                (0..1u32 << n)
                    .map(|i| axis_level(n, i) * axis_norm(n))
                    .collect()
            })
            .collect()
    })[m.min(5) as usize]
}

/// Max-log LLRs (positive = 0) of the cells in label order; `n0` the noise variance per real dimension.
pub fn demap(m: u8, cells: &[Complex32], n0: &[f32], llr: &mut [f32]) {
    let n = m.min(5) as usize + 1;
    let bits = 2 * n;
    let lev = levels(m);
    let nl = lev.len();
    let mut d = [0f32; 64];
    for (c, z) in cells.iter().enumerate() {
        if llr.len() < (c + 1) * bits || c >= n0.len() {
            return;
        }
        let w = 1.0 / (2.0 * n0[c]).max(1e-9);
        let w = if w.is_finite() { w } else { 0.0 };
        for axis in 0..2 {
            let y = if axis == 1 { z.im } else { z.re };
            let y = if y.is_finite() { y } else { 0.0 };
            for i in 0..nl {
                let e = y - lev[i];
                d[i] = e * e;
            }
            for b in 0..n {
                let sh = n - 1 - b;
                let (mut m0, mut m1) = (f32::MAX, f32::MAX);
                for i in 0..nl {
                    if (i >> sh) & 1 != 0 {
                        m1 = m1.min(d[i]);
                    } else {
                        m0 = m0.min(d[i]);
                    }
                }
                llr[c * bits + 2 * b + axis] = w * (m1 - m0);
            }
        }
    }
}

/// The squared distance to the nearest constellation point.
pub fn nearest_error(m: u8, z: Complex32) -> f32 {
    let lev = levels(m);
    let f = |y: f32| {
        lev.iter()
            .map(|l| (y - l) * (y - l))
            .fold(f32::MAX, f32::min)
    };
    f(z.re) + f(z.im)
}

fn ldpc_code(f: &Fec) -> Option<Arc<LdpcCode>> {
    if (1..=4).contains(&f.cod) {
        return ldpc_for(f.fec_type == 0, f.cod + 1);
    }
    static CACHE: OnceLock<Mutex<Vec<(u8, Arc<LdpcCode>)>>> = OnceLock::new();
    let c = CACHE.get_or_init(|| Mutex::new(Vec::new()));
    if let Ok(g) = c.lock()
        && let Some(e) = g.iter().find(|e| e.0 == f.fec_type)
    {
        return Some(e.1.clone());
    }
    let d = dims(f)?;
    let table: &[u16] = if f.fec_type != 0 { &N9_10 } else { &S8_9 };
    // to the fixed-width layout of the DVB-T2 builder: count, addresses, zero padding
    let mut rows = Vec::new();
    let mut i = 0;
    while i < table.len() {
        let cnt = table[i] as usize;
        rows.push(table.get(i + 1..i + 1 + cnt)?.to_vec());
        i += 1 + cnt;
    }
    let width = rows.iter().map(|r| r.len()).max()? + 1;
    let mut flat = Vec::with_capacity(rows.len() * width);
    for r in &rows {
        flat.push(r.len() as u16);
        flat.extend_from_slice(r);
        flat.resize(flat.len() + width - 1 - r.len(), 0);
    }
    let code = Arc::new(ldpc_custom(d.k_ldpc, d.n_ldpc, &flat, width)?);
    if let Ok(mut g) = c.lock() {
        g.push((f.fec_type, code.clone()));
    }
    Some(code)
}

fn bch_code(f: &Fec) -> Option<Arc<Bch>> {
    let d = dims(f)?;
    bch_for(f.fec_type == 0, d.t)
}

/// One FEC block: `bb` holds k_bch plain bits (one per byte; the BB scrambler is applied here) -> the cells.
pub fn encode_block(f: &Fec, bb: &[u8]) -> Vec<Complex32> {
    let (Some(d), Some(bch), Some(ldpc)) = (dims(f), bch_code(f), ldpc_code(f)) else {
        return Vec::new();
    };
    if bb.len() < d.k_bch {
        return Vec::new();
    }
    let mut bits = vec![0u8; d.n_ldpc];
    let rnd = bb_randomiser();
    for i in 0..d.k_bch {
        bits[i] = (bb[i] ^ rnd[i]) & 1;
    }
    bch.encode(&mut bits[..d.k_ldpc], d.k_bch);
    ldpc.encode(&mut bits);
    let map = bit_map(f);
    (0..d.cells)
        .map(|c| {
            let mut l = 0u32;
            for k in 0..d.bits_per_cell {
                l = (l << 1) | bits[map[c * d.bits_per_cell + k] as usize] as u32;
            }
            cell_point(f.modulation, l)
        })
        .collect()
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BlockResult {
    pub ok: bool,
    pub ldpc_iters: usize,
    pub bch_corrected: i32,
    pub pre_ber: f64,
}

thread_local! {
    static WORK: RefCell<(LdpcWork, Vec<f32>, Vec<f32>, Vec<u8>)> =
        RefCell::new((LdpcWork::default(), Vec::new(), Vec::new(), Vec::new()));
}

/// Equalised cells with their noise variance per real dimension -> the k_bch bits of the BB frame (descrambled).
pub fn decode_block(
    f: &Fec,
    cells: &[Complex32],
    n0: &[f32],
    bb: &mut Vec<u8>,
    max_iter: usize,
) -> BlockResult {
    let mut r = BlockResult::default();
    bb.clear();
    let (Some(d), Some(bch), Some(code)) = (dims(f), bch_code(f), ldpc_code(f)) else {
        return r;
    };
    if cells.len() < d.cells || n0.len() < d.cells {
        return r;
    }
    let map = bit_map(f);
    WORK.with(|w| {
        let mut w = w.borrow_mut();
        let (work, lab, llr, hard) = &mut *w;
        lab.clear();
        lab.resize(d.n_ldpc, 0.0);
        demap(f.modulation, &cells[..d.cells], &n0[..d.cells], lab);
        llr.clear();
        llr.resize(d.n_ldpc, 0.0);
        for p in 0..d.n_ldpc {
            llr[map[p] as usize] = lab[p];
        }
        let mut corr = -1;
        for (iters, alpha) in [(max_iter, 0.78f32), (3 * max_iter, 0.66)] {
            let it = code.decode(llr, iters, alpha, hard, work);
            let mut word = hard[..d.k_ldpc].to_vec();
            let c = bch.decode(&mut word);
            if c >= 0 {
                corr = c;
                r.ldpc_iters = it.unwrap_or(iters);
                hard[..d.k_ldpc].copy_from_slice(&word);
                break;
            }
        }
        if corr < 0 {
            return;
        }
        r.ok = true;
        r.bch_corrected = corr;
        let errs = (0..d.n_ldpc)
            .filter(|&p| (llr[p] < 0.0) != (hard[p] != 0))
            .count();
        r.pre_ber = errs as f64 / d.n_ldpc as f64;
        let rnd = bb_randomiser();
        bb.extend((0..d.k_bch).map(|i| hard[i] ^ rnd[i]));
    });
    r
}

/// Transport stream bit/s of a PLP with this many cells per second (normal mode BB frames, whole packets).
pub fn net_bitrate(f: &Fec, cells_per_second: f64) -> f64 {
    let Some(d) = dims(f) else { return 0.0 };
    let npk = (d.k_bch - 80) / 1504;
    cells_per_second / d.cells as f64 * (npk * 188 * 8) as f64
}

#[cfg(test)]
mod tests {
    use super::*;
    use onair_mode_dvbt::t2::fec::qam_point;

    #[test]
    fn constellations_match_t2() {
        for m in 0..4u8 {
            for l in 0..(1u32 << (2 * (m + 1))) {
                let a = cell_point(m, l);
                let b = qam_point(m, false, l as usize);
                assert!((a - b).norm() < 1e-5, "mod {m} label {l}: {a} {b}");
            }
        }
        for m in 4..6u8 {
            let n = 1u32 << (2 * (m + 1));
            let e: f32 = (0..n).map(|l| cell_point(m, l).norm_sqr()).sum::<f32>() / n as f32;
            assert!((e - 1.0).abs() < 1e-3);
        }
    }

    #[test]
    fn blocks_roundtrip_every_modcod() {
        for fec_type in [0u8, 1] {
            for m in 1..=5u8 {
                for cod in 1..=5u8 {
                    let f = Fec {
                        fec_type,
                        modulation: m,
                        cod,
                    };
                    if !mod_cod_valid(&f) {
                        continue;
                    }
                    let d = dims(&f).unwrap();
                    let map = bit_map(&f);
                    let mut seen = vec![false; d.n_ldpc];
                    for &v in map.iter() {
                        seen[v as usize] = true;
                    }
                    assert!(seen.iter().all(|&s| s), "{f:?} map");
                    let bb: Vec<u8> = (0..d.k_bch).map(|i| ((i * 7 + i / 3) % 2) as u8).collect();
                    let cells = encode_block(&f, &bb);
                    assert_eq!(cells.len(), d.cells);
                    let n0 = vec![1e-4f32; d.cells];
                    let mut out = Vec::new();
                    let r = decode_block(&f, &cells, &n0, &mut out, 30);
                    assert!(r.ok, "{f:?}");
                    assert_eq!(out, bb, "{f:?}");
                }
            }
        }
    }
}
