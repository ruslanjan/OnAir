// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 L1 signalling (A/322 sections 6.5, 9.2 and 9.3): L1-Basic (200 bits with CRC) and L1-Detail (the
//! subframes and PLPs), their bit syntax, and their protection: scrambling, BCH, shortened and punctured 16200 bit
//! LDPC, parity permutation, repetition, mapping. After `core/src/atsc3/atsc3_l1.cpp`.

use crate::bicm::{bch_code, qpsk_points, quadrant_points};
use crate::ldpc::{LdpcWork, ldpc_code};
use crate::tables::data::{D_16_8, D_64_9, D_256_9, D_256_13};
use crate::util::{BitReader, BitWriter, C32, bb_scramble_sequence, c32, l1_crc32};
use std::sync::OnceLock;

/// L1-Basic.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct L1Basic {
    pub version: u32,
    pub mimo_sp_encoding: u32,
    pub lls_flag: u32,
    pub time_info_flag: u32,
    pub return_channel_flag: u32,
    pub papr_reduction: u32,
    /// 0 time-aligned, 1 symbol-aligned.
    pub frame_length_mode: u32,
    pub frame_length: u32,
    pub excess_samples_per_symbol: u32,
    pub time_offset: u32,
    pub additional_samples: u32,
    /// Subframes minus one.
    pub num_subframes: u32,
    /// Preamble symbols minus one.
    pub preamble_num_symbols: u32,
    pub preamble_reduced_carriers: u32,
    pub l1_detail_content_tag: u32,
    pub l1_detail_size_bytes: u32,
    /// FEC modes 1..7 are 0..6.
    pub l1_detail_fec_type: u32,
    pub l1_detail_additional_parity_mode: u32,
    pub l1_detail_total_cells: u32,
    pub first_sub_mimo: u32,
    pub first_sub_miso: u32,
    /// 0 8K, 1 16K, 2 32K.
    pub first_sub_fft_size: u32,
    pub first_sub_reduced_carriers: u32,
    pub first_sub_guard_interval: u32,
    /// Symbols minus one.
    pub first_sub_num_ofdm_symbols: u32,
    pub first_sub_sp_pattern: u32,
    pub first_sub_sp_boost: u32,
    pub first_sub_sbs_first: u32,
    pub first_sub_sbs_last: u32,
}

pub const L1_BASIC_BITS: usize = 200;

pub fn pack_l1_basic(l: &L1Basic) -> Vec<u8> {
    let mut w = BitWriter::default();
    let p = |w: &mut BitWriter, v: u32, n: usize| w.put(v as u64, n);
    p(&mut w, l.version, 3);
    p(&mut w, l.mimo_sp_encoding, 1);
    p(&mut w, l.lls_flag, 1);
    p(&mut w, l.time_info_flag, 2);
    p(&mut w, l.return_channel_flag, 1);
    p(&mut w, l.papr_reduction, 2);
    p(&mut w, l.frame_length_mode, 1);
    if l.frame_length_mode == 0 {
        p(&mut w, l.frame_length, 10);
        p(&mut w, l.excess_samples_per_symbol, 13);
    } else {
        p(&mut w, l.time_offset, 16);
        p(&mut w, l.additional_samples, 7);
    }
    p(&mut w, l.num_subframes, 8);
    p(&mut w, l.preamble_num_symbols, 3);
    p(&mut w, l.preamble_reduced_carriers, 3);
    p(&mut w, l.l1_detail_content_tag, 2);
    p(&mut w, l.l1_detail_size_bytes, 13);
    p(&mut w, l.l1_detail_fec_type, 3);
    p(&mut w, l.l1_detail_additional_parity_mode, 2);
    p(&mut w, l.l1_detail_total_cells, 19);
    p(&mut w, l.first_sub_mimo, 1);
    p(&mut w, l.first_sub_miso, 2);
    p(&mut w, l.first_sub_fft_size, 2);
    p(&mut w, l.first_sub_reduced_carriers, 3);
    p(&mut w, l.first_sub_guard_interval, 4);
    p(&mut w, l.first_sub_num_ofdm_symbols, 11);
    p(&mut w, l.first_sub_sp_pattern, 5);
    p(&mut w, l.first_sub_sp_boost, 3);
    p(&mut w, l.first_sub_sbs_first, 1);
    p(&mut w, l.first_sub_sbs_last, 1);
    w.put(0, 48);
    let crc = l1_crc32(&w.b);
    w.put(crc as u64, 32);
    w.b
}

pub fn unpack_l1_basic(bits: &[u8]) -> Option<L1Basic> {
    if bits.len() != L1_BASIC_BITS {
        return None;
    }
    let mut r = BitReader::new(bits);
    let mut l = L1Basic {
        version: r.get(3),
        mimo_sp_encoding: r.get(1),
        lls_flag: r.get(1),
        time_info_flag: r.get(2),
        return_channel_flag: r.get(1),
        papr_reduction: r.get(2),
        frame_length_mode: r.get(1),
        ..Default::default()
    };
    if l.frame_length_mode == 0 {
        l.frame_length = r.get(10);
        l.excess_samples_per_symbol = r.get(13);
    } else {
        l.time_offset = r.get(16);
        l.additional_samples = r.get(7);
    }
    l.num_subframes = r.get(8);
    l.preamble_num_symbols = r.get(3);
    l.preamble_reduced_carriers = r.get(3);
    l.l1_detail_content_tag = r.get(2);
    l.l1_detail_size_bytes = r.get(13);
    l.l1_detail_fec_type = r.get(3);
    l.l1_detail_additional_parity_mode = r.get(2);
    l.l1_detail_total_cells = r.get(19);
    l.first_sub_mimo = r.get(1);
    l.first_sub_miso = r.get(2);
    l.first_sub_fft_size = r.get(2);
    l.first_sub_reduced_carriers = r.get(3);
    l.first_sub_guard_interval = r.get(4);
    l.first_sub_num_ofdm_symbols = r.get(11);
    l.first_sub_sp_pattern = r.get(5);
    l.first_sub_sp_boost = r.get(3);
    l.first_sub_sbs_first = r.get(1);
    l.first_sub_sbs_last = r.get(1);
    r.get(24);
    r.get(24);
    let crc = (r.get(16) << 16) | r.get(16);
    (crc == l1_crc32(&bits[..168])).then_some(l)
}

// ---- the protection chain (A/322 6.5.2)

#[derive(Clone, Copy, PartialEq, Eq)]
enum Nuc {
    Qpsk,
    N16,
    N64,
    N256a,
    N256b,
}

fn signalling_constellation(k: Nuc) -> &'static [C32] {
    static T: OnceLock<Vec<Vec<C32>>> = OnceLock::new();
    let t = T.get_or_init(|| {
        vec![
            qpsk_points(),
            quadrant_points(&D_16_8),
            quadrant_points(&D_64_9),
            quadrant_points(&D_256_9),
            quadrant_points(&D_256_13),
        ]
    });
    &t[k as usize]
}

#[derive(Clone, Copy)]
struct Prot {
    rate15: usize,
    kldpc: usize,
    nparity: usize,
    ng_info: usize,
    parity_interleave: bool,
    short_order: &'static [usize],
    parity_order: &'static [usize],
    eta: usize,
    pa_num: i64,
    pa_den: i64,
    pb: i64,
    rc_num: i64,
    rc_den: i64,
    rd: i64,
    rep_on: bool,
    nuc: Nuc,
}

const SO_BASIC: [usize; 9] = [4, 1, 5, 2, 8, 6, 0, 7, 3];
const SO1: [usize; 9] = [7, 8, 5, 4, 1, 2, 6, 3, 0];
const SO2: [usize; 9] = [6, 1, 7, 8, 0, 2, 4, 3, 5];
const SO3: [usize; 18] = [0, 12, 15, 13, 2, 5, 7, 9, 8, 6, 16, 10, 14, 1, 17, 11, 4, 3];
const SO4: [usize; 18] = [0, 15, 5, 16, 17, 1, 6, 13, 11, 4, 7, 12, 8, 14, 2, 3, 9, 10];
const SO5: [usize; 18] = [2, 4, 5, 17, 9, 7, 1, 6, 15, 8, 10, 14, 16, 0, 11, 13, 12, 3];
const SO7: [usize; 18] = [15, 7, 8, 11, 5, 10, 16, 4, 12, 3, 0, 6, 9, 1, 14, 17, 2, 13];
const PO_BASIC: [usize; 36] = [
    20, 23, 25, 32, 38, 41, 18, 9, 10, 11, 31, 24, 14, 15, 26, 40, 33, 19, 28, 34, 16, 39, 27, 30,
    21, 44, 43, 35, 42, 36, 12, 13, 29, 22, 37, 17,
];
const PO1: [usize; 36] = [
    16, 22, 27, 30, 37, 44, 20, 23, 25, 32, 38, 41, 9, 10, 17, 18, 21, 33, 35, 14, 28, 12, 15, 19,
    11, 24, 29, 34, 36, 13, 40, 43, 31, 26, 39, 42,
];
const PO2: [usize; 36] = [
    9, 31, 23, 10, 11, 25, 43, 29, 36, 16, 27, 34, 26, 18, 37, 15, 13, 17, 35, 21, 20, 24, 44, 12,
    22, 40, 19, 32, 38, 41, 30, 33, 14, 28, 39, 42,
];
const PO3: [usize; 27] = [
    19, 37, 30, 42, 23, 44, 27, 40, 21, 34, 25, 32, 29, 24, 26, 35, 39, 20, 18, 43, 31, 36, 38, 22,
    33, 28, 41,
];
const PO4: [usize; 27] = [
    20, 35, 42, 39, 26, 23, 30, 18, 28, 37, 32, 27, 44, 43, 41, 40, 38, 36, 34, 33, 31, 29, 25, 24,
    22, 21, 19,
];
const PO5: [usize; 27] = [
    19, 37, 33, 26, 40, 43, 22, 29, 24, 35, 44, 31, 27, 20, 21, 39, 25, 42, 34, 18, 32, 38, 23, 30,
    28, 36, 41,
];
const PO7: [usize; 27] = [
    44, 23, 29, 33, 24, 28, 21, 27, 42, 18, 22, 31, 32, 37, 43, 30, 25, 35, 20, 34, 39, 36, 19, 41,
    40, 26, 38,
];

fn prot_for(detail: bool, mode: usize) -> Prot {
    let base = |rate15, kldpc, nparity, ng, pi, so, po, eta, pa_num, pa_den, pb, nuc| Prot {
        rate15,
        kldpc,
        nparity,
        ng_info: ng,
        parity_interleave: pi,
        short_order: so,
        parity_order: po,
        eta,
        pa_num,
        pa_den,
        pb,
        rc_num: 0,
        rc_den: 1,
        rd: 0,
        rep_on: false,
        nuc,
    };
    if !detail {
        let m = mode.clamp(1, 5) - 1;
        const ETA: [usize; 5] = [2, 2, 2, 4, 6];
        const B: [i64; 5] = [9360, 11460, 12360, 12292, 12350];
        const N: [Nuc; 5] = [Nuc::Qpsk, Nuc::Qpsk, Nuc::Qpsk, Nuc::N16, Nuc::N64];
        let mut p = base(
            3,
            3240,
            12960,
            9,
            false,
            &SO_BASIC[..],
            &PO_BASIC[..],
            ETA[m],
            0,
            1,
            B[m],
            N[m],
        );
        p.rc_num = 0;
        p.rc_den = 1;
        p.rd = 3672;
        p.rep_on = mode == 1;
        return p;
    }
    match mode {
        1 => {
            let mut p = base(
                3,
                3240,
                12960,
                9,
                false,
                &SO1[..],
                &PO1[..],
                2,
                7,
                2,
                0,
                Nuc::Qpsk,
            );
            p.rc_num = 61;
            p.rc_den = 16;
            p.rd = -508;
            p.rep_on = true;
            p
        }
        2 => base(
            3,
            3240,
            12960,
            9,
            false,
            &SO2[..],
            &PO2[..],
            2,
            2,
            1,
            6036,
            Nuc::Qpsk,
        ),
        3 => base(
            6,
            6480,
            9720,
            18,
            true,
            &SO3[..],
            &PO3[..],
            2,
            11,
            16,
            4653,
            Nuc::Qpsk,
        ),
        4 => base(
            6,
            6480,
            9720,
            18,
            true,
            &SO4[..],
            &PO4[..],
            4,
            29,
            32,
            3200,
            Nuc::N16,
        ),
        5 => base(
            6,
            6480,
            9720,
            18,
            true,
            &SO5[..],
            &PO5[..],
            6,
            3,
            4,
            4284,
            Nuc::N64,
        ),
        6 => base(
            6,
            6480,
            9720,
            18,
            true,
            &SO4[..],
            &PO4[..],
            8,
            11,
            16,
            4900,
            Nuc::N256a,
        ),
        _ => base(
            6,
            6480,
            9720,
            18,
            true,
            &SO7[..],
            &PO7[..],
            8,
            49,
            256,
            8246,
            Nuc::N256b,
        ),
    }
}

struct Sizes {
    nouter: usize,
    nrep: usize,
    npunc: usize,
    total: usize,
    rows: usize,
}

fn sizes_for(p: &Prot, ksig: usize) -> Option<Sizes> {
    let nouter = ksig + 168;
    if nouter > p.kldpc {
        return None;
    }
    let np_temp = p.pa_num * (p.kldpc - nouter) as i64 / p.pa_den + p.pb;
    let nfec_temp = nouter as i64 + p.nparity as i64 - np_temp;
    let eta = p.eta as i64;
    let nfec = (nfec_temp + eta - 1) / eta * eta;
    let npunc = np_temp - (nfec - nfec_temp);
    let nrep = if p.rep_on {
        2 * (p.rc_num * nouter as i64 / p.rc_den) + p.rd
    } else {
        0
    };
    if npunc < 0 || npunc > p.nparity as i64 || nrep < 0 || nfec <= 0 {
        return None;
    }
    let total = (nfec + nrep) as usize;
    Some(Sizes {
        nouter,
        nrep: nrep as usize,
        npunc: npunc as usize,
        total,
        rows: total / p.eta,
    })
}

fn info_positions(p: &Prot, nouter: usize) -> Vec<usize> {
    let mut pad = vec![false; p.kldpc];
    let npad = (p.kldpc - nouter) / 360;
    for j in 0..npad.min(p.short_order.len()) {
        let g = p.short_order[j];
        pad[360 * g..360 * (g + 1)]
            .iter_mut()
            .for_each(|v| *v = true);
    }
    let part = p.kldpc - nouter - 360 * npad;
    if npad < p.ng_info {
        let g = p.short_order[npad];
        pad[360 * g..360 * g + part]
            .iter_mut()
            .for_each(|v| *v = true);
    }
    (0..p.kldpc).filter(|&i| !pad[i]).collect()
}

fn word_index(p: &Prot, rows: usize, i: usize, j: usize) -> usize {
    (if p.eta == 2 { j } else { (i + j) % p.eta }) * rows + i
}

fn encode_block(p: &Prot, mut bits: Vec<u8>) -> Option<Vec<C32>> {
    let ksig = bits.len();
    let z = sizes_for(p, ksig)?;
    let scr = bb_scramble_sequence(ksig);
    for (b, s) in bits.iter_mut().zip(&scr) {
        *b ^= s;
    }
    bits.resize(z.nouter, 0);
    bch_code(true)?.encode(&mut bits, ksig);
    let pos = info_positions(p, z.nouter);
    let mut cw = vec![0u8; p.kldpc];
    for i in 0..z.nouter {
        cw[pos[i]] = bits[i];
    }
    ldpc_code(16200, p.rate15)?.encode(&mut cw);
    if p.parity_interleave {
        let mut u = cw.clone();
        for s in 0..360 {
            for t in 0..27 {
                u[p.kldpc + 360 * t + s] = cw[p.kldpc + 27 * s + t];
            }
        }
        cw = u;
    }
    let mut y = cw.clone();
    for j in p.ng_info..45 {
        let src = p.parity_order[j - p.ng_info];
        y[360 * j..360 * (j + 1)].copy_from_slice(&cw[360 * src..360 * (src + 1)]);
    }
    let cw = y;
    let mut word: Vec<u8> = (0..z.nouter).map(|i| cw[pos[i]]).collect();
    for i in 0..z.nrep {
        word.push(cw[p.kldpc + i % p.nparity]);
    }
    for i in 0..p.nparity - z.npunc {
        word.push(cw[p.kldpc + i]);
    }
    if word.len() != z.total {
        return None;
    }
    let cons = signalling_constellation(p.nuc);
    Some(
        (0..z.rows)
            .map(|i| {
                let mut label = 0usize;
                for j in 0..p.eta {
                    label = (label << 1) | word[word_index(p, z.rows, i, j)] as usize;
                }
                cons[label]
            })
            .collect(),
    )
}

fn decode_block(p: &Prot, cells: &[C32], noise: f32, ksig: usize, w: &[f32]) -> Option<Vec<u8>> {
    let z = sizes_for(p, ksig)?;
    if cells.len() < z.rows {
        return None;
    }
    let cons = signalling_constellation(p.nuc);
    let m = 1usize << p.eta;
    let nv = noise.max(1e-4);
    let mut word = vec![0f32; z.total];
    for i in 0..z.rows {
        let mut b0 = [f32::MAX; 8];
        let mut b1 = [f32::MAX; 8];
        let c = cells[i];
        let c = if c.re.is_finite() && c.im.is_finite() {
            c
        } else {
            c32(0.0, 0.0)
        };
        for (lab, &pt) in cons.iter().enumerate().take(m) {
            let d = (c - pt).norm_sqr();
            for j in 0..p.eta {
                if (lab >> (p.eta - 1 - j)) & 1 != 0 {
                    b1[j] = b1[j].min(d);
                } else {
                    b0[j] = b0[j].min(d);
                }
            }
        }
        let g = w.get(i).copied().unwrap_or(1.0);
        for j in 0..p.eta {
            word[word_index(p, z.rows, i, j)] = ((b1[j] - b0[j]) / nv * g).clamp(-30.0, 30.0);
        }
    }
    let pos = info_positions(p, z.nouter);
    let mut llr = vec![30.0f32; 16200];
    for i in 0..z.nouter {
        llr[pos[i]] = word[i];
    }
    let mut par = vec![0f32; p.nparity];
    for i in 0..z.nrep {
        par[i % p.nparity] += word[z.nouter + i];
    }
    for i in 0..p.nparity - z.npunc {
        par[i] += word[z.nouter + z.nrep + i];
    }
    let mut x = vec![0f32; p.nparity];
    for j in p.ng_info..45 {
        let src = p.parity_order[j - p.ng_info];
        x[360 * (src - p.ng_info)..360 * (src - p.ng_info + 1)]
            .copy_from_slice(&par[360 * (j - p.ng_info)..360 * (j - p.ng_info + 1)]);
    }
    if p.parity_interleave {
        let mut c = vec![0f32; p.nparity];
        for s in 0..360 {
            for t in 0..27 {
                c[27 * s + t] = x[360 * t + s];
            }
        }
        x = c;
    }
    llr[p.kldpc..].copy_from_slice(&x);
    let code = ldpc_code(16200, p.rate15)?;
    let mut hard = Vec::new();
    let mut lw = LdpcWork::default();
    code.decode(&llr, 60, 0.8, &mut hard, &mut lw)?;
    let mut bits: Vec<u8> = (0..z.nouter).map(|i| hard[pos[i]]).collect();
    if bch_code(true)?.decode(&mut bits) < 0 {
        return None;
    }
    bits.truncate(ksig);
    let scr = bb_scramble_sequence(ksig);
    for (b, s) in bits.iter_mut().zip(&scr) {
        *b ^= s;
    }
    Some(bits)
}

/// Cells of L1-Basic in the first Preamble symbol (A/322 Table 6.17).
pub fn l1_basic_cells(mode: usize) -> usize {
    if !(1..=5).contains(&mode) {
        return 0;
    }
    sizes_for(&prot_for(false, mode), L1_BASIC_BITS).map_or(0, |z| z.rows)
}

pub fn encode_l1_basic(l: &L1Basic, mode: usize) -> Option<Vec<C32>> {
    if !(1..=5).contains(&mode) {
        return None;
    }
    encode_block(&prot_for(false, mode), pack_l1_basic(l))
}

pub fn decode_l1_basic(cells: &[C32], noise: f32, mode: usize, w: &[f32]) -> Option<L1Basic> {
    if !(1..=5).contains(&mode) || cells.len() < l1_basic_cells(mode) {
        return None;
    }
    let bits = decode_block(&prot_for(false, mode), cells, noise, L1_BASIC_BITS, w)?;
    unpack_l1_basic(&bits)
}

const KSEG: [usize; 7] = [2352, 3072, 6312, 6312, 6312, 6312, 6312];

fn segments(size_bytes: usize, mode: usize) -> (usize, usize) {
    let kex = size_bytes * 8;
    let n = kex.div_ceil(KSEG[mode - 1]);
    let kpad = kex.div_ceil(8 * n) * 8 * n - kex;
    (n, (kex + kpad) / n)
}

/// Cells of an L1-Detail of `size_bytes` in FEC mode 1..7.
pub fn l1_detail_cells(size_bytes: usize, mode: usize) -> usize {
    if !(1..=7).contains(&mode) || !(25..=8191).contains(&size_bytes) {
        return 0;
    }
    let (n, ksig) = segments(size_bytes, mode);
    sizes_for(&prot_for(true, mode), ksig).map_or(0, |z| n * z.rows)
}

pub fn encode_l1_detail(bits: &[u8], mode: usize) -> Option<Vec<C32>> {
    if !(1..=7).contains(&mode) || !bits.len().is_multiple_of(8) || bits.len() < 200 {
        return None;
    }
    let p = prot_for(true, mode);
    let (n, ksig) = segments(bits.len() / 8, mode);
    let mut cells = Vec::new();
    for i in 0..n {
        let mut part = vec![0u8; ksig];
        for (k, v) in part.iter_mut().enumerate() {
            *v = bits.get(i * ksig + k).copied().unwrap_or(0);
        }
        cells.extend(encode_block(&p, part)?);
    }
    Some(cells)
}

pub fn decode_l1_detail(
    cells: &[C32],
    noise: f32,
    mode: usize,
    size_bytes: usize,
    w: &[f32],
) -> Option<Vec<u8>> {
    let need = l1_detail_cells(size_bytes, mode);
    if need == 0 || cells.len() < need {
        return None;
    }
    let p = prot_for(true, mode);
    let (n, ksig) = segments(size_bytes, mode);
    let rows = need / n;
    let mut bits = Vec::new();
    for i in 0..n {
        let ws = w.get(i * rows..(i + 1) * rows).unwrap_or(&[]);
        bits.extend(decode_block(
            &p,
            &cells[i * rows..(i + 1) * rows],
            noise,
            ksig,
            ws,
        )?);
    }
    bits.truncate(size_bytes * 8);
    Some(bits)
}

// ---- L1-Detail syntax (A/322 Table 9.8)

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct L1DetailPlp {
    pub id: u32,
    pub lls_flag: u32,
    pub layer: u32,
    pub start: u32,
    pub size: u32,
    pub scrambler_type: u32,
    pub fec_type: u32,
    pub modulation: u32,
    pub cod: u32,
    pub ti_mode: u32,
    pub fec_block_start: u32,
    pub cti_fec_block_start: u32,
    pub num_channel_bonded: u32,
    pub channel_bonding_format: u32,
    pub bonded_rf_id: Vec<u32>,
    pub mimo_stream_combining: u32,
    pub mimo_iq_interleaving: u32,
    pub mimo_ph: u32,
    pub plp_type: u32,
    pub num_subslices: u32,
    pub subslice_interval: u32,
    pub ti_extended_interleaving: u32,
    pub cti_depth: u32,
    pub cti_start_row: u32,
    pub hti_inter_subframe: u32,
    pub hti_num_ti_blocks: u32,
    pub hti_num_fec_blocks_max: u32,
    pub hti_num_fec_blocks: Vec<u32>,
    pub hti_cell_interleaver: u32,
    pub ldm_injection_level: u32,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct L1DetailSubframe {
    pub mimo: u32,
    pub miso: u32,
    pub fft_size: u32,
    pub reduced_carriers: u32,
    pub guard_interval: u32,
    pub num_ofdm_symbols: u32,
    pub sp_pattern: u32,
    pub sp_boost: u32,
    pub sbs_first: u32,
    pub sbs_last: u32,
    pub subframe_multiplex: u32,
    pub frequency_interleaver: u32,
    pub sbs_null_cells: u32,
    pub plps: Vec<L1DetailPlp>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct L1Detail {
    pub version: u32,
    pub bonded_bsid: Vec<u32>,
    pub time_sec: u32,
    pub time_msec: u32,
    pub time_usec: u32,
    pub time_nsec: u32,
    pub subframes: Vec<L1DetailSubframe>,
    pub bsid: u32,
}

impl Default for L1Detail {
    fn default() -> Self {
        L1Detail {
            version: 1,
            bonded_bsid: Vec::new(),
            time_sec: 0,
            time_msec: 0,
            time_usec: 0,
            time_nsec: 0,
            subframes: Vec::new(),
            bsid: 0,
        }
    }
}

/// The bits of L1-Detail padded to `size_bytes` (0: the smallest) with the CRC at the end.
pub fn pack_l1_detail(b: &L1Basic, d: &L1Detail, size_bytes: usize) -> Vec<u8> {
    let mut w = BitWriter::default();
    let p = |w: &mut BitWriter, v: u32, n: usize| w.put(v as u64, n);
    p(&mut w, d.version, 4);
    p(&mut w, d.bonded_bsid.len() as u32, 3);
    for &id in &d.bonded_bsid {
        p(&mut w, id, 16);
        p(&mut w, 0, 3);
    }
    if b.time_info_flag != 0 {
        p(&mut w, d.time_sec, 32);
        p(&mut w, d.time_msec, 10);
        if b.time_info_flag != 1 {
            p(&mut w, d.time_usec, 10);
            if b.time_info_flag != 2 {
                p(&mut w, d.time_nsec, 10);
            }
        }
    }
    let num_rf = d.bonded_bsid.len();
    for (i, sf) in d
        .subframes
        .iter()
        .enumerate()
        .take(b.num_subframes as usize + 1)
    {
        if i > 0 {
            p(&mut w, sf.mimo, 1);
            p(&mut w, sf.miso, 2);
            p(&mut w, sf.fft_size, 2);
            p(&mut w, sf.reduced_carriers, 3);
            p(&mut w, sf.guard_interval, 4);
            p(&mut w, sf.num_ofdm_symbols, 11);
            p(&mut w, sf.sp_pattern, 5);
            p(&mut w, sf.sp_boost, 3);
            p(&mut w, sf.sbs_first, 1);
            p(&mut w, sf.sbs_last, 1);
        }
        if b.num_subframes > 0 {
            p(&mut w, sf.subframe_multiplex, 1);
        }
        p(&mut w, sf.frequency_interleaver, 1);
        let sbs = if i == 0 {
            b.first_sub_sbs_first != 0 || b.first_sub_sbs_last != 0
        } else {
            sf.sbs_first != 0 || sf.sbs_last != 0
        };
        if sbs {
            p(&mut w, sf.sbs_null_cells, 13);
        }
        p(&mut w, sf.plps.len().saturating_sub(1) as u32, 6);
        let mimo = if i == 0 { b.first_sub_mimo } else { sf.mimo } != 0;
        for q in &sf.plps {
            p(&mut w, q.id, 6);
            p(&mut w, q.lls_flag, 1);
            p(&mut w, q.layer, 2);
            p(&mut w, q.start, 24);
            p(&mut w, q.size, 24);
            p(&mut w, q.scrambler_type, 2);
            p(&mut w, q.fec_type, 4);
            if q.fec_type <= 5 {
                p(&mut w, q.modulation, 4);
                p(&mut w, q.cod, 4);
            }
            p(&mut w, q.ti_mode, 2);
            if q.ti_mode == 0 {
                p(&mut w, q.fec_block_start, 15);
            } else if q.ti_mode == 1 {
                p(&mut w, q.cti_fec_block_start, 22);
            }
            if num_rf > 0 {
                p(&mut w, q.num_channel_bonded, 3);
                if q.num_channel_bonded > 0 {
                    p(&mut w, q.channel_bonding_format, 2);
                    for k in 0..=q.num_channel_bonded as usize {
                        p(&mut w, q.bonded_rf_id.get(k).copied().unwrap_or(0), 3);
                    }
                }
            }
            if mimo {
                p(&mut w, q.mimo_stream_combining, 1);
                p(&mut w, q.mimo_iq_interleaving, 1);
                p(&mut w, q.mimo_ph, 1);
            }
            if q.layer == 0 {
                p(&mut w, q.plp_type, 1);
                if q.plp_type == 1 {
                    p(&mut w, q.num_subslices, 14);
                    p(&mut w, q.subslice_interval, 24);
                }
                if (q.ti_mode == 1 || q.ti_mode == 2) && q.modulation == 0 {
                    p(&mut w, q.ti_extended_interleaving, 1);
                }
                if q.ti_mode == 1 {
                    p(&mut w, q.cti_depth, 3);
                    p(&mut w, q.cti_start_row, 11);
                } else if q.ti_mode == 2 {
                    p(&mut w, q.hti_inter_subframe, 1);
                    p(&mut w, q.hti_num_ti_blocks, 4);
                    p(&mut w, q.hti_num_fec_blocks_max, 12);
                    if q.hti_inter_subframe == 0 {
                        p(
                            &mut w,
                            q.hti_num_fec_blocks.first().copied().unwrap_or(0),
                            12,
                        );
                    } else {
                        for k in 0..=q.hti_num_ti_blocks as usize {
                            p(
                                &mut w,
                                q.hti_num_fec_blocks.get(k).copied().unwrap_or(0),
                                12,
                            );
                        }
                    }
                    p(&mut w, q.hti_cell_interleaver, 1);
                }
            } else {
                p(&mut w, q.ldm_injection_level, 5);
            }
        }
    }
    if d.version >= 1 {
        p(&mut w, d.bsid, 16);
    }
    let min_bytes = (w.b.len() + 32).div_ceil(8);
    let bytes = size_bytes.max(min_bytes).max(25);
    while w.b.len() < bytes * 8 - 32 {
        w.b.push(0);
    }
    let crc = l1_crc32(&w.b);
    w.put(crc as u64, 32);
    w.b
}

pub fn l1_detail_size_bytes(b: &L1Basic, d: &L1Detail) -> usize {
    pack_l1_detail(b, d, 0).len() / 8
}

pub fn unpack_l1_detail(b: &L1Basic, bits: &[u8]) -> Option<L1Detail> {
    if bits.len() < 200 || !bits.len().is_multiple_of(8) {
        return None;
    }
    let limit = bits.len() - 32;
    let mut r = BitReader::new(bits);
    let mut d = L1Detail::default();
    macro_rules! need {
        ($n:expr) => {
            if r.pos + $n > limit {
                return None;
            }
        };
    }
    need!(7);
    d.version = r.get(4);
    let num_rf = r.get(3);
    for _ in 0..num_rf {
        need!(19);
        d.bonded_bsid.push(r.get(16));
        r.get(3);
    }
    if b.time_info_flag != 0 {
        need!(42);
        d.time_sec = r.get(32);
        d.time_msec = r.get(10);
        if b.time_info_flag != 1 {
            need!(10);
            d.time_usec = r.get(10);
            if b.time_info_flag != 2 {
                need!(10);
                d.time_nsec = r.get(10);
            }
        }
    }
    for i in 0..=b.num_subframes as usize {
        let mut sf = L1DetailSubframe::default();
        if i > 0 {
            need!(33);
            sf.mimo = r.get(1);
            sf.miso = r.get(2);
            sf.fft_size = r.get(2);
            sf.reduced_carriers = r.get(3);
            sf.guard_interval = r.get(4);
            sf.num_ofdm_symbols = r.get(11);
            sf.sp_pattern = r.get(5);
            sf.sp_boost = r.get(3);
            sf.sbs_first = r.get(1);
            sf.sbs_last = r.get(1);
        }
        need!(2);
        if b.num_subframes > 0 {
            sf.subframe_multiplex = r.get(1);
        }
        sf.frequency_interleaver = r.get(1);
        let sbs = if i == 0 {
            b.first_sub_sbs_first != 0 || b.first_sub_sbs_last != 0
        } else {
            sf.sbs_first != 0 || sf.sbs_last != 0
        };
        if sbs {
            need!(13);
            sf.sbs_null_cells = r.get(13);
        }
        need!(6);
        let nplp = r.get(6) + 1;
        let mimo = if i == 0 { b.first_sub_mimo } else { sf.mimo } != 0;
        for _ in 0..nplp {
            let mut q = L1DetailPlp::default();
            need!(63);
            q.id = r.get(6);
            q.lls_flag = r.get(1);
            q.layer = r.get(2);
            q.start = r.get(24);
            q.size = r.get(24);
            q.scrambler_type = r.get(2);
            q.fec_type = r.get(4);
            if q.fec_type <= 5 {
                need!(8);
                q.modulation = r.get(4);
                q.cod = r.get(4);
            }
            need!(2);
            q.ti_mode = r.get(2);
            if q.ti_mode == 0 {
                need!(15);
                q.fec_block_start = r.get(15);
            } else if q.ti_mode == 1 {
                need!(22);
                q.cti_fec_block_start = r.get(22);
            }
            if num_rf > 0 {
                need!(3);
                q.num_channel_bonded = r.get(3);
                if q.num_channel_bonded > 0 {
                    need!(2 + 3 * (q.num_channel_bonded as usize + 1));
                    q.channel_bonding_format = r.get(2);
                    for _ in 0..=q.num_channel_bonded {
                        q.bonded_rf_id.push(r.get(3));
                    }
                }
            }
            if mimo {
                need!(3);
                q.mimo_stream_combining = r.get(1);
                q.mimo_iq_interleaving = r.get(1);
                q.mimo_ph = r.get(1);
            }
            if q.layer == 0 {
                need!(1);
                q.plp_type = r.get(1);
                if q.plp_type == 1 {
                    need!(38);
                    q.num_subslices = r.get(14);
                    q.subslice_interval = r.get(24);
                }
                if (q.ti_mode == 1 || q.ti_mode == 2) && q.modulation == 0 {
                    need!(1);
                    q.ti_extended_interleaving = r.get(1);
                }
                if q.ti_mode == 1 {
                    need!(14);
                    q.cti_depth = r.get(3);
                    q.cti_start_row = r.get(11);
                } else if q.ti_mode == 2 {
                    need!(17);
                    q.hti_inter_subframe = r.get(1);
                    q.hti_num_ti_blocks = r.get(4);
                    q.hti_num_fec_blocks_max = r.get(12);
                    let cnt = if q.hti_inter_subframe == 0 {
                        1
                    } else {
                        q.hti_num_ti_blocks as usize + 1
                    };
                    need!(12 * cnt + 1);
                    for _ in 0..cnt {
                        q.hti_num_fec_blocks.push(r.get(12));
                    }
                    q.hti_cell_interleaver = r.get(1);
                }
            } else {
                need!(5);
                q.ldm_injection_level = r.get(5);
            }
            sf.plps.push(q);
        }
        d.subframes.push(sf);
    }
    if d.version >= 1 {
        need!(16);
        d.bsid = r.get(16);
    }
    let want = l1_crc32(&bits[..limit]);
    let got = bits[limit..].iter().fold(0u32, |a, &v| (a << 1) | v as u32);
    (want == got).then_some(d)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Noise;

    fn sample() -> (L1Basic, L1Detail) {
        let b = L1Basic {
            first_sub_fft_size: 0,
            first_sub_guard_interval: 5,
            first_sub_num_ofdm_symbols: 60,
            first_sub_sp_pattern: 4,
            first_sub_sbs_first: 1,
            first_sub_sbs_last: 1,
            time_info_flag: 1,
            ..Default::default()
        };
        let d = L1Detail {
            time_sec: 123456,
            time_msec: 789,
            subframes: vec![L1DetailSubframe {
                frequency_interleaver: 1,
                sbs_null_cells: 16,
                plps: vec![
                    L1DetailPlp {
                        id: 0,
                        start: 100,
                        size: 32400,
                        fec_type: 1,
                        modulation: 0,
                        cod: 6,
                        ..Default::default()
                    },
                    L1DetailPlp {
                        id: 1,
                        start: 40000,
                        size: 64800,
                        fec_type: 1,
                        modulation: 2,
                        cod: 9,
                        ti_mode: 1,
                        cti_depth: 2,
                        cti_start_row: 33,
                        ..Default::default()
                    },
                ],
                ..Default::default()
            }],
            bsid: 0x1234,
            ..Default::default()
        };
        (b, d)
    }

    #[test]
    fn detail_syntax_round_trip() {
        let (b, d) = sample();
        let bits = pack_l1_detail(&b, &d, 0);
        assert_eq!(unpack_l1_detail(&b, &bits), Some(d));
    }

    #[test]
    fn protection_round_trip_with_noise() {
        let (mut b, d) = sample();
        let bits = pack_l1_detail(&b, &d, 0);
        b.l1_detail_size_bytes = (bits.len() / 8) as u32;
        let mut nz = Noise::new(3);
        for mode in 1..=5 {
            let mut c = encode_l1_basic(&b, mode).expect("basic");
            assert_eq!(c.len(), l1_basic_cells(mode));
            let s = 0.08;
            for v in c.iter_mut() {
                *v += c32(s * nz.gauss(), s * nz.gauss());
            }
            assert_eq!(
                decode_l1_basic(&c, 2.0 * s * s, mode, &[]),
                Some(b.clone()),
                "basic mode {mode}"
            );
        }
        for mode in 1..=7 {
            let mut c = encode_l1_detail(&bits, mode).expect("detail");
            assert_eq!(c.len(), l1_detail_cells(bits.len() / 8, mode));
            let s = if mode >= 6 { 0.01 } else { 0.02 };
            for v in c.iter_mut() {
                *v += c32(s * nz.gauss(), s * nz.gauss());
            }
            let got = decode_l1_detail(&c, 2.0 * s * s, mode, bits.len() / 8, &[]);
            assert_eq!(got.as_deref(), Some(&bits[..]), "detail mode {mode}");
        }
    }
}
