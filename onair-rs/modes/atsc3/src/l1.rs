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

pub fn l1_detail_size_bytes(b: &L1Basic, d: &L1Detail) -> usize {
    pack_l1_detail(b, d, 0).len() / 8
}

mod prot_for;
mod unpack_l1_detail;
pub use prot_for::*;
pub use unpack_l1_detail::*;

#[cfg(test)]
mod tests;
