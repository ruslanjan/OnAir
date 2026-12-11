// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-T (ARIB STD-B31): parameters, carrier layout, pilots, TMCC and the constellations. Port of
//! `core/src/isdbt/isdbt.cpp`. The generator and the receiver share everything here.
use super::tables as t;
use rusty_air_sdr_core::Complex32;
use std::sync::OnceLock;

pub const DQPSK: u8 = 0;
pub const QPSK: u8 = 1;
pub const QAM16: u8 = 2;
pub const QAM64: u8 = 3;

pub const GI32: u8 = 0;
pub const GI16: u8 = 1;
pub const GI8: u8 = 2;
pub const GI4: u8 = 3;

pub const R12: u8 = 0;
pub const R23: u8 = 1;
pub const R34: u8 = 2;
pub const R56: u8 = 3;
pub const R78: u8 = 4;

pub const SEGMENTS: usize = 13;
pub const SYMBOLS_PER_FRAME: usize = 204;
/// IFFT sampling frequency of a 6 MHz channel (512/63 MHz).
pub const SAMPLE_RATE: f64 = 512e6 / 63.0;
pub const PILOT_AMP: f32 = 4.0 / 3.0;

/// The IFFT rate of a 6, 7 or 8 MHz channel (every time quantity scales with the width).
pub fn sample_rate_for(bw_mhz: u32) -> f64 {
    let w = if bw_mhz == 7 || bw_mhz == 8 {
        bw_mhz
    } else {
        6
    };
    SAMPLE_RATE * w as f64 / 6.0
}

/// One hierarchical layer. `segments == 0`: not used.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Layer {
    pub segments: u8,
    pub modulation: u8,
    pub rate: u8,
    /// Time interleaving code 0..3 (I = 0, 4, 8, 16 in mode 1; 0, 2, 4, 8 in mode 2; 0, 1, 2, 4 in mode 3).
    pub ti: u8,
}

/// The parameters of a signal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Params {
    /// 1, 2, 3.
    pub mode: u8,
    pub guard: u8,
    /// Segment 0 is a partial-reception (one-seg) layer A of one segment.
    pub partial: bool,
    pub layer: [Layer; 3],
    /// Transmitter model only: the bit interleaving delay adjustment makes two symbols (default a frame).
    pub bit_delay_two_symbols: bool,
    /// Channel width 6, 7 or 8 MHz (rates only).
    pub bw_mhz: u32,
    /// ISDB-TSB: 1 or 3 segments in a narrow band; 0 for 13-segment ISDB-T.
    pub tsb: u8,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            mode: 3,
            guard: GI8,
            partial: false,
            layer: [Layer::default(); 3],
            bit_delay_two_symbols: false,
            bw_mhz: 6,
            tsb: 0,
        }
    }
}

// ---- geometry

pub fn fft_n(mode: u8) -> usize {
    2048 << (mode.clamp(1, 3) - 1)
}
/// ISDB-TSB: the FFT is smaller by this factor (one segment 1/8, three segments 1/4).
pub fn tsb_decimation(tsb: u8) -> usize {
    match tsb {
        1 => 8,
        3 => 4,
        _ => 1,
    }
}
/// Frequency positions (0..12) used by the band.
pub fn first_position(tsb: u8) -> usize {
    match tsb {
        1 => 6,
        3 => 5,
        _ => 0,
    }
}
pub fn last_position(tsb: u8) -> usize {
    match tsb {
        1 => 6,
        3 => 7,
        _ => 12,
    }
}
/// Hz occupied by the carriers of `tsb` segments (0: 13).
pub fn occupied_hz(tsb: u8, bw_mhz: u32) -> f64 {
    let w = if bw_mhz == 7 || bw_mhz == 8 {
        bw_mhz
    } else {
        6
    };
    let seg = w as f64 * 1e6 / 14.0;
    seg * (if tsb != 0 { tsb as f64 } else { 13.0 }) + seg / 108.0
}
pub fn carriers_per_segment(mode: u8) -> usize {
    108 << (mode.clamp(1, 3) - 1)
}
pub fn data_per_segment(mode: u8) -> usize {
    96 << (mode.clamp(1, 3) - 1)
}
pub fn total_carriers(mode: u8) -> usize {
    SEGMENTS * carriers_per_segment(mode) + 1
}
pub fn center_carrier(mode: u8) -> usize {
    (total_carriers(mode) - 1) / 2
}
pub fn guard_samples(mode: u8, guard: u8) -> usize {
    fft_n(mode) >> (5 - guard.min(3))
}
pub fn frame_seconds(mode: u8, guard: u8, bw_mhz: u32) -> f64 {
    ((fft_n(mode) + guard_samples(mode, guard)) * SYMBOLS_PER_FRAME) as f64
        / sample_rate_for(bw_mhz)
}
/// The carrier above the band (always a pilot).
pub fn edge_carrier(mode: u8, tsb: u8) -> usize {
    if tsb != 0 {
        (last_position(tsb) + 1) * carriers_per_segment(mode)
    } else {
        total_carriers(mode) - 1
    }
}
pub fn bits_per_cell(m: u8) -> usize {
    match m {
        QAM64 => 6,
        QAM16 => 4,
        _ => 2,
    }
}
pub fn interleaving_length(mode: u8, ti: u8) -> usize {
    const L: [[usize; 4]; 3] = [[0, 4, 8, 16], [0, 2, 4, 8], [0, 1, 2, 4]];
    if !(1..=3).contains(&mode) || ti > 3 {
        return 0;
    }
    L[mode as usize - 1][ti as usize]
}
/// Delay adjustment before the time interleaver (Table 3-12), in symbols.
pub fn time_interleave_adjust(mode: u8, ti: u8) -> usize {
    let total = 95 * interleaving_length(mode, ti);
    if total == 0 {
        0
    } else {
        (SYMBOLS_PER_FRAME - total % SYMBOLS_PER_FRAME) % SYMBOLS_PER_FRAME
    }
}
pub fn guard_name(g: u8) -> &'static str {
    ["1/32", "1/16", "1/8", "1/4"][(g & 3) as usize]
}
pub fn mod_name(m: u8) -> &'static str {
    ["DQPSK", "QPSK", "16QAM", "64QAM"][(m & 3) as usize]
}
pub fn rate_name(r: u8) -> &'static str {
    ["1/2", "2/3", "3/4", "5/6", "7/8"][r.min(4) as usize]
}
const RATE_NUM: [usize; 5] = [1, 2, 3, 5, 7];
const RATE_DEN: [usize; 5] = [2, 3, 4, 6, 8];

/// Transport packets per frame of a layer.
pub fn packets_per_frame(mode: u8, l: &Layer) -> usize {
    if !l.used() {
        return 0;
    }
    let cells = SYMBOLS_PER_FRAME * data_per_segment(mode) * l.segments as usize;
    let r = l.rate.min(4) as usize;
    cells * bits_per_cell(l.modulation) * RATE_NUM[r] / RATE_DEN[r] / (204 * 8)
}
/// Net bit rate of one layer.
pub fn layer_bitrate(p: &Params, i: usize) -> f64 {
    (packets_per_frame(p.mode, &p.layer[i]) * 188 * 8) as f64
        / frame_seconds(p.mode, p.guard, p.bw_mhz)
}

// ---- segments

/// Segment numbers at the frequency positions, low to high.
pub const SEGMENT_AT_POSITION: [usize; SEGMENTS] = [11, 9, 7, 5, 3, 1, 0, 2, 4, 6, 8, 10, 12];

pub fn position_of_segment(seg: usize) -> usize {
    SEGMENT_AT_POSITION
        .iter()
        .position(|&s| s == seg)
        .unwrap_or(0)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SegmentInfo {
    /// 0..2, None for an unused segment.
    pub layer: Option<usize>,
    pub diff: bool,
    pub partial: bool,
    /// Frequency-interleaving group: 0 partial reception, 1 differential, 2 synchronous.
    pub group: usize,
    pub index: usize,
    pub group_size: usize,
}

// ---- carrier roles

pub const ROLE_DATA: u8 = 0;
pub const ROLE_SP: u8 = 1;
pub const ROLE_CP: u8 = 2;
pub const ROLE_TMCC: u8 = 3;
pub const ROLE_AC1: u8 = 4;
pub const ROLE_AC2: u8 = 5;

fn mark<const N: usize>(roles: &mut [u8], tab: &[[u16; 13]; N], col: usize, role: u8) {
    for row in tab.iter() {
        let c = row[col] as usize;
        if c < roles.len() {
            roles[c] = role;
        }
    }
}

pub fn pilot_value(w: u8) -> f32 {
    if w != 0 { -PILOT_AMP } else { PILOT_AMP }
}

/// The pilot above the band.
pub fn edge_carrier_value(mode: u8, tsb: u8) -> f32 {
    if tsb == 0 {
        return if mode == 1 { -PILOT_AMP } else { PILOT_AMP };
    }
    pilot_value(prbs_w(mode, SEGMENT_AT_POSITION[last_position(tsb) + 1])[0])
}

// ---- TMCC

/// The raw 3 + 3 + 3 + 4 bit fields of a layer (all ones: unused).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LayerInfo {
    pub modulation: u8,
    pub rate: u8,
    pub ti: u8,
    pub segments: u8,
}

impl Default for LayerInfo {
    fn default() -> Self {
        LayerInfo {
            modulation: 7,
            rate: 7,
            ti: 7,
            segments: 15,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tmcc {
    /// 0 ISDB-T, 1 ISDB-TSB.
    pub sys_id: u8,
    pub switching: u8,
    pub emergency: bool,
    pub partial: bool,
    pub cur: [LayerInfo; 3],
    pub next_partial: bool,
    pub next: [LayerInfo; 3],
}

impl Default for Tmcc {
    fn default() -> Self {
        Tmcc {
            sys_id: 0,
            switching: 15,
            emergency: false,
            partial: false,
            cur: [LayerInfo::default(); 3],
            next_partial: true,
            next: [LayerInfo::default(); 3],
        }
    }
}

pub const TMCC_INFO_BITS: usize = 102;
pub const TMCC_SYNC0: [u8; 16] = [0, 0, 1, 1, 0, 1, 0, 1, 1, 1, 1, 0, 1, 1, 1, 0];

fn put(bits: &mut [u8], pos: &mut usize, v: u32, n: usize) {
    for i in (0..n).rev() {
        if *pos < bits.len() {
            bits[*pos] = ((v >> i) & 1) as u8;
        }
        *pos += 1;
    }
}
fn get(bits: &[u8], pos: &mut usize, n: usize) -> u32 {
    let mut v = 0;
    for _ in 0..n {
        v = (v << 1) | (bits.get(*pos).copied().unwrap_or(0) & 1) as u32;
        *pos += 1;
    }
    v
}

// The (184,102) shortened difference cyclic code: syndromes as 82-bit polynomials in a u128.
const GEN_EXP: [u32; 18] = [
    82, 77, 76, 71, 67, 66, 56, 52, 48, 40, 36, 34, 24, 22, 18, 10, 4, 0,
];
const MASK82: u128 = (1u128 << 82) - 1;

fn gen_low() -> u128 {
    GEN_EXP
        .iter()
        .filter(|&&x| x < 82)
        .fold(0u128, |a, &x| a | (1u128 << x))
}

fn syndrome(bits: &[u8]) -> u128 {
    let t = unit_syndromes();
    let mut s = 0;
    for (j, &b) in bits.iter().take(184).enumerate() {
        if b & 1 != 0 {
            s ^= t[j];
        }
    }
    s
}

/// Parity B122..B203 of the information bits B20..B121.
pub fn tmcc_parity(info: &[u8; TMCC_INFO_BITS]) -> [u8; 82] {
    let mut w = [0u8; 184];
    w[..TMCC_INFO_BITS].copy_from_slice(info);
    let s = syndrome(&w);
    let mut p = [0u8; 82];
    for e in 0..82 {
        p[81 - e] = ((s >> e) & 1) as u8;
    }
    p
}

pub fn tmcc_valid(bits: &[u8; 184]) -> bool {
    syndrome(bits) == 0
}

/// Band carrier numbers of the TMCC carriers of the segment at position `pos`.
pub fn tmcc_carriers(mode: u8, pos: usize, diff: bool) -> Vec<usize> {
    let cps = carriers_per_segment(mode);
    let rows: &[[u16; 13]] = match (diff, mode) {
        (true, 1) => &t::DIFF_TMCC1,
        (true, 2) => &t::DIFF_TMCC2,
        (true, _) => &t::DIFF_TMCC3,
        (false, 1) => &t::SYNC_TMCC1,
        (false, 2) => &t::SYNC_TMCC2,
        (false, _) => &t::SYNC_TMCC3,
    };
    rows.iter().map(|r| pos * cps + r[pos] as usize).collect()
}

pub fn to_layer_info(l: &Layer) -> LayerInfo {
    if !l.used() {
        return LayerInfo::default();
    }
    LayerInfo {
        modulation: l.modulation,
        rate: l.rate,
        ti: l.ti,
        segments: l.segments,
    }
}

pub fn from_layer_info(li: &LayerInfo) -> Option<Layer> {
    if li.segments == 15 && li.modulation == 7 {
        return Some(Layer::default());
    }
    if li.modulation > 3 || li.rate > 4 || li.ti > 3 || li.segments < 1 || li.segments > 13 {
        return None;
    }
    Some(Layer::new(li.segments, li.modulation, li.rate, li.ti))
}

pub fn tmcc_from_params(p: &Params) -> Tmcc {
    Tmcc {
        sys_id: (p.tsb != 0) as u8,
        partial: p.partial,
        cur: [
            to_layer_info(&p.layer[0]),
            to_layer_info(&p.layer[1]),
            to_layer_info(&p.layer[2]),
        ],
        ..Tmcc::default()
    }
}

// ---- constellations

fn axis_level(m: u8, bits: u32) -> i32 {
    match m {
        QPSK | DQPSK => {
            if bits != 0 {
                -1
            } else {
                1
            }
        }
        QAM16 => [3, 1, -3, -1][(bits & 3) as usize],
        _ => [7, 5, 1, 3, -7, -5, -1, -3][(bits & 7) as usize],
    }
}

fn norm(m: u8) -> f32 {
    match m {
        QAM64 => 1.0 / 42f32.sqrt(),
        QAM16 => 1.0 / 10f32.sqrt(),
        _ => std::f32::consts::FRAC_1_SQRT_2,
    }
}

/// Point of a label (b0 the MSB); unit average power.
pub fn map_label(m: u8, label: u32) -> Complex32 {
    let n = bits_per_cell(m);
    let (mut ib, mut qb) = (0u32, 0u32);
    for i in 0..n {
        let bit = (label >> (n - 1 - i)) & 1;
        if i % 2 == 0 {
            ib = (ib << 1) | bit;
        } else {
            qb = (qb << 1) | bit;
        }
    }
    let s = norm(m);
    Complex32::new(axis_level(m, ib) as f32 * s, axis_level(m, qb) as f32 * s)
}

#[inline]
fn sq(v: f32) -> f32 {
    v * v
}

mod params;
pub use params::*;

#[cfg(test)]
mod tests;
