// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-C2 (EN 302 769 V1.3.1) frame structure, port of `core/src/dvbc2/dvbc2_frame.cpp`: the OFDM numbers, the
//! reference sequences (clause 9.2), the pilots (9.6), reserved tones (9.7), the Reed-Muller (32,16) headers
//! (7.2.2 and 8.2), the preamble cell order, the time interleaver (9.4.4) and the data slice geometry.
//! Carrier indices are absolute (multiples of the carrier spacing from 0 Hz), as in the standard.

use super::bicm::{cell_point, demap};
use onair_core::Complex32;
use std::sync::OnceLock;

pub const FFT: usize = 4096;
/// The 8 MHz raster's elementary rate, 64/7 Msample/s.
pub const SAMPLE_RATE: f64 = 64e6 / 7.0;
pub const CARRIER_SPACING: f64 = SAMPLE_RATE / FFT as f64;
/// K_L1: carriers of one L1 signalling block.
pub const L1_CARRIERS: i64 = 3408;
/// N_L1: data cells of an L1 block.
pub const L1_DATA_CELLS: usize = 2840;
pub const PREAMBLE_PILOT_SPACING: i64 = 6;
/// L_data.
pub const DATA_SYMBOLS: usize = 448;
pub const DY: i64 = 4;
pub const PREAMBLE_HEADER_CELLS: usize = 32;
pub const MAX_L1_INFO_PER_BLOCK: usize = 4759;
pub const MAX_L1_BITS: usize = 32766;
pub const PILOT_AMP: f32 = 7.0 / 3.0;

/// GUARD_INTERVAL 0 = 1/128 (32 samples), 1 = 1/64 (64 samples).
pub fn guard_samples(gi: u8) -> usize {
    if gi == 1 { 64 } else { 32 }
}
pub fn symbol_samples(gi: u8) -> usize {
    FFT + guard_samples(gi)
}
/// D_X.
pub fn dx(gi: u8) -> i64 {
    if gi == 1 { 12 } else { 24 }
}
/// A_PP.
pub fn preamble_pilot_amp(gi: u8) -> f32 {
    if gi == 1 { 4.0 / 3.0 } else { 6.0 / 5.0 }
}
pub fn symbol_seconds(gi: u8) -> f64 {
    symbol_samples(gi) as f64 / SAMPLE_RATE
}

#[inline]
pub fn floor_mod(a: i64, b: i64) -> i64 {
    a.rem_euclid(b)
}
#[inline]
pub fn floor_div(a: i64, b: i64) -> i64 {
    a.div_euclid(b)
}

// ---------------------------------------------------------------- reference sequences (clause 9.2)
fn data_prbs() -> &'static [u8; 2047] {
    static P: OnceLock<[u8; 2047]> = OnceLock::new();
    P.get_or_init(|| {
        let mut w = [0u8; 2047];
        let mut sr = 0x7FFu32;
        for v in w.iter_mut() {
            *v = (sr & 1) as u8;
            let fb = (sr ^ (sr >> 2)) & 1;
            sr = (sr >> 1) | (fb << 10);
        }
        w
    })
}
fn pilot_prbs_tab() -> &'static [u8; 1023] {
    static P: OnceLock<[u8; 1023]> = OnceLock::new();
    P.get_or_init(|| {
        let mut w = [0u8; 1023];
        let mut sr = 0x3FFu32;
        for v in w.iter_mut() {
            *v = (sr & 1) as u8;
            let fb = (sr ^ (sr >> 3)) & 1;
            sr = (sr >> 1) | (fb << 9);
        }
        w
    })
}

/// w_k: PRBS X^11 + X^2 + 1 at the absolute carrier k.
pub fn data_scramble(k: i64) -> u8 {
    data_prbs()[floor_mod(k, 2047) as usize]
}
/// w'_i: PRBS X^10 + X^3 + 1.
pub fn pilot_prbs(i: i64) -> u8 {
    pilot_prbs_tab()[floor_mod(i, 1023) as usize]
}

/// r_k of clause 9.2.3 for every k = 6 j of one L1 block.
#[derive(Clone)]
pub struct ReferenceBlock {
    block: i64,
    r: Vec<u8>,
}

impl Default for ReferenceBlock {
    fn default() -> Self {
        ReferenceBlock {
            block: i64::MIN,
            r: vec![0; (L1_CARRIERS / PREAMBLE_PILOT_SPACING) as usize],
        }
    }
}

impl ReferenceBlock {
    pub fn set(&mut self, block: i64) {
        if block == self.block {
            return;
        }
        self.block = block;
        let k0 = block * L1_CARRIERS;
        let mut prev = 0u8;
        for j in 0..(L1_CARRIERS / PREAMBLE_PILOT_SPACING) {
            let k = k0 + j * PREAMBLE_PILOT_SPACING;
            let wp = data_scramble(k) ^ pilot_prbs(j);
            let r = if j == 0 { wp } else { wp ^ prev };
            self.r[j as usize] = r;
            prev = r;
        }
    }
    /// k a multiple of 6 inside the block.
    pub fn bit(&self, k: i64) -> u8 {
        self.r[(floor_mod(k, L1_CARRIERS) / PREAMBLE_PILOT_SPACING) as usize]
    }
}

// ---------------------------------------------------------------- pilots of the data symbols (clause 9.6)
pub const CONTINUAL_PILOTS: [i64; 30] = [
    96, 216, 306, 390, 450, 486, 780, 804, 924, 1026, 1224, 1422, 1554, 1620, 1680, 1902, 1956,
    2016, 2142, 2220, 2310, 2424, 2466, 2736, 3048, 3126, 3156, 3228, 3294, 3366,
];

pub fn is_continual_pilot(k: i64) -> bool {
    static M: OnceLock<Vec<bool>> = OnceLock::new();
    let m = M.get_or_init(|| {
        let mut m = vec![false; L1_CARRIERS as usize];
        for c in CONTINUAL_PILOTS {
            m[c as usize] = true;
        }
        m
    });
    m[floor_mod(k, L1_CARRIERS) as usize]
}

/// Clause 9.6.2.1: k mod (D_X D_Y) = D_X (l_d mod D_Y).
pub fn is_scattered_pilot(k: i64, ld: usize, gi: u8) -> bool {
    let d = dx(gi);
    floor_mod(k, d * DY) == d * (ld as i64 % DY)
}

/// Clause 9.7, table 36.
pub const RESERVED_S0: [u16; 288] = [
    161, 243, 296, 405, 493, 584, 697, 741, 821, 934, 1021, 1160, 1215, 1312, 1417, 1462, 1591,
    1693, 1729, 1845, 1910, 1982, 2127, 2170, 2339, 2365, 2499, 2529, 2639, 2745, 2864, 2950, 2992,
    3119, 3235, 3255, 3559, 3620, 3754, 3835, 3943, 3975, 4061, 4210, 4270, 4371, 4417, 4502, 4640,
    4677, 4822, 4904, 5026, 5113, 5173, 5271, 5317, 5426, 5492, 5583, 5740, 5757, 5839, 5935, 6033,
    6146, 6212, 6369, 6454, 6557, 6597, 6711, 6983, 7047, 7173, 7202, 7310, 7421, 7451, 7579, 7666,
    7785, 7831, 7981, 8060, 8128, 8251, 8326, 8369, 8445, 8569, 8638, 8761, 8873, 8923, 9017, 9104,
    9239, 9283, 9368, 9500, 9586, 9683, 9782, 9794, 9908, 9989, 10123, 10327, 10442, 10535, 10658,
    10739, 10803, 10925, 11006, 11060, 11198, 11225, 11326, 11474, 11554, 11663, 11723, 11810,
    11902, 11987, 12027, 12117, 12261, 12320, 12419, 12532, 12646, 12676, 12808, 12915, 12941,
    13067, 13113, 13246, 13360, 13426, 13520, 13811, 13862, 13936, 14073, 14102, 14206, 14305,
    14408, 14527, 14555, 14650, 14755, 14816, 14951, 15031, 15107, 15226, 15326, 15392, 15484,
    15553, 15623, 15734, 15872, 15943, 16043, 16087, 16201, 16299, 16355, 16444, 16514, 16635,
    16723, 16802, 16912, 17150, 17285, 17387, 17488, 17533, 17603, 17708, 17793, 17932, 18026,
    18081, 18159, 18285, 18356, 18395, 18532, 18644, 18697, 18761, 18874, 18937, 19107, 19119,
    19251, 19379, 19414, 19522, 19619, 19691, 19748, 19875, 19935, 20065, 20109, 20261, 20315,
    20559, 20703, 20737, 20876, 20950, 21069, 21106, 21231, 21323, 21379, 21494, 21611, 21680,
    21796, 21805, 21958, 22027, 22091, 22167, 22324, 22347, 22459, 22551, 22691, 22761, 22822,
    22951, 22981, 23089, 23216, 23290, 23402, 23453, 23529, 23668, 23743, 24019, 24057, 24214,
    24249, 24335, 24445, 24554, 24619, 24704, 24761, 24847, 24947, 25089, 25205, 25274, 25352,
    25474, 25537, 25612, 25711, 25748, 25874, 25984, 26078, 26155, 26237, 26324, 26378, 26545,
    26623, 26720, 26774, 26855, 26953, 27021, 27123,
];

/// In data symbol l_d, carrier k is reserved when (k - D_X (l_d mod D_Y)) mod (8 K_L1) is in S0.
pub fn is_reserved_tone(k: i64, ld: usize, gi: u8) -> bool {
    static M: OnceLock<Vec<bool>> = OnceLock::new();
    let m = M.get_or_init(|| {
        let mut m = vec![false; 8 * L1_CARRIERS as usize];
        for v in RESERVED_S0 {
            m[v as usize] = true;
        }
        m
    });
    m[floor_mod(k - dx(gi) * (ld as i64 % DY), 8 * L1_CARRIERS) as usize]
}

// ---------------------------------------------------------------- Reed-Muller (32,16) (clause 7.2.2)
struct RmTables {
    g: [u32; 16],
}
const RM_SCR: [u8; 32] = [
    1, 1, 1, 1, 1, 0, 0, 1, 0, 1, 1, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 0, 0, 0, 1, 1,
];

fn rm() -> &'static RmTables {
    static T: OnceLock<RmTables> = OnceLock::new();
    T.get_or_init(|| {
        let mut x = [0u32; 6];
        x[0] = 0xFFFF_FFFF;
        for (m, xm) in x.iter_mut().enumerate().skip(1) {
            for j in 0..32 {
                if (j >> (5 - m)) & 1 != 0 {
                    *xm |= 1 << j;
                }
            }
        }
        let mut g = [0u32; 16];
        let mut n = 0;
        for xm in x {
            g[n] = xm;
            n += 1;
        }
        for a in 1..=5 {
            for b in a + 1..=5 {
                g[n] = x[a] & x[b];
                n += 1;
            }
        }
        RmTables { g }
    })
}

/// Bit i of the result is codeword bit lambda_i.
pub fn rm_encode(info: u16) -> u32 {
    let t = rm();
    let mut cw = 0;
    for i in 0..16 {
        if (info >> (15 - i)) & 1 != 0 {
            cw ^= t.g[i];
        }
    }
    cw
}

/// Soft decoder (llr > 0 = bit 0): the best information word and its correlation.
pub fn rm_decode(llr: &[f32; 32]) -> (u16, f32) {
    let t = rm();
    let mut best = f32::MIN;
    let mut best_info = 0u16;
    let mut h = [0f32; 32];
    for sec in 0..1024u32 {
        let mut cw2 = 0u32;
        for i in 0..10 {
            if (sec >> (9 - i)) & 1 != 0 {
                cw2 ^= t.g[6 + i];
            }
        }
        for j in 0..32 {
            h[j] = if (cw2 >> j) & 1 != 0 { -llr[j] } else { llr[j] };
        }
        let mut len = 1;
        while len < 32 {
            let mut i = 0;
            while i < 32 {
                for j in i..i + len {
                    let (a, b) = (h[j], h[j + len]);
                    h[j] = a + b;
                    h[j + len] = a - b;
                }
                i += 2 * len;
            }
            len <<= 1;
        }
        for (m, &v) in h.iter().enumerate() {
            if v.abs() > best {
                best = v.abs();
                let mut info = ((v < 0.0) as u16) << 15;
                for q in 1..=5 {
                    if (m >> (5 - q)) & 1 != 0 {
                        info |= 1 << (15 - q);
                    }
                }
                info |= sec as u16;
                best_info = info;
            }
        }
    }
    (best_info, best)
}

/// The header's cells: 32 QPSK cells, or 16 16-QAM cells (high efficiency mode).
pub fn encode_header(info: u16, hem: bool) -> Vec<Complex32> {
    let cw = rm_encode(info);
    let mut lam = [0u8; 32];
    let mut v = [0u8; 32];
    for i in 0..32 {
        lam[i] = ((cw >> i) & 1) as u8;
    }
    for i in 0..32 {
        v[(i + 2) % 32] = lam[i] ^ RM_SCR[(i + 2) % 32];
    }
    if !hem {
        (0..32)
            .map(|i| cell_point(0, ((lam[i] << 1) | v[i]) as u32))
            .collect()
    } else {
        (0..16)
            .map(|i| {
                cell_point(
                    1,
                    ((lam[2 * i] as u32) << 3)
                        | ((lam[2 * i + 1] as u32) << 2)
                        | ((v[2 * i] as u32) << 1)
                        | v[2 * i + 1] as u32,
                )
            })
            .collect()
    }
}

pub fn header_cells(hem: bool) -> usize {
    if hem { 16 } else { 32 }
}

fn header_branches(cells: &[Complex32], n0: Option<&[f32]>, hem: bool) -> ([f32; 32], [f32; 32]) {
    let mut up = [0f32; 32];
    let mut lo = [0f32; 32];
    let nc = header_cells(hem);
    if cells.len() < nc {
        return (up, lo);
    }
    let one = vec![1f32; nc];
    let n0 = n0.filter(|n| n.len() >= nc).unwrap_or(&one);
    let mut l = [0f32; 4];
    for i in 0..nc {
        demap(
            if hem { 1 } else { 0 },
            &cells[i..i + 1],
            &n0[i..i + 1],
            &mut l,
        );
        if !hem {
            up[i] = l[0];
            lo[(i + 30) % 32] = if RM_SCR[i] != 0 { -l[1] } else { l[1] };
        } else {
            up[2 * i] = l[0];
            up[2 * i + 1] = l[1];
            lo[(2 * i + 30) % 32] = if RM_SCR[2 * i] != 0 { -l[2] } else { l[2] };
            lo[(2 * i + 31) % 32] = if RM_SCR[2 * i + 1] != 0 { -l[3] } else { l[3] };
        }
    }
    (up, lo)
}

/// From equalised cells with their noise variance per real dimension: the information word and the agreement
/// (32 = perfect).
pub fn decode_header(cells: &[Complex32], n0: &[f32], hem: bool) -> (u16, f32) {
    let (up, lo) = header_branches(cells, Some(n0), hem);
    let mut llr = [0f32; 32];
    let mut mag = 0f32;
    for i in 0..32 {
        llr[i] = up[i] + lo[i];
        if !llr[i].is_finite() {
            llr[i] = 0.0;
        }
        mag += llr[i].abs();
    }
    let (info, m) = rm_decode(&llr);
    (info, if mag > 0.0 { 32.0 * m / mag } else { 0.0 })
}

/// A cheap test for a header at these cells: the correlation of the upper branch with the shifted, descrambled
/// lower branch (0 .. 1).
pub fn header_correlation(cells: &[Complex32], hem: bool) -> f32 {
    let (up, lo) = header_branches(cells, None, hem);
    let (mut s, mut a, mut b) = (0f64, 0f64, 0f64);
    for i in 0..32 {
        s += up[i] as f64 * lo[i] as f64;
        a += up[i] as f64 * up[i] as f64;
        b += lo[i] as f64 * lo[i] as f64;
    }
    if a > 0.0 && b > 0.0 {
        (s / (a * b).sqrt()) as f32
    } else {
        0.0
    }
}

/// FECFrame header fields (clause 7.2.1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FecFrameHeader {
    pub plp_id: u8,
    pub fec_type: u8,
    pub modulation: u8,
    pub cod: u8,
    pub counter: u8,
}

impl FecFrameHeader {
    pub fn pack(&self) -> u16 {
        (self.plp_id as u16) << 8
            | ((self.fec_type as u16 & 1) << 7)
            | ((self.modulation as u16 & 7) << 4)
            | ((self.cod as u16 & 7) << 1)
            | (self.counter as u16 & 1)
    }
    pub fn unpack(v: u16) -> Self {
        FecFrameHeader {
            plp_id: (v >> 8) as u8,
            fec_type: ((v >> 7) & 1) as u8,
            modulation: ((v >> 4) & 7) as u8,
            cod: ((v >> 1) & 7) as u8,
            counter: (v & 1) as u8,
        }
    }
}

/// Preamble header (clause 8.2): L1_INFO_SIZE 14, L1_TI_MODE 2.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PreambleHeader {
    pub l1_info_size: usize,
    pub ti_mode: u8,
}

impl PreambleHeader {
    pub fn pack(&self) -> u16 {
        ((self.l1_info_size as u16 & 0x3FFF) << 2) | (self.ti_mode as u16 & 3)
    }
    pub fn unpack(v: u16) -> Self {
        PreambleHeader {
            l1_info_size: (v >> 2) as usize,
            ti_mode: (v & 3) as u8,
        }
    }
}

// ---------------------------------------------------------------- preamble and time interleaver
/// Data cell index of the preamble carrier kk = k mod 3408 (not a pilot).
pub fn preamble_cell_index(kk: i64) -> usize {
    (kk - (kk + 5) / 6) as usize
}

/// The write order of the time interleaver: (row, column) of input cell i.
pub fn ti_write_order(depth: usize, width: usize) -> Vec<(usize, usize)> {
    (0..depth * width)
        .map(|i| {
            let c = i % width;
            let t = c % depth;
            ((t + i / width) % depth, c)
        })
        .collect()
}

// ---------------------------------------------------------------- data slice geometry (clause 9.4)
#[derive(Clone, Debug, Default)]
pub struct SliceCells {
    pub k_min: i64,
    pub k_max: i64,
    pub gi: u8,
    pub notches: Vec<(i64, i64)>,
    pub sys_k_min: i64,
    pub sys_k_max: i64,
    pub reserved_tones: bool,
}

impl SliceCells {
    pub fn is_notch(&self, k: i64) -> bool {
        self.notches.iter().any(|n| k >= n.0 && k <= n.1)
    }
    pub fn is_edge_pilot(&self, k: i64) -> bool {
        k == self.sys_k_min
            || k == self.sys_k_max
            || self.notches.iter().any(|n| k == n.0 - 1 || k == n.1 + 1)
    }
    pub fn is_pilot(&self, k: i64, ld: usize) -> bool {
        self.is_edge_pilot(k) || is_continual_pilot(k) || is_scattered_pilot(k, ld, self.gi)
    }
    pub fn is_data(&self, k: i64, ld: usize) -> bool {
        !self.is_notch(k)
            && !self.is_pilot(k, ld)
            && !(self.reserved_tones && is_reserved_tone(k, ld, self.gi))
    }
    /// The data carriers of data symbol ld, increasing.
    pub fn data_carriers(&self, ld: usize) -> Vec<i64> {
        (self.k_min..=self.k_max)
            .filter(|&k| self.is_data(k, ld))
            .collect()
    }
    pub fn width(&self) -> usize {
        (self.k_max - self.k_min + 1).max(0) as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rm_roundtrip() {
        for info in [0u16, 1, 0x1234, 0xFFFF, 0x8001, 0x5A5A] {
            for hem in [false, true] {
                let cells = encode_header(info, hem);
                let n0 = vec![0.05f32; cells.len()];
                let (v, m) = decode_header(&cells, &n0, hem);
                assert_eq!(v, info);
                assert!(m > 31.0);
                let hc = header_correlation(&cells, hem);
                assert!(hc > 0.5, "{info} {hem} {hc}");
            }
        }
    }

    #[test]
    fn preamble_cells_cover_block() {
        let mut seen = vec![false; L1_DATA_CELLS];
        for kk in 0..L1_CARRIERS {
            if kk % 6 != 0 {
                seen[preamble_cell_index(kk)] = true;
            }
        }
        assert!(seen.iter().all(|&s| s));
    }
}
