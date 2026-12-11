// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T (EN 300 744) building blocks, port of `core/src/dvbt/dvbt.cpp`: parameters, carrier tables, TPS coding, the
//! constellations, and both directions of the channel coding (energy dispersal, Reed-Solomon (204,188), the Forney
//! interleaver, the punctured (171,133) code, the bit and symbol interleavers, the demapper, depuncturing and Viterbi).
//! With annex F (DVB-H): the 4K mode and the in-depth interleaver.
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_fec::rs::RsCode;
use rayon::prelude::*;
use std::sync::OnceLock;

pub const MODE_2K: u8 = 0;
pub const MODE_8K: u8 = 1;
pub const MODE_4K: u8 = 2;

/// Transmission parameters (the TPS fields).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Params {
    /// 0 2K, 1 8K, 2 4K.
    pub mode: u8,
    /// 0 1/32, 1 1/16, 2 1/8, 3 1/4.
    pub guard: u8,
    /// 0 QPSK, 1 16-QAM, 2 64-QAM.
    pub modulation: u8,
    /// 0 non-hierarchical, 1/2/3 alpha 1/2/4.
    pub hier: u8,
    /// Code rates 0..4 = 1/2 2/3 3/4 5/6 7/8.
    pub cr_hp: u8,
    pub cr_lp: u8,
    pub cell_id: u16,
    pub cell_id_length: bool,
    pub indepth: bool,
    pub dvbh: bool,
    pub time_slicing: bool,
    pub mpe_fec: bool,
}

impl Params {
    /// The fields that change the signal (what a receiver must follow).
    pub fn same_layout(&self, o: &Params) -> bool {
        self.mode == o.mode
            && self.guard == o.guard
            && self.modulation == o.modulation
            && self.hier == o.hier
            && self.cr_hp == o.cr_hp
            && self.cr_lp == o.cr_lp
            && self.indepth == o.indepth
    }
}

pub fn fft_n(mode: u8) -> usize {
    match mode {
        MODE_8K => 8192,
        MODE_4K => 4096,
        _ => 2048,
    }
}
pub fn carriers_k(mode: u8) -> usize {
    match mode {
        MODE_8K => 6817,
        MODE_4K => 3409,
        _ => 1705,
    }
}
pub fn data_carriers(mode: u8) -> usize {
    match mode {
        MODE_8K => 6048,
        MODE_4K => 3024,
        _ => 1512,
    }
}
pub fn guard_samples(mode: u8, guard: u8) -> usize {
    fft_n(mode) >> (5 - guard.min(3) as usize)
}
pub fn bits_per_cell(modulation: u8) -> usize {
    2 * (modulation.min(2) as usize + 1)
}
pub fn alpha_of(hier: u8) -> i32 {
    match hier {
        2 => 2,
        3 => 4,
        _ => 1,
    }
}
/// Symbols per in-depth interleaver block (1 for the native interleaver).
pub fn interleaver_symbols(p: &Params) -> usize {
    if p.indepth && p.mode != MODE_8K {
        if p.mode == MODE_4K { 2 } else { 4 }
    } else {
        1
    }
}
/// Is the interleaver block starting at symbol `sym` of frame `frame` an odd one?
pub fn interleaver_odd(p: &Params, frame: usize, sym: usize) -> bool {
    let b = interleaver_symbols(p);
    (((frame & 3) * 68 + sym) / b) & 1 == 1
}
pub const SYMBOLS_PER_FRAME: usize = 68;

const RATE: [f64; 5] = [1.0 / 2.0, 2.0 / 3.0, 3.0 / 4.0, 5.0 / 6.0, 7.0 / 8.0];
/// Transport stream bit rate of the high-priority stream at OFDM sample rate `fs`.
pub fn net_bitrate(p: &Params, fs: f64) -> f64 {
    let sym = (fft_n(p.mode) + guard_samples(p.mode, p.guard)) as f64 / fs;
    let bits = if p.hier != 0 {
        2
    } else {
        bits_per_cell(p.modulation)
    };
    data_carriers(p.mode) as f64 * bits as f64 * RATE[p.cr_hp.min(4) as usize] * (188.0 / 204.0)
        / sym
}

pub fn guard_name(g: u8) -> &'static str {
    ["1/32", "1/16", "1/8", "1/4"]
        .get(g as usize)
        .copied()
        .unwrap_or("?")
}
pub fn mod_name(m: u8) -> &'static str {
    ["QPSK", "16-QAM", "64-QAM"]
        .get(m as usize)
        .copied()
        .unwrap_or("?")
}
pub fn rate_name(r: u8) -> &'static str {
    ["1/2", "2/3", "3/4", "5/6", "7/8"]
        .get(r as usize)
        .copied()
        .unwrap_or("?")
}
pub fn mode_name(m: u8) -> &'static str {
    ["2K", "8K", "4K"].get(m as usize).copied().unwrap_or("?")
}

// ============================================================================ carrier tables (4.5)
const CP2K: [u16; 45] = [
    0, 48, 54, 87, 141, 156, 192, 201, 255, 279, 282, 333, 432, 450, 483, 525, 531, 618, 636, 714,
    759, 765, 780, 804, 873, 888, 918, 939, 942, 969, 984, 1050, 1101, 1107, 1110, 1137, 1140,
    1146, 1206, 1269, 1323, 1377, 1491, 1683, 1704,
];
const CP8K: [u16; 177] = [
    0, 48, 54, 87, 141, 156, 192, 201, 255, 279, 282, 333, 432, 450, 483, 525, 531, 618, 636, 714,
    759, 765, 780, 804, 873, 888, 918, 939, 942, 969, 984, 1050, 1101, 1107, 1110, 1137, 1140,
    1146, 1206, 1269, 1323, 1377, 1491, 1683, 1704, 1752, 1758, 1791, 1845, 1860, 1896, 1905, 1959,
    1983, 1986, 2037, 2136, 2154, 2187, 2229, 2235, 2322, 2340, 2418, 2463, 2469, 2484, 2508, 2577,
    2592, 2622, 2643, 2646, 2673, 2688, 2754, 2805, 2811, 2814, 2841, 2844, 2850, 2910, 2973, 3027,
    3081, 3195, 3387, 3408, 3456, 3462, 3495, 3549, 3564, 3600, 3609, 3663, 3687, 3690, 3741, 3840,
    3858, 3891, 3933, 3939, 4026, 4044, 4122, 4167, 4173, 4188, 4212, 4281, 4296, 4326, 4347, 4350,
    4377, 4392, 4458, 4509, 4515, 4518, 4545, 4548, 4554, 4614, 4677, 4731, 4785, 4899, 5091, 5112,
    5160, 5166, 5199, 5253, 5268, 5304, 5313, 5367, 5391, 5394, 5445, 5544, 5562, 5595, 5637, 5643,
    5730, 5748, 5826, 5871, 5877, 5892, 5916, 5985, 6000, 6030, 6051, 6054, 6081, 6096, 6162, 6213,
    6219, 6222, 6249, 6252, 6258, 6318, 6381, 6435, 6489, 6603, 6795, 6816,
];
const TPS2K: [u16; 17] = [
    34, 50, 209, 346, 413, 569, 595, 688, 790, 901, 1073, 1219, 1262, 1286, 1469, 1594, 1687,
];
const TPS8K: [u16; 68] = [
    34, 50, 209, 346, 413, 569, 595, 688, 790, 901, 1073, 1219, 1262, 1286, 1469, 1594, 1687, 1738,
    1754, 1913, 2050, 2117, 2273, 2299, 2392, 2494, 2605, 2777, 2923, 2966, 2990, 3173, 3298, 3391,
    3442, 3458, 3617, 3754, 3821, 3977, 4003, 4096, 4198, 4309, 4481, 4627, 4670, 4694, 4877, 5002,
    5095, 5146, 5162, 5321, 5458, 5525, 5681, 5707, 5800, 5902, 6013, 6185, 6331, 6374, 6398, 6581,
    6706, 6799,
];

/// The continual pilot carriers (4K: the 8K ones below Kmax = 3408, annex F).
pub fn continual_pilots(mode: u8) -> &'static [u16] {
    match mode {
        MODE_8K => &CP8K,
        MODE_4K => &CP8K[..89],
        _ => &CP2K,
    }
}
pub fn tps_carriers(mode: u8) -> &'static [u16] {
    match mode {
        MODE_8K => &TPS8K,
        MODE_4K => &TPS8K[..34],
        _ => &TPS2K,
    }
}
/// The pilot reference sequence w_k, k = 0..6816.
pub fn prbs_w() -> &'static [u8] {
    static W: OnceLock<Vec<u8>> = OnceLock::new();
    W.get_or_init(|| {
        let mut reg: u32 = 0x7FF;
        (0..6817)
            .map(|_| {
                let v = (reg & 1) as u8;
                let nb = ((reg >> 2) ^ reg) & 1;
                reg = (reg >> 1) | (nb << 10);
                v
            })
            .collect()
    })
}
/// Pilot value of carrier k (real): 4/3 * 2 * (1/2 - w_k).
pub fn pilot_value(k: usize) -> f32 {
    if prbs_w()[k] != 0 {
        -4.0 / 3.0
    } else {
        4.0 / 3.0
    }
}
pub const ROLE_DATA: u8 = 0;
pub const ROLE_SCATTERED: u8 = 1;
pub const ROLE_CONTINUAL: u8 = 2;
pub const ROLE_TPS: u8 = 3;
/// The role of every carrier of symbol `sym` (0 data, 1 scattered, 2 continual, 3 TPS).
pub fn carrier_roles(mode: u8, sym: usize, roles: &mut Vec<u8>) {
    let k = carriers_k(mode);
    roles.clear();
    roles.resize(k, ROLE_DATA);
    let mut i = 3 * (sym % 4);
    while i < k {
        roles[i] = ROLE_SCATTERED;
        i += 12;
    }
    for &c in continual_pilots(mode) {
        roles[c as usize] = ROLE_CONTINUAL;
    }
    for &c in tps_carriers(mode) {
        roles[c as usize] = ROLE_TPS;
    }
}

// ============================================================================ TPS (4.6)
fn put_bits(s: &mut [u8; 68], first: usize, last: usize, mut v: u32) {
    for i in (first..=last).rev() {
        s[i] = (v & 1) as u8;
        v >>= 1;
    }
}

fn tps_bch(s: &mut [u8; 68]) {
    let mut reg: u32 = 0;
    let mut inp = [0u8; 113];
    inp[60..113].copy_from_slice(&s[1..54]);
    for &b in inp.iter() {
        let fb = (b as u32 ^ reg) & 1;
        reg >>= 1;
        reg |= fb << 13;
        reg ^= (fb << 12) ^ (fb << 11) ^ (fb << 9) ^ (fb << 8) ^ (fb << 7) ^ (fb << 5) ^ (fb << 4);
    }
    for i in 0..14 {
        s[54 + i] = ((reg >> i) & 1) as u8;
    }
}

fn tps_sync(b: &[u8]) -> Option<bool> {
    let v = b[..16].iter().fold(0u32, |v, &x| (v << 1) | (x & 1) as u32);
    match v {
        0x35EE => Some(false),
        0xCA11 => Some(true),
        _ => None,
    }
}

/// A decoded TPS block.
#[derive(Clone, Copy, Debug)]
pub struct Tps {
    pub params: Params,
    /// Frame number in the super-frame (0..3).
    pub frame: usize,
    /// The cell id byte this frame carries (high byte in even frames, low byte in odd ones).
    pub cell_byte: u8,
}

// ============================================================================ transmit chain
/// The energy dispersal sequence, 8 packets x 188 bytes (byte 0 of each unused).
pub fn dispersal() -> &'static [[u8; 188]; 8] {
    static D: OnceLock<[[u8; 188]; 8]> = OnceLock::new();
    D.get_or_init(|| {
        let mut reg: u32 = 0xA9;
        let mut clock8 = || {
            let mut res = 0u8;
            for _ in 0..8 {
                let fb = ((reg >> 13) ^ (reg >> 14)) & 1;
                reg = ((reg << 1) | fb) & 0x7FFF;
                res = (res << 1) | fb as u8;
            }
            res
        };
        let mut b = [[0u8; 188]; 8];
        for g in b.iter_mut() {
            for v in g.iter_mut().skip(1) {
                *v = clock8();
            }
            clock8();
        }
        b
    })
}

/// Reed-Solomon (204,188,t=8) of DVB-T.
pub static RS: RsCode<16> = RsCode::new();

/// Forney convolutional interleaver, I = 12, M = 17 (the de-interleaver with `inverse`).
#[derive(Clone)]
pub struct ConvInterleaver {
    fifo: Vec<Vec<u8>>,
    pos: Vec<usize>,
    branch: usize,
}

const PUNCT: [[u8; 7]; 5] = [
    [3, 0, 0, 0, 0, 0, 0],
    [3, 2, 0, 0, 0, 0, 0],
    [3, 2, 1, 0, 0, 0, 0],
    [3, 2, 1, 2, 1, 0, 0],
    [3, 2, 2, 2, 1, 2, 1],
];
const PUNCT_LEN: [usize; 5] = [1, 2, 3, 5, 7];

/// The convolutional code (171,133) with puncturing.
pub struct InnerEncoder {
    rate: usize,
    reg: u32,
    step: usize,
}

const BRANCH_OFF: [usize; 6] = [0, 63, 105, 42, 21, 84];

fn branch_of(k: usize, v: usize) -> usize {
    (k / (v / 2)) + 2 * (k % (v / 2))
}

/// Bit interleaver, non-hierarchical: coded bits (blocks of 126 v) -> words of v bits (MSB first).
pub fn bit_interleave(coded: &[u8], modulation: u8, words: &mut Vec<u8>) {
    let v = bits_per_cell(modulation);
    let blocks = coded.len() / (126 * v);
    for b in 0..blocks {
        let blk = &coded[b * 126 * v..(b + 1) * 126 * v];
        // branch e of bit k of input word i
        let mut br = [[0u8; 126]; 6];
        for i in 0..126 {
            for k in 0..v {
                br[branch_of(k, v)][i] = blk[i * v + k];
            }
        }
        for w in 0..126 {
            let mut val = 0u8;
            for (e, row) in br.iter().enumerate().take(v) {
                val = (val << 1) | row[(w + BRANCH_OFF[e]) % 126];
            }
            words.push(val);
        }
    }
}

fn lp_branch(j: usize, v: usize) -> usize {
    let u = v - 2;
    (j % u) / (u / 2) + 2 * (j % (u / 2)) + 2
}

/// Hierarchical: the HP stream through branches I0, I1, the LP stream through I2..Iv-1.
pub fn bit_interleave_hier(hp: &[u8], lp: &[u8], modulation: u8, words: &mut Vec<u8>) -> usize {
    let v = bits_per_cell(modulation);
    let u = v - 2;
    let blocks = (hp.len() / 252).min(lp.len() / (126 * u));
    for b in 0..blocks {
        let mut br = [[0u8; 126]; 6];
        for i in 0..126 {
            for k in 0..2 {
                br[k][i] = hp[(b * 126 + i) * 2 + k];
            }
            for j in 0..u {
                br[lp_branch(j, v)][i] = lp[(b * 126 + i) * u + j];
            }
        }
        for w in 0..126 {
            let mut val = 0u8;
            for (e, row) in br.iter().enumerate().take(v) {
                val = (val << 1) | row[(w + BRANCH_OFF[e]) % 126];
            }
            words.push(val);
        }
    }
    blocks
}

// ============================================================================ receive chain
/// Per-axis LLR tables of a constellation: for label bit j, the axis it moves and f(y) = min(bit 1) - min(bit 0) of
/// the squared distance on that axis, sampled on a grid (linear interpolation in between: the function is piecewise
/// linear with its corners half-way between levels).
pub struct Demapper {
    pub nbits: usize,
    axis: [u8; 6],
    lut: Vec<Vec<f32>>,
    r: f32,
    scale: f32,
}

const GRID: usize = 2048;

/// Undo the symbol interleaver (cells and their noise) for a block of `n` cells with permutation `h`.
pub fn symbol_deinterleave(
    h: &[u32],
    odd: bool,
    cin: &[Complex32],
    nin: &[f32],
    cout: &mut [Complex32],
    nout: &mut [f32],
) {
    let n = h.len().min(cin.len()).min(cout.len());
    if odd {
        for q in 0..n {
            let d = h[q] as usize;
            cout[d] = cin[q];
            nout[d] = nin[q];
        }
    } else {
        for q in 0..n {
            let s = h[q] as usize;
            cout[q] = cin[s];
            nout[q] = nin[s];
        }
    }
}

/// The bit de-interleaver permutation of a 126-word block: out[i v + k] = in[perm].
fn bit_deint_perm(v: usize) -> &'static [u16] {
    static P: [OnceLock<Vec<u16>>; 3] = [OnceLock::new(), OnceLock::new(), OnceLock::new()];
    P[v / 2 - 1].get_or_init(|| {
        let mut p = vec![0u16; 126 * v];
        for i in 0..126 {
            for k in 0..v {
                let e = branch_of(k, v);
                p[i * v + k] = (((i + 126 - BRANCH_OFF[e]) % 126) * v + e) as u16;
            }
        }
        p
    })
}

/// Undo the bit interleaver on demapper LLRs (`v` per word, whole blocks of 126 words); appends to `out`.
pub fn bit_deinterleave(inp: &[f32], v: usize, out: &mut Vec<f32>) {
    let p = bit_deint_perm(v);
    let bl = 126 * v;
    for blk in inp.chunks_exact(bl) {
        out.extend(p.iter().map(|&i| blk[i as usize]));
    }
}

/// The LP stream back out of the demapper LLRs (v per word): v - 2 per word, appended.
pub fn bit_deinterleave_lp(inp: &[f32], v: usize, out: &mut Vec<f32>) {
    let u = v - 2;
    for blk in inp.chunks_exact(126 * v) {
        for i in 0..126 {
            for j in 0..u {
                let e = lp_branch(j, v);
                out.push(blk[((i + 126 - BRANCH_OFF[e]) % 126) * v + e]);
            }
        }
    }
}

mod tps_decode;
pub use tps_decode::*;
