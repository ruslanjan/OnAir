// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T (EN 300 744) building blocks, port of `core/src/dvbt/dvbt.cpp`: parameters, carrier tables, TPS coding, the
//! constellations, and both directions of the channel coding (energy dispersal, Reed-Solomon (204,188), the Forney
//! interleaver, the punctured (171,133) code, the bit and symbol interleavers, the demapper, depuncturing and Viterbi).
//! With annex F (DVB-H): the 4K mode and the in-depth interleaver.

use onair_core::Complex32;
use onair_fec::rs::RsCode;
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

/// The 68 TPS bits of frame `frame` (0..3 in the super-frame).
pub fn tps_bits(p: &Params, frame: usize) -> [u8; 68] {
    let mut s = [0u8; 68];
    s[0] = prbs_w()[0];
    let odd = frame & 1 == 1;
    put_bits(&mut s, 1, 16, if odd { 0xCA11 } else { 0x35EE });
    put_bits(
        &mut s,
        17,
        22,
        if p.dvbh {
            0x21
        } else if p.cell_id_length {
            0x1F
        } else {
            0x17
        },
    );
    put_bits(&mut s, 23, 24, (frame & 3) as u32);
    put_bits(&mut s, 25, 26, p.modulation as u32);
    put_bits(&mut s, 27, 27, (p.indepth && p.mode != MODE_8K) as u32);
    put_bits(&mut s, 28, 29, p.hier as u32);
    put_bits(&mut s, 30, 32, p.cr_hp as u32);
    put_bits(&mut s, 33, 35, p.cr_lp as u32);
    put_bits(&mut s, 36, 37, p.guard as u32);
    put_bits(&mut s, 38, 39, p.mode as u32);
    put_bits(
        &mut s,
        40,
        47,
        if odd {
            (p.cell_id & 0xFF) as u32
        } else {
            (p.cell_id >> 8) as u32
        },
    );
    put_bits(&mut s, 48, 48, (p.dvbh && p.time_slicing) as u32);
    put_bits(&mut s, 49, 49, (p.dvbh && p.mpe_fec) as u32);
    put_bits(&mut s, 50, 53, 0);
    tps_bch(&mut s);
    s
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

/// Checks a 68-bit block (sync word, BCH, allowing `max_fix` bit errors) and reads it.
pub fn tps_decode(bits: &[u8], max_fix: usize) -> Option<Tps> {
    if bits.len() < 68 {
        return None;
    }
    let mut s = [0u8; 68];
    for i in 0..68 {
        s[i] = bits[i] & 1;
    }
    let valid = |s: &[u8; 68]| -> bool {
        if tps_sync(&s[1..17]).is_none() {
            return false;
        }
        let mut c = *s;
        tps_bch(&mut c);
        c[54..] == s[54..]
    };
    let mut ok = valid(&s);
    let mut i = 1;
    while !ok && max_fix >= 1 && i < 68 {
        s[i] ^= 1;
        ok = valid(&s);
        let mut j = i + 1;
        while !ok && max_fix >= 2 && j < 68 {
            s[j] ^= 1;
            ok = valid(&s);
            if !ok {
                s[j] ^= 1;
            }
            j += 1;
        }
        if !ok {
            s[i] ^= 1;
        }
        i += 1;
    }
    if !ok {
        return None;
    }
    let odd = tps_sync(&s[1..17])?;
    let get = |a: usize, b: usize| s[a..=b].iter().fold(0u32, |v, &x| (v << 1) | x as u32);
    let len = get(17, 22);
    let mut p = Params {
        cell_id_length: len == 0x1F || len == 0x21,
        dvbh: len == 0x21,
        ..Params::default()
    };
    let frame = get(23, 24) as usize;
    if odd != (frame & 1 == 1) {
        return None;
    }
    p.modulation = get(25, 26) as u8;
    p.indepth = get(27, 27) != 0;
    p.hier = get(28, 29) as u8;
    p.cr_hp = get(30, 32) as u8;
    p.cr_lp = get(33, 35) as u8;
    p.guard = get(36, 37) as u8;
    p.mode = get(38, 39) as u8;
    p.time_slicing = p.dvbh && get(48, 48) != 0;
    p.mpe_fec = p.dvbh && get(49, 49) != 0;
    // without hierarchy the LP rate field may hold anything (a reserved value on some transmitters): take the HP rate
    if p.hier == 0 && p.cr_lp > 4 {
        p.cr_lp = p.cr_hp;
    }
    if p.modulation > 2
        || p.cr_hp > 4
        || p.cr_lp > 4
        || p.mode > 2
        || (p.indepth && p.mode == MODE_8K)
    {
        return None;
    }
    if !p.indepth || p.mode == MODE_8K {
        p.indepth = false;
    }
    Some(Tps {
        params: p,
        frame,
        cell_byte: get(40, 47) as u8,
    })
}

// ============================================================================ constellation (4.3.5)
/// Label -> point for `modulation` and `hier` (unit mean power for alpha 1).
pub fn constellation(modulation: u8, hier: u8) -> Vec<Complex32> {
    let m = bits_per_cell(modulation);
    let size = 1usize << m;
    let alpha = alpha_of(hier);
    let norm: f32 = match (m, alpha) {
        (2, _) => 1.0 / 2f32.sqrt(),
        (4, 1) => 1.0 / 10f32.sqrt(),
        (4, 2) => 1.0 / 20f32.sqrt(),
        (4, _) => 1.0 / 52f32.sqrt(),
        (_, 1) => 1.0 / 42f32.sqrt(),
        (_, 2) => 1.0 / 60f32.sqrt(),
        _ => 1.0 / 108f32.sqrt(),
    };
    let bpa = m / 2;
    let spa = ((size as f64).sqrt().round() as i32) / 2 - 1;
    let mut pts = vec![Complex32::new(0.0, 0.0); size];
    let low = (1usize << (bpa - 1)) - 1;
    for i in 0..size {
        let q = (i >> (2 * (bpa - 1))) & 3;
        let sign0 = if q >> 1 != 0 { -1 } else { 1 };
        let sign1 = if q & 1 != 0 { -1 } else { 1 };
        let mut x = (i >> (bpa - 1)) & low;
        let mut y = i & low;
        let xval = alpha + (spa - x as i32) * 2;
        let yval = alpha + (spa - y as i32) * 2;
        let val = (((x >> 1) ^ x) << (bpa - 1)) | ((y >> 1) ^ y);
        x = 0;
        y = 0;
        for j in 0..bpa - 1 {
            x += ((val >> (1 + 2 * j)) & 1) << j;
            y += ((val >> (2 * j)) & 1) << j;
        }
        let v = (q << (2 * (bpa - 1))) + (x << (bpa - 1)) + y;
        pts[v] = Complex32::new((sign0 * xval) as f32 * norm, (sign1 * yval) as f32 * norm);
    }
    pts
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

impl ConvInterleaver {
    pub fn new(inverse: bool) -> Self {
        let fifo = (0..12)
            .map(|j| vec![0u8; 17 * if inverse { 11 - j } else { j }])
            .collect();
        ConvInterleaver {
            fifo,
            pos: vec![0; 12],
            branch: 0,
        }
    }
    /// One byte through the current branch.
    #[inline]
    pub fn push(&mut self, b: u8) -> u8 {
        let j = self.branch;
        self.branch = if j == 11 { 0 } else { j + 1 };
        let f = &mut self.fifo[j];
        if f.is_empty() {
            return b;
        }
        let p = self.pos[j];
        let out = f[p];
        f[p] = b;
        self.pos[j] = if p + 1 == f.len() { 0 } else { p + 1 };
        out
    }
    pub fn process(&mut self, data: &mut [u8]) {
        for b in data.iter_mut() {
            *b = self.push(*b);
        }
    }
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

impl InnerEncoder {
    pub fn new(rate: u8) -> Self {
        InnerEncoder {
            rate: (rate as usize).min(4),
            reg: 0,
            step: 0,
        }
    }
    /// Start inside the puncturing pattern.
    pub fn set_phase(&mut self, step: usize) {
        self.step = step;
    }
    /// Info bits (one per byte) -> punctured coded bits (appended).
    pub fn encode(&mut self, bits: &[u8], coded: &mut Vec<u8>) {
        let k = PUNCT_LEN[self.rate];
        for &b in bits {
            self.reg |= ((b & 1) as u32) << 7;
            self.reg >>= 1;
            let x = ((self.reg & 0x79).count_ones() & 1) as u8;
            let y = ((self.reg & 0x5B).count_ones() & 1) as u8;
            let pat = PUNCT[self.rate][self.step % k];
            self.step = (self.step + 1) % k;
            if pat & 1 != 0 {
                coded.push(x);
            }
            if pat & 2 != 0 {
                coded.push(y);
            }
        }
    }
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

/// The symbol interleaver permutation H(q) (4K: table F.1).
pub fn symbol_permutation(mode: u8) -> &'static [u32] {
    static H: [OnceLock<Vec<u32>>; 3] = [OnceLock::new(), OnceLock::new(), OnceLock::new()];
    let mode = mode.min(2);
    H[mode as usize].get_or_init(|| {
        const P2K: [usize; 10] = [4, 3, 9, 6, 2, 8, 1, 5, 7, 0];
        const P4K: [usize; 11] = [6, 3, 0, 9, 4, 2, 1, 8, 5, 10, 7];
        const P8K: [usize; 12] = [7, 1, 4, 2, 9, 6, 8, 10, 0, 3, 11, 5];
        let mmax = fft_n(mode);
        let nmax = data_carriers(mode);
        let nr = match mode {
            MODE_8K => 13,
            MODE_4K => 12,
            _ => 11,
        };
        let bp: &[usize] = match mode {
            MODE_8K => &P8K,
            MODE_4K => &P4K,
            _ => &P2K,
        };
        let mask = (1u32 << nr) - 1;
        let mut reg: u32 = 1;
        let mut h = Vec::with_capacity(nmax);
        for i in 0..mmax {
            let mut r = 0;
            if i >= 2 {
                if i > 2 {
                    let nb = match mode {
                        MODE_8K => (reg ^ (reg >> 1) ^ (reg >> 4) ^ (reg >> 6)) & 1,
                        MODE_4K => (reg ^ (reg >> 2)) & 1,
                        _ => (reg ^ (reg >> 3)) & 1,
                    };
                    reg = ((reg >> 1) | (nb << (nr - 2))) & mask;
                }
                r = reg;
            }
            let mut nrv = 0u32;
            for (k, &b) in bp.iter().enumerate().take(nr - 1) {
                nrv |= ((r >> k) & 1) << b;
            }
            let v = (((i % 2) as u32) << (nr - 1)) + nrv;
            if (v as usize) < nmax {
                h.push(v);
            }
        }
        h
    })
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

impl Demapper {
    pub fn new(pts: &[Complex32]) -> Demapper {
        let size = pts.len().max(2);
        let m = size.trailing_zeros() as usize;
        let mx = pts
            .iter()
            .map(|p| p.re.abs().max(p.im.abs()))
            .fold(0.0f32, f32::max);
        let r = mx + 1.2;
        let scale = GRID as f32 / (2.0 * r);
        let mut axis = [0u8; 6];
        let mut lut = Vec::new();
        for j in 0..m {
            let sh = m - 1 - j;
            let moves_re = (0..size).any(|i| (pts[i].re - pts[i ^ (1 << sh)].re).abs() > 1e-6);
            axis[j] = if moves_re { 0 } else { 1 };
            let t: Vec<f32> = (0..=GRID + 1)
                .map(|g| {
                    let y = -r + g as f32 / scale;
                    let (mut m0, mut m1) = (f32::MAX, f32::MAX);
                    for (i, p) in pts.iter().enumerate() {
                        let c = if moves_re { p.re } else { p.im };
                        let e = (y - c) * (y - c);
                        if (i >> sh) & 1 == 1 {
                            m1 = m1.min(e);
                        } else {
                            m0 = m0.min(e);
                        }
                    }
                    m1 - m0
                })
                .collect();
            lut.push(t);
        }
        Demapper {
            nbits: m,
            axis,
            lut,
            r,
            scale,
        }
    }

    /// LLRs (> 0: bit 0) of `count` cells, `llr[c * m + j]`, j = 0 the MSB; `n0` the noise variance per cell.
    pub fn demap(&self, cells: &[Complex32], n0: &[f32], llr: &mut [f32]) {
        let m = self.nbits;
        let hi = GRID as f32 - 0.001;
        for (c, (y, &nz)) in cells.iter().zip(n0.iter()).enumerate() {
            let w = 1.0 / (2.0 * nz).max(1e-9);
            let yy = [y.re, y.im];
            for j in 0..m {
                let v = yy[self.axis[j] as usize];
                let mut t = (v + self.r) * self.scale;
                t = if t.is_finite() { t.clamp(0.0, hi) } else { 0.0 };
                let i = t as usize;
                let fr = t - i as f32;
                let l = &self.lut[j];
                llr[c * m + j] = w * (l[i] + fr * (l[i + 1] - l[i]));
            }
        }
    }
}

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

/// Depuncture LLRs for a code rate (`phase` rotates the pattern); soft pairs (x, y) per step, 0 where punctured.
/// Values are `llr * scale` rounded and limited to +-127. Only whole steps are written; returns the LLRs used.
pub fn depuncture(llr: &[f32], rate: u8, phase: usize, scale: f32, soft: &mut Vec<i8>) -> usize {
    let r = (rate as usize).min(4);
    let k = PUNCT_LEN[r];
    let q = |v: f32| -> i8 {
        let x = v * scale;
        if x.is_finite() {
            x.round().clamp(-127.0, 127.0) as i8
        } else {
            0
        }
    };
    let mut i = 0;
    let mut step = phase % k;
    soft.clear();
    loop {
        let pat = PUNCT[r][step];
        let need = (pat & 1) as usize + ((pat >> 1) & 1) as usize;
        if i + need > llr.len() {
            break;
        }
        let mut x = 0;
        let mut y = 0;
        if pat & 1 != 0 {
            x = q(llr[i]);
            i += 1;
        }
        if pat & 2 != 0 {
            y = q(llr[i]);
            i += 1;
        }
        soft.push(x);
        soft.push(y);
        step = (step + 1) % k;
    }
    i
}

/// Viterbi decode of soft pairs in chunks of 16384 steps (192 steps of overlap each way), in parallel.
/// Returns the decoded bits (one per step) and the summed path metric.
pub fn viterbi(soft: &[i8], bits: &mut Vec<u8>) -> i64 {
    const C: usize = 16384;
    const L: usize = 192;
    let steps = soft.len() / 2;
    bits.clear();
    bits.resize(steps, 0);
    if steps == 0 {
        return 0;
    }
    let metrics: Vec<i64> = bits
        .par_chunks_mut(C)
        .enumerate()
        .map(|(ci, out)| {
            let a = ci * C;
            let b = a + out.len();
            let lo = a.saturating_sub(L);
            let hi = (b + L).min(steps);
            let n = hi - lo;
            let mut tmp = vec![0u8; n];
            let mut dec = Vec::new();
            let m = crate::viterbi::decode(&soft[2 * lo..2 * hi], &mut tmp, &mut dec);
            out.copy_from_slice(&tmp[a - lo..b - lo]);
            m
        })
        .collect();
    metrics.iter().sum()
}
