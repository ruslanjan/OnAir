// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T2 L1 signalling (EN 302 755 clauses 7.2 and 7.3), port of `core/src/t2/t2l1.cpp`: the L1-pre and L1-post
//! fields, their FEC (CRC-32, BCH, shortened and punctured 16K LDPC, bit interleaving, mapping) and the distribution of
//! the L1 cells over the P2 symbols.
use super::bch::Bch;
use super::ldpc::{LdpcCode, LdpcWork, ldpc_custom};
use onair_core::Complex32;
use std::sync::OnceLock;

const LDPC_14S: [[u16; 13]; 9] = [
    [
        12, 6295, 9626, 304, 7695, 4839, 4936, 1660, 144, 11203, 5567, 6347, 12557,
    ],
    [
        12, 10691, 4988, 3859, 3734, 3071, 3494, 7687, 10313, 5964, 8069, 8296, 11090,
    ],
    [
        12, 10774, 3613, 5208, 11177, 7676, 3549, 8746, 6583, 7239, 12265, 2674, 4292,
    ],
    [
        12, 11869, 3708, 5981, 8718, 4908, 10650, 6805, 3334, 2627, 10461, 9285, 11120,
    ],
    [3, 7844, 3079, 10773, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [3, 3385, 10854, 5747, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [3, 1360, 12010, 12202, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [3, 6189, 4241, 2343, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [3, 9840, 12726, 4977, 0, 0, 0, 0, 0, 0, 0, 0, 0],
];
const LDPC_12S: [[u16; 9]; 20] = [
    [8, 20, 712, 2386, 6354, 4061, 1062, 5045, 5158],
    [8, 21, 2543, 5748, 4822, 2348, 3089, 6328, 5876],
    [8, 22, 926, 5701, 269, 3693, 2438, 3190, 3507],
    [8, 23, 2802, 4520, 3577, 5324, 1091, 4667, 4449],
    [8, 24, 5140, 2003, 1263, 4742, 6497, 1185, 6202],
    [3, 0, 4046, 6934, 0, 0, 0, 0, 0],
    [3, 1, 2855, 66, 0, 0, 0, 0, 0],
    [3, 2, 6694, 212, 0, 0, 0, 0, 0],
    [3, 3, 3439, 1158, 0, 0, 0, 0, 0],
    [3, 4, 3850, 4422, 0, 0, 0, 0, 0],
    [3, 5, 5924, 290, 0, 0, 0, 0, 0],
    [3, 6, 1467, 4049, 0, 0, 0, 0, 0],
    [3, 7, 7820, 2242, 0, 0, 0, 0, 0],
    [3, 8, 4606, 3080, 0, 0, 0, 0, 0],
    [3, 9, 4633, 7877, 0, 0, 0, 0, 0],
    [3, 10, 3884, 6868, 0, 0, 0, 0, 0],
    [3, 11, 8935, 4996, 0, 0, 0, 0, 0],
    [3, 12, 3028, 764, 0, 0, 0, 0, 0],
    [3, 13, 5988, 1057, 0, 0, 0, 0, 0],
    [3, 14, 7411, 3450, 0, 0, 0, 0, 0],
];
const PRE_PUNCTURE: [usize; 36] = [
    27, 13, 29, 32, 5, 0, 11, 21, 33, 20, 25, 28, 18, 35, 8, 3, 9, 31, 22, 24, 7, 14, 17, 4, 2, 26,
    16, 34, 19, 10, 12, 23, 1, 6, 30, 15,
];
const POST_PADDING_BQ: [usize; 20] = [
    18, 17, 16, 15, 14, 13, 12, 11, 4, 10, 9, 8, 3, 2, 7, 6, 5, 1, 19, 0,
];
const POST_PADDING_16: [usize; 20] = [
    18, 17, 16, 15, 14, 13, 12, 11, 4, 10, 9, 8, 7, 3, 2, 1, 6, 5, 19, 0,
];
const POST_PADDING_64: [usize; 20] = [
    18, 17, 16, 4, 15, 14, 13, 12, 3, 11, 10, 9, 2, 8, 7, 1, 6, 5, 19, 0,
];
const POST_PUNCT_BQ: [usize; 25] = [
    6, 4, 18, 9, 13, 8, 15, 20, 5, 17, 2, 24, 10, 22, 12, 3, 16, 23, 1, 14, 0, 21, 19, 7, 11,
];
const POST_PUNCT_16: [usize; 25] = [
    6, 4, 13, 9, 18, 8, 15, 20, 5, 17, 2, 22, 24, 7, 12, 1, 16, 23, 14, 0, 21, 10, 19, 11, 3,
];
const POST_PUNCT_64: [usize; 25] = [
    6, 15, 13, 10, 3, 17, 21, 8, 5, 19, 2, 23, 16, 24, 7, 18, 1, 12, 20, 0, 4, 14, 9, 11, 22,
];
const MUX16: [usize; 8] = [7, 1, 3, 5, 2, 4, 6, 0];
const MUX64: [usize; 12] = [11, 8, 5, 2, 10, 7, 4, 1, 9, 6, 3, 0];
const KBCH14: usize = 3072;
const NBCH14: usize = 3240;
const KBCH12: usize = 7032;
const NBCH12: usize = 7200;
const NPAR: usize = 168;
const FRAME: usize = 16200;
const BIG: f32 = 1e4;

/// The L1-pre fields.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct L1Pre {
    pub kind: u32,
    pub bwt_ext: u32,
    pub s1: u32,
    /// S2 field 1 << 1 | field 2.
    pub s2: u32,
    pub repetition: u32,
    pub guard_interval: u32,
    pub papr: u32,
    pub l1_mod: u32,
    pub l1_cod: u32,
    pub l1_fec: u32,
    pub post_size: u32,
    pub post_info_size: u32,
    pub pilot_pattern: u32,
    pub tx_id_avail: u32,
    pub cell_id: u32,
    pub network_id: u32,
    pub system_id: u32,
    pub num_frames: u32,
    pub num_data_syms: u32,
    pub regen: u32,
    pub post_extension: u32,
    pub num_rf: u32,
    pub cur_rf: u32,
    pub version: u32,
    pub post_scrambled: u32,
    pub lite: u32,
    pub reserved: u32,
}

impl L1Pre {
    /// EN 302 755 V1.4.1 clause 7.2.2: the L1_POST_SCRAMBLED bit means something only from T2_VERSION 2 on.
    pub fn post_is_scrambled(&self) -> bool {
        self.version >= 2 && self.post_scrambled != 0
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PlpConf {
    pub id: u32,
    pub kind: u32,
    pub payload_type: u32,
    pub ff: u32,
    pub first_rf: u32,
    pub first_frame_idx: u32,
    pub group_id: u32,
    pub cod: u32,
    pub modulation: u32,
    pub rotation: u32,
    pub fec_type: u32,
    pub num_blocks_max: u32,
    pub frame_interval: u32,
    pub time_il_length: u32,
    pub time_il_type: u32,
    pub in_band_a: u32,
    pub in_band_b: u32,
    pub reserved1: u32,
    pub plp_mode: u32,
    pub static_flag: u32,
    pub static_pad: u32,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PlpDyn {
    pub id: u32,
    pub start: u32,
    pub num_blocks: u32,
    pub reserved2: u32,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct L1Post {
    pub sub_slices: u32,
    pub num_plp: u32,
    pub num_aux: u32,
    pub aux_rfu: u32,
    pub rf: Vec<(u32, u32)>,
    pub fef_type: u32,
    pub fef_length: u32,
    pub fef_interval: u32,
    pub plps: Vec<PlpConf>,
    pub fef_length_msb: u32,
    pub reserved2: u32,
    pub aux_conf: Vec<u32>,
    pub frame_idx: u32,
    pub sub_slice_interval: u32,
    pub type2_start: u32,
    pub change_counter: u32,
    pub start_rf_idx: u32,
    pub dyn_reserved1: u32,
    pub dynamic: Vec<PlpDyn>,
    pub dyn_reserved3: u32,
    pub aux_dyn: Vec<u64>,
    pub ext_bits: usize,
}

trait Io {
    fn io(&mut self, v: &mut u32, n: usize);
    fn io64(&mut self, v: &mut u64, n: usize);
}

struct Writer<'a>(&'a mut Vec<u8>);
impl Io for Writer<'_> {
    fn io(&mut self, v: &mut u32, n: usize) {
        let mut w = *v as u64;
        self.io64(&mut w, n);
    }
    fn io64(&mut self, v: &mut u64, n: usize) {
        for i in (0..n).rev() {
            self.0.push(((*v >> i) & 1) as u8);
        }
    }
}

struct Reader<'a> {
    b: &'a [u8],
    pos: usize,
    fail: bool,
}
impl Io for Reader<'_> {
    fn io(&mut self, v: &mut u32, n: usize) {
        let mut w = 0u64;
        self.io64(&mut w, n);
        *v = w as u32;
    }
    fn io64(&mut self, v: &mut u64, n: usize) {
        let mut r = 0u64;
        for _ in 0..n {
            r <<= 1;
            match self.b.get(self.pos) {
                Some(&x) => {
                    r |= (x & 1) as u64;
                    self.pos += 1;
                }
                None => self.fail = true,
            }
        }
        *v = r;
    }
}

pub fn pack_pre(p: &L1Pre) -> Vec<u8> {
    let mut b = Vec::with_capacity(168);
    let mut c = p.clone();
    walk_pre(&mut Writer(&mut b), &mut c);
    b
}

pub fn unpack_pre(bits: &[u8]) -> Option<L1Pre> {
    let mut r = Reader {
        b: bits,
        pos: 0,
        fail: false,
    };
    let mut p = L1Pre::default();
    walk_pre(&mut r, &mut p);
    (!r.fail).then_some(p)
}

pub fn pack_post(pre: &L1Pre, p: &L1Post, fef: bool) -> Vec<u8> {
    let mut b = Vec::new();
    let mut c = p.clone();
    walk_post(&mut Writer(&mut b), pre, fef, &mut c);
    b
}

/// CRC-32 (0x04C11DB7, initial all ones, MSB first) of bits.
pub fn crc32_bits(bits: &[u8]) -> u32 {
    let mut r = 0xFFFF_FFFFu32;
    for &b in bits {
        let fb = (r >> 31) ^ (b & 1) as u32;
        r <<= 1;
        if fb != 0 {
            r ^= 0x04C1_1DB7;
        }
    }
    r
}

pub fn mod_bits(m: u32) -> usize {
    match m {
        0 => 1,
        1 => 2,
        2 => 4,
        _ => 6,
    }
}

fn demap_cell(m: u32, y: Complex32, n0: f32, llr: &mut [f32; 6]) {
    let nb = mod_bits(m);
    let mut b0 = [1e30f32; 6];
    let mut b1 = [1e30f32; 6];
    let y = if y.re.is_finite() && y.im.is_finite() {
        y
    } else {
        Complex32::new(0.0, 0.0)
    };
    for s in 0..(1u32 << nb) {
        let d = (y - map_cell(m, s)).norm_sqr();
        for i in 0..nb {
            if (s >> (nb - 1 - i)) & 1 == 1 {
                b1[i] = b1[i].min(d);
            } else {
                b0[i] = b0[i].min(d);
            }
        }
    }
    let sc = 1.0 / (2.0 * n0).max(1e-6);
    for i in 0..nb {
        llr[i] = (b1[i] - b0[i]) * sc;
    }
}

struct Codes {
    pre: LdpcCode,
    post: LdpcCode,
    bch: Bch,
}

fn codes() -> Option<&'static Codes> {
    static C: OnceLock<Option<Codes>> = OnceLock::new();
    C.get_or_init(|| {
        let t14: Vec<u16> = LDPC_14S.iter().flatten().copied().collect();
        let t12: Vec<u16> = LDPC_12S.iter().flatten().copied().collect();
        Some(Codes {
            pre: ldpc_custom(NBCH14, FRAME, &t14, 13)?,
            post: ldpc_custom(NBCH12, FRAME, &t12, 9)?,
            bch: Bch::new(true, 12)?,
        })
    })
    .as_ref()
}

fn pre_punct() -> Vec<bool> {
    let mut p = vec![false; FRAME - NBCH14];
    for &c in &PRE_PUNCTURE[..31] {
        for c2 in 0..360 {
            p[c2 * 36 + c] = true;
        }
    }
    for c2 in 0..328 {
        p[c2 * 36 + PRE_PUNCTURE[31]] = true;
    }
    p
}

/// L1-pre to its 1840 BPSK cells.
pub fn encode_pre(pre: &L1Pre) -> Vec<Complex32> {
    let Some(c) = codes() else { return Vec::new() };
    let mut bits = pack_pre(pre);
    let crc = crc32_bits(&bits);
    for n in (0..32).rev() {
        bits.push(((crc >> n) & 1) as u8);
    }
    bits.resize(FRAME, 0);
    c.bch.encode(&mut bits, KBCH14);
    c.pre.encode(&mut bits);
    let punct = pre_punct();
    let mut out = Vec::with_capacity(1840);
    out.extend(bits[..200].iter().map(|&b| map_cell(0, b as u32)));
    out.extend(
        bits[KBCH14..KBCH14 + NPAR]
            .iter()
            .map(|&b| map_cell(0, b as u32)),
    );
    for i in 0..FRAME - NBCH14 {
        if !punct[i] {
            out.push(map_cell(0, bits[NBCH14 + i] as u32));
        }
    }
    out
}

/// Result of an L1 decode.
#[derive(Clone, Copy, Debug, Default)]
pub struct L1Result {
    pub ok: bool,
    pub ldpc_ok: bool,
    pub bch_ok: bool,
    pub crc_ok: bool,
}

fn ldpc_decode(code: &LdpcCode, llr: &[f32], hard: &mut Vec<u8>) -> bool {
    let mut w = LdpcWork::default();
    for alpha in [0.8, 0.66, 0.9] {
        if code.decode(llr, 100, alpha, hard, &mut w).is_some() {
            return true;
        }
    }
    false
}

fn eta(m: u32) -> usize {
    mod_bits(m.min(3))
}

fn post_multiple(m: u32, n_p2: usize) -> usize {
    if n_p2 == 1 { 2 * eta(m) } else { eta(m) * n_p2 }
}

struct PostDims {
    npunc: usize,
    npost: usize,
}

fn post_dims(ksig: usize, multiple: usize) -> PostDims {
    let npunc_t = 6 * (KBCH12 - ksig) / 5;
    let npost_t = ksig + NPAR + 9000 - npunc_t;
    let npost = npost_t.div_ceil(multiple) * multiple;
    PostDims {
        npunc: npunc_t.saturating_sub(npost - npost_t),
        npost,
    }
}

fn post_punct(npunc: usize, m: u32) -> Vec<bool> {
    let pp = match m {
        2 => &POST_PUNCT_16,
        3 => &POST_PUNCT_64,
        _ => &POST_PUNCT_BQ,
    };
    let mut p = vec![false; FRAME - NBCH12];
    let full = (npunc / 360).min(24);
    for &c in &pp[..full] {
        for c2 in 0..360 {
            p[c2 * 25 + c] = true;
        }
    }
    for c2 in 0..npunc - full * 360 {
        if let Some(v) = p.get_mut(c2 * 25 + pp[full]) {
            *v = true;
        }
    }
    p
}

fn post_randomiser() -> &'static [u8] {
    &super::fec::bb_randomiser()[..KBCH12]
}

/// L1-post (info bits from `post`) to cells; sets `pre.post_size` and `pre.post_info_size`.
pub fn encode_post(pre: &mut L1Pre, post: &L1Post, n_p2: usize, fef: bool) -> Vec<Complex32> {
    let mut bits = pack_post(pre, post, fef);
    pre.post_info_size = bits.len() as u32;
    let crc = crc32_bits(&bits);
    for n in (0..32).rev() {
        bits.push(((crc >> n) & 1) as u8);
    }
    let m = pre.l1_mod;
    if pre.post_is_scrambled() {
        for (b, r) in bits.iter_mut().zip(post_randomiser()) {
            *b ^= r;
        }
    }
    let ksig = bits.len();
    if !(33..=KBCH12).contains(&ksig) || m > 3 {
        return Vec::new();
    }
    let mult = post_multiple(m, n_p2);
    let d = post_dims(ksig, mult);
    pre.post_size = (d.npost / eta(m)) as u32;
    encode_block(&bits, m, mult)
}

/// Cells of the L1-post (from the L1-pre), or `None` when its FEC is not one this decoder knows.
pub fn post_cells(pre: &L1Pre, n_p2: usize) -> Option<usize> {
    if pre.l1_mod > 3 || pre.l1_cod != 0 || pre.l1_fec != 0 {
        return None;
    }
    let ksig = pre.post_info_size as usize + 32;
    if !(33..=KBCH12).contains(&ksig) {
        return None;
    }
    let d = post_dims(ksig, post_multiple(pre.l1_mod, n_p2));
    let cells = d.npost / eta(pre.l1_mod);
    (pre.post_size as usize == cells).then_some(cells)
}

mod decode_post;
mod p2_gather;
pub use decode_post::*;
pub use p2_gather::*;

#[cfg(test)]
mod tests;
