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

fn walk_pre(io: &mut dyn Io, p: &mut L1Pre) {
    let mut f1 = (p.s2 >> 1) & 7;
    let mut f2 = p.s2 & 1;
    io.io(&mut p.kind, 8);
    io.io(&mut p.bwt_ext, 1);
    io.io(&mut p.s1, 3);
    io.io(&mut f1, 3);
    io.io(&mut f2, 1);
    p.s2 = (f1 << 1) | f2;
    io.io(&mut p.repetition, 1);
    io.io(&mut p.guard_interval, 3);
    io.io(&mut p.papr, 4);
    io.io(&mut p.l1_mod, 4);
    io.io(&mut p.l1_cod, 2);
    io.io(&mut p.l1_fec, 2);
    io.io(&mut p.post_size, 18);
    io.io(&mut p.post_info_size, 18);
    io.io(&mut p.pilot_pattern, 4);
    io.io(&mut p.tx_id_avail, 8);
    io.io(&mut p.cell_id, 16);
    io.io(&mut p.network_id, 16);
    io.io(&mut p.system_id, 16);
    io.io(&mut p.num_frames, 8);
    io.io(&mut p.num_data_syms, 12);
    io.io(&mut p.regen, 3);
    io.io(&mut p.post_extension, 1);
    io.io(&mut p.num_rf, 3);
    io.io(&mut p.cur_rf, 3);
    io.io(&mut p.version, 4);
    io.io(&mut p.post_scrambled, 1);
    io.io(&mut p.lite, 1);
    io.io(&mut p.reserved, 4);
}

fn walk_post(io: &mut dyn Io, pre: &L1Pre, fef: bool, p: &mut L1Post) {
    io.io(&mut p.sub_slices, 15);
    io.io(&mut p.num_plp, 8);
    io.io(&mut p.num_aux, 4);
    io.io(&mut p.aux_rfu, 8);
    let nrf = pre.num_rf.max(1) as usize;
    p.rf.resize(nrf, (0, 0));
    for r in p.rf.iter_mut() {
        io.io(&mut r.0, 3);
        io.io(&mut r.1, 32);
    }
    if fef {
        io.io(&mut p.fef_type, 4);
        io.io(&mut p.fef_length, 22);
        io.io(&mut p.fef_interval, 8);
    }
    p.plps.resize(p.num_plp as usize, PlpConf::default());
    for q in p.plps.iter_mut() {
        io.io(&mut q.id, 8);
        io.io(&mut q.kind, 3);
        io.io(&mut q.payload_type, 5);
        io.io(&mut q.ff, 1);
        io.io(&mut q.first_rf, 3);
        io.io(&mut q.first_frame_idx, 8);
        io.io(&mut q.group_id, 8);
        io.io(&mut q.cod, 3);
        io.io(&mut q.modulation, 3);
        io.io(&mut q.rotation, 1);
        io.io(&mut q.fec_type, 2);
        io.io(&mut q.num_blocks_max, 10);
        io.io(&mut q.frame_interval, 8);
        io.io(&mut q.time_il_length, 8);
        io.io(&mut q.time_il_type, 1);
        io.io(&mut q.in_band_a, 1);
        io.io(&mut q.in_band_b, 1);
        io.io(&mut q.reserved1, 11);
        io.io(&mut q.plp_mode, 2);
        io.io(&mut q.static_flag, 1);
        io.io(&mut q.static_pad, 1);
    }
    io.io(&mut p.fef_length_msb, 2);
    io.io(&mut p.reserved2, 30);
    p.aux_conf.resize(p.num_aux as usize, 0);
    for a in p.aux_conf.iter_mut() {
        io.io(a, 32);
    }
    io.io(&mut p.frame_idx, 8);
    io.io(&mut p.sub_slice_interval, 22);
    io.io(&mut p.type2_start, 22);
    io.io(&mut p.change_counter, 8);
    io.io(&mut p.start_rf_idx, 3);
    io.io(&mut p.dyn_reserved1, 8);
    p.dynamic.resize(p.num_plp as usize, PlpDyn::default());
    for d in p.dynamic.iter_mut() {
        io.io(&mut d.id, 8);
        io.io(&mut d.start, 22);
        io.io(&mut d.num_blocks, 10);
        io.io(&mut d.reserved2, 8);
    }
    io.io(&mut p.dyn_reserved3, 8);
    p.aux_dyn.resize(p.num_aux as usize, 0);
    for a in p.aux_dyn.iter_mut() {
        io.io64(a, 48);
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

pub fn unpack_post(pre: &L1Pre, bits: &[u8], fef: bool) -> Option<L1Post> {
    let mut p = L1Post::default();
    {
        let mut pk = Reader {
            b: bits,
            pos: 0,
            fail: false,
        };
        let (mut ss, mut np, mut na, mut rfu) = (0, 0, 0, 0);
        pk.io(&mut ss, 15);
        pk.io(&mut np, 8);
        pk.io(&mut na, 4);
        pk.io(&mut rfu, 8);
        if pk.fail {
            return None;
        }
        p.num_plp = np;
        p.num_aux = na;
    }
    let mut r = Reader {
        b: bits,
        pos: 0,
        fail: false,
    };
    walk_post(&mut r, pre, fef, &mut p);
    if r.fail {
        return None;
    }
    p.ext_bits = bits.len() - r.pos;
    Some(p)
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

/// An L1 cell from its bits (MSB first).
pub fn map_cell(m: u32, b: u32) -> Complex32 {
    match m {
        0 => Complex32::new(if b & 1 != 0 { -1.0 } else { 1.0 }, 0.0),
        1 => {
            let a = std::f32::consts::FRAC_1_SQRT_2;
            Complex32::new(
                if b & 2 != 0 { -a } else { a },
                if b & 1 != 0 { -a } else { a },
            )
        }
        2 => {
            let a = 1.0 / 10f32.sqrt();
            let re = if b & 8 != 0 { -1.0 } else { 1.0 } * if b & 2 != 0 { 1.0 } else { 3.0 };
            let im = if b & 4 != 0 { -1.0 } else { 1.0 } * if b & 1 != 0 { 1.0 } else { 3.0 };
            Complex32::new(re * a, im * a)
        }
        _ => {
            let a = 1.0 / 42f32.sqrt();
            const LV: [f32; 4] = [7.0, 5.0, 1.0, 3.0];
            let re = if b & 32 != 0 { -1.0 } else { 1.0 }
                * LV[(((b >> 2) & 2) | ((b >> 1) & 1)) as usize];
            let im = if b & 16 != 0 { -1.0 } else { 1.0 } * LV[(((b >> 1) & 2) | (b & 1)) as usize];
            Complex32::new(re * a, im * a)
        }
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

/// L1-pre from 1840 equalised cells (`n0` per real dimension).
pub fn decode_pre(y: &[Complex32], n0: &[f32]) -> (L1Result, Option<L1Pre>) {
    let mut r = L1Result::default();
    let Some(c) = codes() else { return (r, None) };
    if y.len() < 1840 || n0.len() < 1840 {
        return (r, None);
    }
    let punct = pre_punct();
    let mut llr = vec![0f32; FRAME];
    let mut k = 0;
    let next = |k: &mut usize| {
        let v = y[*k].re * 2.0 / n0[*k].max(1e-6);
        *k += 1;
        if v.is_finite() { v } else { 0.0 }
    };
    for l in llr.iter_mut().take(200) {
        *l = next(&mut k);
    }
    for l in llr.iter_mut().take(KBCH14).skip(200) {
        *l = BIG;
    }
    for i in 0..NPAR {
        llr[KBCH14 + i] = next(&mut k);
    }
    for i in 0..FRAME - NBCH14 {
        if !punct[i] {
            llr[NBCH14 + i] = next(&mut k);
        }
    }
    let mut hard = Vec::new();
    r.ldpc_ok = ldpc_decode(&c.pre, &llr, &mut hard);
    let mut word = hard[..NBCH14].to_vec();
    r.bch_ok = c.bch.decode(&mut word) >= 0;
    let want = word[168..200]
        .iter()
        .fold(0u32, |a, &b| (a << 1) | b as u32);
    r.crc_ok = crc32_bits(&word[..168]) == want;
    if r.crc_ok
        && let Some(p) = unpack_pre(&word[..168])
    {
        r.ok = true;
        return (r, Some(p));
    }
    (r, None)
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

fn post_pad_map(ksig: usize, m: u32) -> Vec<bool> {
    let pp = match m {
        2 => &POST_PADDING_16,
        3 => &POST_PADDING_64,
        _ => &POST_PADDING_BQ,
    };
    let mut pad = vec![false; KBCH12];
    let (mm, last) = if ksig <= 360 {
        (19, 360 - ksig)
    } else {
        let mm = (KBCH12 - ksig) / 360;
        (mm, KBCH12 - ksig - 360 * mm)
    };
    for &g in &pp[..mm] {
        let cnt = if g == 19 { 192 } else { 360 };
        for w in 0..cnt {
            pad[g * 360 + w] = true;
        }
    }
    let idx = if pp[mm] == 19 {
        pp[mm] * 360 + 192 - last
    } else {
        pp[mm] * 360 + 360 - last
    };
    for w in 0..last {
        if let Some(v) = pad.get_mut(idx + w) {
            *v = true;
        }
    }
    pad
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

fn encode_block(bits: &[u8], m: u32, mult: usize) -> Vec<Complex32> {
    let Some(c) = codes() else { return Vec::new() };
    let ksig = bits.len();
    let d = post_dims(ksig, mult);
    let pad = post_pad_map(ksig, m);
    let mut cw = vec![0u8; FRAME];
    let mut idx = 0;
    for n in 0..KBCH12 {
        if !pad[n] {
            cw[n] = bits[idx];
            idx += 1;
        }
    }
    c.bch.encode(&mut cw, KBCH12);
    c.post.encode(&mut cw);
    let punct = post_punct(d.npunc, m);
    let mut s = Vec::with_capacity(d.npost);
    for n in 0..KBCH12 {
        if !pad[n] {
            s.push(cw[n]);
        }
    }
    s.extend_from_slice(&cw[KBCH12..NBCH12]);
    for n in 0..FRAME - NBCH12 {
        if !punct[n] {
            s.push(cw[NBCH12 + n]);
        }
    }
    let mut t = s.clone();
    if m == 2 || m == 3 {
        let cols = if m == 2 { 8 } else { 12 };
        let rows = s.len() / cols;
        for k in 0..rows {
            for w in 0..cols {
                t[k * cols + w] = s[rows * w + k];
            }
        }
    }
    let nb = mod_bits(m);
    let mut out = Vec::new();
    match m {
        0 => out.extend(s.iter().map(|&b| map_cell(0, b as u32))),
        1 => {
            for p in s.chunks_exact(2) {
                out.push(map_cell(1, ((p[0] << 1) | p[1]) as u32));
            }
        }
        _ => {
            let mux: &[usize] = if m == 2 { &MUX16 } else { &MUX64 };
            let grp = 2 * nb;
            let mut i = 0;
            while i + grp <= s.len() {
                let mut a = 0u32;
                let mut b = 0u32;
                for e in 0..nb {
                    a = (a << 1) | t[i + mux[e]] as u32;
                }
                for e in nb..grp {
                    b = (b << 1) | t[i + mux[e]] as u32;
                }
                out.push(map_cell(m, a));
                out.push(map_cell(m, b));
                i += grp;
            }
        }
    }
    out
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

/// L1-post from its cells.
pub fn decode_post(
    y: &[Complex32],
    n0: &[f32],
    pre: &L1Pre,
    n_p2: usize,
    fef: bool,
) -> (L1Result, Option<L1Post>) {
    let mut r = L1Result::default();
    let Some(c) = codes() else { return (r, None) };
    let Some(ncell) = post_cells(pre, n_p2) else {
        return (r, None);
    };
    if y.len() < ncell || n0.len() < ncell {
        return (r, None);
    }
    let m = pre.l1_mod;
    let ksig = pre.post_info_size as usize + 32;
    let d = post_dims(ksig, post_multiple(m, n_p2));
    let nb = mod_bits(m);
    let mut lt = vec![0f32; d.npost];
    let mut tmp = [0f32; 6];
    if m <= 1 {
        for cc in 0..ncell {
            demap_cell(m, y[cc], n0[cc], &mut tmp);
            lt[cc * nb..cc * nb + nb].copy_from_slice(&tmp[..nb]);
        }
    } else {
        let mux: &[usize] = if m == 2 { &MUX16 } else { &MUX64 };
        let grp = 2 * nb;
        let mut g = 0;
        let mut cc = 0;
        while g + grp <= d.npost {
            for h in 0..2 {
                demap_cell(m, y[cc + h], n0[cc + h], &mut tmp);
                for e in 0..nb {
                    lt[g + mux[h * nb + e]] = tmp[e];
                }
            }
            g += grp;
            cc += 2;
        }
    }
    let mut ls = lt.clone();
    if m == 2 || m == 3 {
        let cols = if m == 2 { 8 } else { 12 };
        let rows = d.npost / cols;
        for k in 0..rows {
            for w in 0..cols {
                ls[rows * w + k] = lt[k * cols + w];
            }
        }
    }
    let pad = post_pad_map(ksig, m);
    let punct = post_punct(d.npunc, m);
    let mut llr = vec![0f32; FRAME];
    let mut k = 0;
    for n in 0..KBCH12 {
        if pad[n] {
            llr[n] = BIG;
        } else {
            llr[n] = ls.get(k).copied().unwrap_or(0.0);
            k += 1;
        }
    }
    for n in 0..NPAR {
        llr[KBCH12 + n] = ls.get(k).copied().unwrap_or(0.0);
        k += 1;
    }
    for n in 0..FRAME - NBCH12 {
        if !punct[n] && k < ls.len() {
            llr[NBCH12 + n] = ls[k];
            k += 1;
        }
    }
    let mut hard = Vec::new();
    r.ldpc_ok = ldpc_decode(&c.post, &llr, &mut hard);
    let mut word = hard[..NBCH12].to_vec();
    r.bch_ok = c.bch.decode(&mut word) >= 0;
    let mut bits: Vec<u8> = (0..KBCH12).filter(|&n| !pad[n]).map(|n| word[n]).collect();
    if bits.len() != ksig {
        return (r, None);
    }
    if pre.post_is_scrambled() {
        for (b, rr) in bits.iter_mut().zip(post_randomiser()) {
            *b ^= rr;
        }
    }
    let want = bits[ksig - 32..]
        .iter()
        .fold(0u32, |a, &b| (a << 1) | b as u32);
    r.crc_ok = crc32_bits(&bits[..ksig - 32]) == want;
    if r.crc_ok
        && let Some(p) = unpack_post(pre, &bits[..ksig - 32], fef)
    {
        r.ok = true;
        return (r, Some(p));
    }
    (r, None)
}

/// Stream order [L1-pre][L1-post][data] to `n_p2` P2 symbols of `c_p2` cells.
pub fn p2_distribute(
    stream: &[Complex32],
    n_p2: usize,
    c_p2: usize,
    n_pre: usize,
    n_post: usize,
) -> Vec<Vec<Complex32>> {
    let z = Complex32::new(0.0, 0.0);
    let mut sym = vec![vec![z; c_p2]; n_p2];
    if n_p2 == 0 {
        return sym;
    }
    let at = |j: usize| stream.get(j).copied().unwrap_or(z);
    if n_p2 == 1 {
        for i in 0..c_p2 {
            sym[0][i] = at(i);
        }
        return sym;
    }
    for (n, s) in sym.iter_mut().enumerate() {
        let mut idx = 0;
        for j in 0..n_pre / n_p2 {
            if idx < c_p2 {
                s[idx] = at(n + j * n_p2);
                idx += 1;
            }
        }
        for j in 0..n_post / n_p2 {
            if idx < c_p2 {
                s[idx] = at(n_pre + n + j * n_p2);
                idx += 1;
            }
        }
    }
    let mut rd = n_pre + n_post;
    for s in sym.iter_mut() {
        for idx in (n_pre / n_p2 + n_post / n_p2)..c_p2 {
            s[idx] = at(rd);
            rd += 1;
        }
    }
    sym
}

/// The inverse of [`p2_distribute`] for any element (cells, noise values).
pub fn p2_gather<T: Copy + Default>(
    sym: &[Vec<T>],
    n_p2: usize,
    c_p2: usize,
    n_pre: usize,
    n_post: usize,
) -> Vec<T> {
    let total = n_p2 * c_p2;
    let mut stream = vec![T::default(); total];
    if sym.len() < n_p2 || n_p2 == 0 {
        return stream;
    }
    let cell = |n: usize, i: usize| sym[n].get(i).copied().unwrap_or_default();
    if n_p2 == 1 {
        for i in 0..c_p2 {
            stream[i] = cell(0, i);
        }
        return stream;
    }
    let n_pre = n_pre.min(total);
    let n_post = n_post.min(total - n_pre);
    for n in 0..n_p2 {
        let mut idx = 0;
        for j in 0..n_pre / n_p2 {
            if idx < c_p2 {
                let k = n + j * n_p2;
                if k < total {
                    stream[k] = cell(n, idx);
                }
                idx += 1;
            }
        }
        for j in 0..n_post / n_p2 {
            if idx < c_p2 {
                let k = n_pre + n + j * n_p2;
                if k < total {
                    stream[k] = cell(n, idx);
                }
                idx += 1;
            }
        }
    }
    let mut rd = n_pre + n_post;
    for n in 0..n_p2 {
        for idx in (n_pre / n_p2 + n_post / n_p2)..c_p2 {
            if rd < total {
                stream[rd] = cell(n, idx);
                rd += 1;
            }
        }
    }
    stream
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> (L1Pre, L1Post) {
        let pre = L1Pre {
            s2: 1 << 1,
            guard_interval: 2,
            l1_mod: 1,
            pilot_pattern: 6,
            cell_id: 0x1234,
            network_id: 0x3085,
            system_id: 0x8001,
            num_frames: 2,
            num_data_syms: 59,
            num_rf: 1,
            version: 2,
            post_scrambled: 1,
            ..Default::default()
        };
        let post = L1Post {
            sub_slices: 1,
            num_plp: 1,
            rf: vec![(0, 522_000_000)],
            plps: vec![PlpConf {
                id: 0,
                kind: 1,
                payload_type: 3,
                cod: 2,
                modulation: 2,
                fec_type: 1,
                num_blocks_max: 40,
                frame_interval: 1,
                ..Default::default()
            }],
            dynamic: vec![PlpDyn {
                id: 0,
                start: 0,
                num_blocks: 38,
                reserved2: 0,
            }],
            ..Default::default()
        };
        (pre, post)
    }

    #[test]
    fn l1_roundtrip() {
        for l1_mod in 0..4 {
            for n_p2 in [1usize, 2, 8] {
                let (mut pre, post) = sample();
                pre.l1_mod = l1_mod;
                let post_cells_v = encode_post(&mut pre, &post, n_p2, false);
                let pre_cells = encode_pre(&pre);
                assert_eq!(pre_cells.len(), 1840);
                let n0 = vec![0.05f32; 4000];
                let (r, got) = decode_pre(&pre_cells, &n0);
                assert!(r.ok, "{r:?}");
                let got = got.unwrap();
                assert_eq!(got, pre);
                assert_eq!(post_cells(&got, n_p2), Some(post_cells_v.len()));
                let (r, p) = decode_post(&post_cells_v, &n0, &got, n_p2, false);
                assert!(r.ok, "mod {l1_mod} p2 {n_p2} {r:?}");
                let p = p.unwrap();
                assert_eq!(p.plps, post.plps);
                assert_eq!(p.dynamic, post.dynamic);
            }
        }
    }

    #[test]
    fn p2_roundtrip() {
        for n_p2 in [1usize, 2, 4] {
            let c_p2 = 1000;
            let stream: Vec<Complex32> = (0..n_p2 * c_p2)
                .map(|i| Complex32::new(i as f32, 0.0))
                .collect();
            let s = p2_distribute(&stream, n_p2, c_p2, 1840, 300);
            assert_eq!(p2_gather(&s, n_p2, c_p2, 1840, 300), stream);
        }
    }
}
