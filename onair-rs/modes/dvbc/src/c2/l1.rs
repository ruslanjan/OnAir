// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-C2 L1 signalling part 2 (EN 302 769 clause 8), port of `core/src/dvbc2/dvbc2_l1.cpp`: the fields of table 18,
//! the CRC-32, the segmentation into 16K LDPC blocks (8.4.2), their coding (8.4.3 - 8.4.4: DVB-T2's shortened and
//! punctured L1-post code with 16-QAM, after `onair-mode-dvbt`'s `t2::l1`) and the L1 time interleaving (8.5).

use super::bicm::{cell_point, demap};
use super::frame::*;
use onair_core::Complex32;
use onair_mode_dvbt::t2::bch::Bch;
use onair_mode_dvbt::t2::l1::crc32_bits;
use onair_mode_dvbt::t2::ldpc::{LdpcCode, LdpcWork, ldpc_custom};
use std::sync::OnceLock;

// ---------------------------------------------------------------- fields
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct L1Plp {
    pub id: u8,
    pub bundled: u8,
    pub plp_type: u8,
    pub payload_type: u8,
    pub group_id: u8,
    /// PLP_START (Data Slice Type 1): the first complete XFECFrame of the frame in the slice's cell stream.
    pub start: u32,
    pub fec_type: u8,
    pub modulation: u8,
    pub cod: u8,
    pub psi_si_reprocessing: u8,
    pub ts_id: u16,
    pub on_id: u16,
    pub reserved1: u8,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct L1DataSlice {
    pub id: u8,
    /// DSLICE_TUNE_POS, in multiples of D_X from START_FREQUENCY.
    pub tune_pos: i64,
    pub offset_left: i64,
    pub offset_right: i64,
    /// 0 none, 1 four symbols, 2 eight, 3 sixteen.
    pub ti_depth: u8,
    /// 0 Type 1, 1 Type 2.
    pub slice_type: u8,
    /// Type 2: 0 robust (QPSK), 1 high efficiency (16-QAM).
    pub fec_header_type: u8,
    pub const_conf: u8,
    pub left_notch: u8,
    pub plps: Vec<L1Plp>,
    pub reserved2: u8,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct L1Notch {
    pub start: i64,
    pub width: i64,
    pub reserved3: u8,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct L1Part2 {
    pub network_id: u16,
    pub system_id: u16,
    /// Absolute carrier index of K_min (24 bits).
    pub start_frequency: i64,
    /// C2_BANDWIDTH: the system spans bandwidth * D_X + 1 carriers.
    pub bandwidth: i64,
    pub guard_interval: u8,
    pub frame_length: u16,
    pub change_counter: u8,
    pub slices: Vec<L1DataSlice>,
    pub notches: Vec<L1Notch>,
    pub reserved_tone: u8,
    pub ews: u8,
    pub version: u8,
    pub reserved4: u16,
}

impl L1Part2 {
    pub fn k_min(&self) -> i64 {
        self.start_frequency
    }
    pub fn k_max(&self) -> i64 {
        self.start_frequency + self.bandwidth * dx(self.guard_interval)
    }
    pub fn slice_k_min(&self, s: &L1DataSlice) -> i64 {
        self.start_frequency + (s.tune_pos + s.offset_left) * dx(self.guard_interval)
    }
    pub fn slice_k_max(&self, s: &L1DataSlice) -> i64 {
        self.start_frequency + (s.tune_pos + s.offset_right) * dx(self.guard_interval) - 1
    }
    pub fn notch_k_min(&self, n: &L1Notch) -> i64 {
        self.start_frequency + n.start * dx(self.guard_interval) + 1
    }
    pub fn notch_k_max(&self, n: &L1Notch) -> i64 {
        self.start_frequency + (n.start + n.width) * dx(self.guard_interval) - 1
    }
    pub fn summary(&self) -> String {
        let span = self.bandwidth * dx(self.guard_interval) + 1;
        format!(
            "network {} system {} start carrier {} ({:.3} MHz) bandwidth {} carriers ({:.2} MHz) GI 1/{} {} data slice{} {} notch{}",
            self.network_id,
            self.system_id,
            self.start_frequency,
            self.start_frequency as f64 * CARRIER_SPACING / 1e6,
            span,
            span as f64 * CARRIER_SPACING / 1e6,
            if self.guard_interval == 1 { 64 } else { 128 },
            self.slices.len(),
            if self.slices.len() == 1 { "" } else { "s" },
            self.notches.len(),
            if self.notches.len() == 1 { "" } else { "es" }
        )
    }
}

struct W<'a>(&'a mut Vec<u8>);
impl W<'_> {
    fn io(&mut self, v: i64, n: u32) {
        for i in (0..n).rev() {
            self.0.push(((v >> i) & 1) as u8);
        }
    }
}
struct R<'a> {
    b: &'a [u8],
    pos: usize,
    fail: bool,
}
impl R<'_> {
    fn get(&mut self, n: u32) -> i64 {
        let mut r = 0i64;
        for _ in 0..n {
            r <<= 1;
            match self.b.get(self.pos) {
                Some(&v) => r |= (v & 1) as i64,
                None => self.fail = true,
            }
            self.pos += 1;
        }
        r
    }
    fn gets(&mut self, n: u32) -> i64 {
        let v = self.get(n);
        if v & (1 << (n - 1)) != 0 {
            v - (1 << n)
        } else {
            v
        }
    }
}

fn pos_bits(gi: u8) -> (u32, u32) {
    if gi == 0 { (13, 8) } else { (14, 9) }
}

/// The fields only (no padding, no CRC).
pub fn pack_l1(l1: &L1Part2) -> Vec<u8> {
    let mut bits = Vec::new();
    let mut w = W(&mut bits);
    let gi = l1.guard_interval & 3;
    let (pb, ob) = pos_bits(gi);
    w.io(l1.network_id as i64, 16);
    w.io(l1.system_id as i64, 16);
    w.io(l1.start_frequency, 24);
    w.io(l1.bandwidth, 16);
    w.io(gi as i64, 2);
    w.io(l1.frame_length as i64, 10);
    w.io(l1.change_counter as i64, 8);
    w.io(l1.slices.len() as i64, 8);
    w.io(l1.notches.len() as i64, 4);
    for s in &l1.slices {
        w.io(s.id as i64, 8);
        w.io(s.tune_pos, pb);
        w.io(s.offset_left, ob);
        w.io(s.offset_right, ob);
        w.io(s.ti_depth as i64, 2);
        w.io(s.slice_type as i64, 1);
        if s.slice_type == 1 {
            w.io(s.fec_header_type as i64, 1);
        }
        w.io(s.const_conf as i64, 1);
        w.io(s.left_notch as i64, 1);
        w.io(s.plps.len() as i64, 8);
        for p in &s.plps {
            w.io(p.id as i64, 8);
            w.io(p.bundled as i64, 1);
            w.io(p.plp_type as i64, 2);
            w.io(p.payload_type as i64, 5);
            if p.plp_type == 0 || p.plp_type == 1 {
                w.io(p.group_id as i64, 8);
            }
            if s.slice_type == 0 {
                w.io(p.start as i64, 14);
                w.io(p.fec_type as i64, 1);
                w.io(p.modulation as i64, 3);
                w.io(p.cod as i64, 3);
            }
            w.io(p.psi_si_reprocessing as i64, 1);
            if p.psi_si_reprocessing == 0 {
                w.io(p.ts_id as i64, 16);
                w.io(p.on_id as i64, 16);
            }
            w.io(p.reserved1 as i64, 8);
        }
        w.io(s.reserved2 as i64, 8);
    }
    for n in &l1.notches {
        w.io(n.start, pb);
        w.io(n.width, ob);
        w.io(n.reserved3 as i64, 8);
    }
    w.io(l1.reserved_tone as i64, 1);
    w.io(l1.ews as i64, 1);
    w.io(l1.version as i64, 4);
    w.io(l1.reserved4 as i64, 11);
    bits
}

/// The fields (the caller has checked the CRC).
pub fn unpack_l1(bits: &[u8]) -> Option<L1Part2> {
    let mut r = R {
        b: bits,
        pos: 0,
        fail: false,
    };
    let mut l1 = L1Part2 {
        network_id: r.get(16) as u16,
        system_id: r.get(16) as u16,
        start_frequency: r.get(24),
        bandwidth: r.get(16),
        guard_interval: r.get(2) as u8,
        frame_length: r.get(10) as u16,
        change_counter: r.get(8) as u8,
        ..Default::default()
    };
    let n_slices = r.get(8);
    let n_notch = r.get(4);
    let (pb, ob) = pos_bits(l1.guard_interval);
    for _ in 0..n_slices {
        if r.fail {
            break;
        }
        let mut s = L1DataSlice {
            id: r.get(8) as u8,
            tune_pos: r.get(pb),
            offset_left: r.gets(ob),
            offset_right: r.gets(ob),
            ti_depth: r.get(2) as u8,
            slice_type: r.get(1) as u8,
            ..Default::default()
        };
        if s.slice_type == 1 {
            s.fec_header_type = r.get(1) as u8;
        }
        s.const_conf = r.get(1) as u8;
        s.left_notch = r.get(1) as u8;
        let n_plp = r.get(8);
        for _ in 0..n_plp {
            if r.fail {
                break;
            }
            let mut p = L1Plp {
                id: r.get(8) as u8,
                bundled: r.get(1) as u8,
                plp_type: r.get(2) as u8,
                payload_type: r.get(5) as u8,
                ..Default::default()
            };
            if p.plp_type == 0 || p.plp_type == 1 {
                p.group_id = r.get(8) as u8;
            }
            if s.slice_type == 0 {
                p.start = r.get(14) as u32;
                p.fec_type = r.get(1) as u8;
                p.modulation = r.get(3) as u8;
                p.cod = r.get(3) as u8;
            }
            p.psi_si_reprocessing = r.get(1) as u8;
            if p.psi_si_reprocessing == 0 {
                p.ts_id = r.get(16) as u16;
                p.on_id = r.get(16) as u16;
            }
            p.reserved1 = r.get(8) as u8;
            s.plps.push(p);
        }
        s.reserved2 = r.get(8) as u8;
        l1.slices.push(s);
    }
    for _ in 0..n_notch {
        if r.fail {
            break;
        }
        l1.notches.push(L1Notch {
            start: r.get(pb),
            width: r.get(ob),
            reserved3: r.get(8) as u8,
        });
    }
    l1.reserved_tone = r.get(1) as u8;
    l1.ews = r.get(1) as u8;
    l1.version = r.get(4) as u8;
    l1.reserved4 = r.get(11) as u16;
    (!r.fail && l1.guard_interval <= 1 && n_slices >= 1).then_some(l1)
}

// ---------------------------------------------------------------- the 16K L1 block code (DVB-T2 L1-post code, 16-QAM)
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
const PADDING_16: [usize; 20] = [
    18, 17, 16, 15, 14, 13, 12, 11, 4, 10, 9, 8, 7, 3, 2, 1, 6, 5, 19, 0,
];
const PUNCT_16: [usize; 25] = [
    6, 4, 13, 9, 18, 8, 15, 20, 5, 17, 2, 22, 24, 7, 12, 1, 16, 23, 14, 0, 21, 10, 19, 11, 3,
];
const MUX16: [usize; 8] = [7, 1, 3, 5, 2, 4, 6, 0];
const KBCH12: usize = 7032;
const NBCH12: usize = 7200;
const NPAR: usize = 168;
const FRAME: usize = 16200;
const ETA: usize = 4;
const BIG: f32 = 1e4;

struct Codes {
    ldpc: LdpcCode,
    bch: Bch,
}

fn codes() -> Option<&'static Codes> {
    static C: OnceLock<Option<Codes>> = OnceLock::new();
    C.get_or_init(|| {
        let t: Vec<u16> = LDPC_12S.iter().flatten().copied().collect();
        Some(Codes {
            ldpc: ldpc_custom(NBCH12, FRAME, &t, 9)?,
            bch: Bch::new(true, 12)?,
        })
    })
    .as_ref()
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

fn pad_map(ksig: usize) -> Vec<bool> {
    let mut pad = vec![false; KBCH12];
    let (mm, last) = if ksig <= 360 {
        (19, 360 - ksig)
    } else {
        let mm = (KBCH12 - ksig) / 360;
        (mm, KBCH12 - ksig - 360 * mm)
    };
    for &g in &PADDING_16[..mm] {
        let cnt = if g == 19 { 192 } else { 360 };
        for w in 0..cnt {
            pad[g * 360 + w] = true;
        }
    }
    let idx = if PADDING_16[mm] == 19 {
        PADDING_16[mm] * 360 + 192 - last
    } else {
        PADDING_16[mm] * 360 + 360 - last
    };
    for w in 0..last {
        if let Some(v) = pad.get_mut(idx + w) {
            *v = true;
        }
    }
    pad
}

fn punct_map(npunc: usize) -> Vec<bool> {
    let mut p = vec![false; FRAME - NBCH12];
    let full = (npunc / 360).min(24);
    for &c in &PUNCT_16[..full] {
        for c2 in 0..360 {
            p[c2 * 25 + c] = true;
        }
    }
    for c2 in 0..npunc - full * 360 {
        if let Some(v) = p.get_mut(c2 * 25 + PUNCT_16[full]) {
            *v = true;
        }
    }
    p
}

fn block_bits(ksig: usize, multiple: usize) -> Option<usize> {
    ((33..=KBCH12).contains(&ksig) && multiple >= 1).then(|| post_dims(ksig, multiple).npost)
}

fn encode_block(bits: &[u8], multiple: usize) -> Vec<Complex32> {
    let Some(c) = codes() else { return Vec::new() };
    let ksig = bits.len();
    if block_bits(ksig, multiple).is_none() {
        return Vec::new();
    }
    let d = post_dims(ksig, multiple);
    let pad = pad_map(ksig);
    let mut cw = vec![0u8; FRAME];
    let mut idx = 0;
    for n in 0..KBCH12 {
        if !pad[n] {
            cw[n] = bits[idx];
            idx += 1;
        }
    }
    c.bch.encode(&mut cw, KBCH12);
    c.ldpc.encode(&mut cw);
    let punct = punct_map(d.npunc);
    let mut s = Vec::with_capacity(d.npost);
    s.extend((0..KBCH12).filter(|&n| !pad[n]).map(|n| cw[n]));
    s.extend_from_slice(&cw[KBCH12..NBCH12]);
    s.extend(
        (0..FRAME - NBCH12)
            .filter(|&n| !punct[n])
            .map(|n| cw[NBCH12 + n]),
    );
    let cols = 8;
    let rows = s.len() / cols;
    let mut t = s.clone();
    for k in 0..rows {
        for w in 0..cols {
            t[k * cols + w] = s[rows * w + k];
        }
    }
    let mut out = Vec::with_capacity(s.len() / ETA);
    let mut i = 0;
    while i + 8 <= s.len() {
        let mut a = 0u32;
        let mut b = 0u32;
        for e in 0..4 {
            a = (a << 1) | t[i + MUX16[e]] as u32;
        }
        for e in 4..8 {
            b = (b << 1) | t[i + MUX16[e]] as u32;
        }
        out.push(cell_point(1, a));
        out.push(cell_point(1, b));
        i += 8;
    }
    out
}

/// Decodes one block; the ksig bits when the BCH check passes.
fn decode_block(y: &[Complex32], n0: &[f32], ksig: usize, multiple: usize) -> Option<Vec<u8>> {
    let c = codes()?;
    block_bits(ksig, multiple)?;
    let d = post_dims(ksig, multiple);
    let ncell = d.npost / ETA;
    if y.len() < ncell || n0.len() < ncell {
        return None;
    }
    let mut lt = vec![0f32; d.npost];
    let mut tmp = [0f32; 4];
    let mut g = 0;
    let mut cc = 0;
    while g + 8 <= d.npost {
        for h in 0..2 {
            demap(1, &y[cc + h..cc + h + 1], &n0[cc + h..cc + h + 1], &mut tmp);
            for e in 0..4 {
                lt[g + MUX16[h * 4 + e]] = tmp[e];
            }
        }
        g += 8;
        cc += 2;
    }
    let cols = 8;
    let rows = d.npost / cols;
    let mut ls = lt.clone();
    for k in 0..rows {
        for w in 0..cols {
            ls[rows * w + k] = lt[k * cols + w];
        }
    }
    let pad = pad_map(ksig);
    let punct = punct_map(d.npunc);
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
    let mut w = LdpcWork::default();
    for alpha in [0.8, 0.66, 0.9] {
        if c.ldpc.decode(&llr, 100, alpha, &mut hard, &mut w).is_some() {
            break;
        }
    }
    if hard.len() < NBCH12 {
        return None;
    }
    let mut word = hard[..NBCH12].to_vec();
    if c.bch.decode(&mut word) < 0 {
        return None;
    }
    let bits: Vec<u8> = (0..KBCH12).filter(|&n| !pad[n]).map(|n| word[n]).collect();
    (bits.len() == ksig).then_some(bits)
}

// ---------------------------------------------------------------- the coded L1 of a frame (clause 8.4)
/// Geometry from the header alone: (FEC blocks, preamble symbols, info bits per block, cells per block).
pub fn l1_geometry(h: &PreambleHeader) -> Option<(usize, usize, usize, usize)> {
    let kex = 2 * h.l1_info_size + 32;
    if h.l1_info_size < 40 || kex > MAX_L1_BITS + 32 {
        return None;
    }
    let blocks = kex.div_ceil(MAX_L1_INFO_PER_BLOCK);
    let ksig = kex.div_ceil(blocks);
    let depth = match h.ti_mode {
        2 => 4,
        3 => 8,
        _ => blocks,
    };
    if depth < blocks {
        return None;
    }
    let nbits = block_bits(ksig, 2 * ETA * depth)?;
    let cpb = nbits / ETA;
    if PREAMBLE_HEADER_CELLS + blocks * cpb / depth > L1_DATA_CELLS {
        return None;
    }
    Some((blocks, depth, ksig, cpb))
}

/// The coded L1 of one frame: the header and, per preamble symbol, the cells after the header (before the cyclic
/// repetition over the 2840 cells of the L1 block).
#[derive(Clone, Debug, Default)]
pub struct L1Coded {
    pub header: PreambleHeader,
    pub preamble_symbols: usize,
    pub rows: Vec<Vec<Complex32>>,
}

/// ti_mode: L1_TI_MODE 0 none, 1 best fit, 2 four symbols, 3 eight.
pub fn encode_l1(l1: &L1Part2, ti_mode: u8) -> Option<L1Coded> {
    let mut bits = pack_l1(l1);
    if bits.len() & 1 != 0 {
        bits.push(0);
    }
    if bits.len() > MAX_L1_BITS {
        return None;
    }
    let crc = crc32_bits(&bits);
    for n in (0..32).rev() {
        bits.push(((crc >> n) & 1) as u8);
    }
    let header = PreambleHeader {
        l1_info_size: (bits.len() - 32) / 2,
        ti_mode: ti_mode & 3,
    };
    let (blocks, depth, ksig, cpb) = l1_geometry(&header)?;
    bits.resize(ksig * blocks, 0);
    let mut stream = Vec::with_capacity(blocks * cpb);
    for b in 0..blocks {
        let cells = encode_block(&bits[b * ksig..(b + 1) * ksig], 2 * ETA * depth);
        if cells.len() != cpb {
            return None;
        }
        stream.extend(cells);
    }
    let mut rows = vec![Vec::new(); depth];
    if header.ti_mode == 0 {
        for (b, row) in rows.iter_mut().enumerate() {
            if b < blocks {
                *row = stream[b * cpb..(b + 1) * cpb].to_vec();
            } else {
                *row = vec![Complex32::new(0.0, 0.0); cpb];
            }
        }
    } else {
        let width = stream.len() / depth;
        for r in rows.iter_mut() {
            *r = vec![Complex32::new(0.0, 0.0); width];
        }
        for (i, (r, c)) in ti_write_order(depth, width).into_iter().enumerate() {
            rows[r][c] = stream[i];
        }
    }
    Some(L1Coded {
        header,
        preamble_symbols: depth,
        rows,
    })
}

/// The L1 from the rows of cells after the header (`n0` per real dimension); None unless the CRC passes.
pub fn decode_l1(h: &PreambleHeader, rows: &[Vec<Complex32>], n0: &[Vec<f32>]) -> Option<L1Part2> {
    let (blocks, depth, ksig, cpb) = l1_geometry(h)?;
    if rows.len() < depth || n0.len() < depth {
        return None;
    }
    let width = blocks * cpb / depth;
    if rows[..depth].iter().any(|r| r.len() < width) || n0[..depth].iter().any(|r| r.len() < width)
    {
        return None;
    }
    let mut stream = vec![Complex32::new(0.0, 0.0); blocks * cpb];
    let mut sn0 = vec![1e9f32; blocks * cpb];
    if h.ti_mode == 0 {
        for b in 0..blocks {
            stream[b * cpb..(b + 1) * cpb].copy_from_slice(&rows[b][..cpb]);
            sn0[b * cpb..(b + 1) * cpb].copy_from_slice(&n0[b][..cpb]);
        }
    } else {
        for (i, (r, c)) in ti_write_order(depth, width).into_iter().enumerate() {
            if i < stream.len() {
                stream[i] = rows[r][c];
                sn0[i] = n0[r][c];
            }
        }
    }
    let mut bits = Vec::with_capacity(blocks * ksig);
    for b in 0..blocks {
        let part = decode_block(
            &stream[b * cpb..(b + 1) * cpb],
            &sn0[b * cpb..(b + 1) * cpb],
            ksig,
            2 * ETA * depth,
        )?;
        bits.extend(part);
    }
    let kex = 2 * h.l1_info_size + 32;
    if bits.len() < kex {
        return None;
    }
    let want = bits[kex - 32..kex]
        .iter()
        .fold(0u32, |a, &b| (a << 1) | b as u32);
    if crc32_bits(&bits[..kex - 32]) != want {
        return None;
    }
    unpack_l1(&bits[..kex - 32])
}

#[cfg(test)]
mod tests {
    use super::*;

    pub fn sample() -> L1Part2 {
        L1Part2 {
            network_id: 0x3001,
            system_id: 1,
            start_frequency: 155_000 - 1704,
            bandwidth: 284,
            guard_interval: 1,
            frame_length: 448,
            slices: vec![L1DataSlice {
                id: 1,
                tune_pos: 142,
                offset_left: -142,
                offset_right: 142,
                plps: vec![L1Plp {
                    id: 1,
                    plp_type: 2,
                    payload_type: 3,
                    fec_type: 1,
                    modulation: 3,
                    cod: 2,
                    ts_id: 1,
                    on_id: 1,
                    start: 1234,
                    ..Default::default()
                }],
                ..Default::default()
            }],
            notches: vec![L1Notch {
                start: 70,
                width: 3,
                reserved3: 0,
            }],
            version: 1,
            ..Default::default()
        }
    }

    #[test]
    fn l1_roundtrip() {
        let l1 = sample();
        assert_eq!(unpack_l1(&pack_l1(&l1)).as_ref(), Some(&l1));
        for ti in 0..4 {
            let c = encode_l1(&l1, ti).expect("encode");
            let n0: Vec<Vec<f32>> = c.rows.iter().map(|r| vec![0.01; r.len()]).collect();
            let d = decode_l1(&c.header, &c.rows, &n0);
            assert_eq!(d.as_ref(), Some(&l1), "ti {ti}");
        }
    }
}
