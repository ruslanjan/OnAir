// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! BGAN (ETSI TS 102 744 "Family SL") forward bearers, physical layer: bearer parameters, frame layout,
//! unique words, constellations, scrambler, turbo code. TS 102 744-2-1 clauses 5.2 and 5.3, tables from
//! its Annex C (`data/tables.deflate`, made by `tools/bgan_tables.py` of the C++ app).
//!
//! Forward bearers only, and only the bearers whose tables are published: F80T1Q-1B is defined in the
//! standard but has no interleaver tables; it can be recognised (frame structure) but not decoded.

use crate::tables_index::{BLOB_RAW, INDEX};
use onair_core::Complex32;
use std::sync::OnceLock;

/// Modulation of a FEC block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mod {
    Q4,
    Q16,
    Q32,
    Q64,
}

impl Mod {
    pub fn bits(self) -> usize {
        match self {
            Mod::Q4 => 2,
            Mod::Q16 => 4,
            Mod::Q32 => 5,
            Mod::Q64 => 6,
        }
    }
    pub fn from_bits(bps: usize) -> Mod {
        match bps {
            2 => Mod::Q4,
            4 => Mod::Q16,
            5 => Mod::Q32,
            _ => Mod::Q64,
        }
    }
}

/// One forward bearer type (TS 102 744-2-1 Table 5.10).
#[derive(Clone, Copy, Debug)]
pub struct Bearer {
    pub name: &'static str,
    /// The FBearerType value that names it in signalling, 0 = none assigned.
    pub fbearer_type: i32,
    pub sym_rate: i32,
    pub rolloff: f64,
    pub modulation: Mod,
    /// Modulator output symbols per 80 ms frame.
    pub mos: usize,
    pub uw: usize,
    /// Pilots per frame.
    pub ps: usize,
    /// Data symbols between pilots.
    pub ds: usize,
    /// Encoded symbols per FEC block.
    pub teo: usize,
    pub blocks: usize,
    /// 80 ms outer (block) interleaver: FR80T2.5 / FR80T5.
    pub outer: bool,
    /// X4/16: later blocks may be QPSK or 16-QAM (ForwardBearerCodeRate AVP).
    pub dynamic: bool,
    /// Index into the published tables, -1 = none published.
    pub family: i32,
    /// X4/16 only: table family of the 16-QAM blocks.
    pub family16: i32,
    /// |I| = |Q| of the unique word and pilot symbols.
    pub uw_axis: f32,
    /// Q bearers: UW bit 0 = + (upper right); all others: bit 1 = +.
    pub uw_zero_is_plus: bool,
}

const S2: f32 = std::f32::consts::FRAC_1_SQRT_2;
const A16: f32 = 0.948_683_3;

macro_rules! b {
    ($n:expr, $fb:expr, $r:expr, $ro:expr, $m:expr, $mos:expr, $ps:expr, $ds:expr, $teo:expr, $bl:expr, $o:expr, $dy:expr, $fa:expr, $f16:expr, $ax:expr, $zp:expr) => {
        Bearer {
            name: $n,
            fbearer_type: $fb,
            sym_rate: $r,
            rolloff: $ro,
            modulation: $m,
            mos: $mos,
            uw: 40,
            ps: $ps,
            ds: $ds,
            teo: $teo,
            blocks: $bl,
            outer: $o,
            dynamic: $dy,
            family: $fa,
            family16: $f16,
            uw_axis: $ax,
            uw_zero_is_plus: $zp,
        }
    };
}

/// TS 102 744-2-1 Table 5.10, 5.2, 5.2.3 and the unique word figures.
#[rustfmt::skip]
pub const BEARERS: [Bearer; 13] = [
    b!("F80T0.25Q-1B",      0,  8400, 0.25, Mod::Q4,    672, 88,   6,  544,  1, false, false,  0, -1, S2, true),
    b!("F80T1Q-1B",         4, 33600, 0.25, Mod::Q4,   2688, 88,  29, 2560,  1, false, false, -1, -1, S2, true),
    b!("F80T1Q-4B",         1, 33600, 0.25, Mod::Q4,   2688, 88,  29,  640,  4, false, false,  1, -1, S2, true),
    b!("F80T1X-4B",         2, 33600, 0.25, Mod::Q16,  2688, 88,  29,  640,  4, false, false,  2, -1, A16, false),
    b!("FR80T2.5X4/16-5B",  5, 84000, 0.13, Mod::Q4,   6720, 90,  73, 1318,  5, true,  true,   4,  5, S2, false),
    b!("FR80T2.5X16-5B",    6, 84000, 0.13, Mod::Q16,  6720, 90,  73, 1318,  5, true,  false,  5, -1, A16, false),
    b!("FR80T2.5X32-6B",    7, 84000, 0.13, Mod::Q32,  6720, 92,  71, 1098,  6, true,  false,  6, -1, 0.922, false),
    b!("FR80T2.5X64-7B",    8, 84000, 0.13, Mod::Q64,  6720, 93,  70,  941,  7, true,  false,  7, -1, 0.9386, false),
    b!("F80T4.5X-8B",       3, 151200, 0.25, Mod::Q16, 12096, 88, 136, 1496,  8, false, false,  3, -1, A16, false),
    b!("FR80T5X4/16-9B",    9, 168000, 0.13, Mod::Q4,  13440, 89, 149, 1479,  9, true,  true,   8,  9, S2, false),
    b!("FR80T5X16-9B",     10, 168000, 0.13, Mod::Q16, 13440, 89, 149, 1479,  9, true,  false,  9, -1, A16, false),
    b!("FR80T5X32-11B",    11, 168000, 0.13, Mod::Q32, 13440, 90, 147, 1210, 11, true,  false, 10, -1, 0.922, false),
    b!("FR80T5X64-13B",    12, 168000, 0.13, Mod::Q64, 13440, 88, 151, 1024, 13, true,  false, 11, -1, 0.9386, false),
];

/// Subtypes: L8 .. L1, R, H1 .. H6.
pub const SUBTYPES: usize = 15;

/// The 40-bit unique words, first symbol in bit 39 (Figure 5.15).
pub const UW: [u64; SUBTYPES] = [
    0xE4564ADABD,
    0xBED8B3EAD2,
    0xF2F5F496A6,
    0xC91136428A,
    0xF9A42BB1AB,
    0xD4E357299C,
    0x4CB9D9D174,
    0x6AAF7A6E4E,
    0xC240E96587,
    0x514BB8BA62,
    0xB5896CCDDF,
    0xA87B0DA6C9,
    0x5A1A679D6F,
    0x61FEA54943,
    0xA32AD281C4,
];

const SUB_NAMES: [&str; SUBTYPES] = [
    "L8", "L7", "L6", "L5", "L4", "L3", "L2", "L1", "R", "H1", "H2", "H3", "H4", "H5", "H6",
];

/// "L8" .. "H6", "?" out of range.
pub fn subtype_name(s: i32) -> &'static str {
    usize::try_from(s)
        .ok()
        .and_then(|i| SUB_NAMES.get(i))
        .copied()
        .unwrap_or("?")
}

/// The index of a bearer by name (tests).
pub fn bearer_index(name: &str) -> Option<usize> {
    BEARERS.iter().position(|b| b.name == name)
}

struct Consts {
    q4: [Complex32; 4],
    q16: [Complex32; 16],
    q32: [Complex32; 32],
    q64: [Complex32; 64],
}

fn consts() -> &'static Consts {
    static C: OnceLock<Consts> = OnceLock::new();
    C.get_or_init(|| {
        let c = |a: f32, b: f32| Complex32::new(a, b);
        let d = 2.0 / 2f32.sqrt();
        let q4 = [
            c(d / 2.0, d / 2.0),
            c(d / 2.0, -d / 2.0),
            c(-d / 2.0, d / 2.0),
            c(-d / 2.0, -d / 2.0),
        ];
        let d16 = 2.0 / 10f32.sqrt();
        let mut q16 = [Complex32::default(); 16];
        // b3 = sign of I (1 is +), b2 = magnitude of I (1 is 3D/2), b1 / b0 the same for Q
        for (i, v) in q16.iter_mut().enumerate() {
            let s = |b: usize| if b == 1 { 1.0 } else { -1.0 };
            let m = |b: usize| if b == 1 { 1.5 } else { 0.5 };
            *v = c(
                s(i >> 3 & 1) * m(i >> 2 & 1) * d16,
                s(i >> 1 & 1) * m(i & 1) * d16,
            );
        }
        let d32 = 2.0 / 20f32.sqrt();
        #[rustfmt::skip]
        const T32: [(i8, i8); 32] = [
            (-1,1),(1,1),(-1,-1),(1,-1),(-1,3),(1,3),(-1,5),(1,5),(-1,-5),(1,-5),(-1,-3),(1,-3),(-3,3),(3,3),(-3,5),(3,5),
            (-3,1),(3,1),(-3,-1),(3,-1),(-5,1),(5,1),(-5,-1),(5,-1),(-3,-5),(3,-5),(-3,-3),(3,-3),(-5,3),(5,3),(-5,-3),(5,-3)];
        let mut q32 = [Complex32::default(); 32];
        for (v, t) in q32.iter_mut().zip(T32) {
            *v = c(f32::from(t.0) * d32 / 2.0, f32::from(t.1) * d32 / 2.0);
        }
        let d64 = 2.0 / 42f32.sqrt();
        const A64: [f32; 8] = [3.0, 1.0, 5.0, 7.0, -3.0, -1.0, -5.0, -7.0];
        let mut q64 = [Complex32::default(); 64];
        for (i, v) in q64.iter_mut().enumerate() {
            *v = c(A64[i >> 3 & 7] * d64 / 2.0, A64[i & 7] * d64 / 2.0);
        }
        Consts { q4, q16, q32, q64 }
    })
}

/// The constellation (Tables 5.3 to 5.6), indexed by the value of (b[n-1] ... b0), mean power 1.
pub fn constellation(m: Mod) -> &'static [Complex32] {
    let c = consts();
    match m {
        Mod::Q4 => &c.q4,
        Mod::Q16 => &c.q16,
        Mod::Q32 => &c.q32,
        Mod::Q64 => &c.q64,
    }
}

/// Max-log LLR (log P(0) / P(1)) of each bit in table column order (b[n-1] first); `nvar` = complex noise variance.
pub fn soft_demap(m: Mod, y: Complex32, nvar: f32, llr: &mut [f32]) {
    let c = constellation(m);
    let bps = m.bits();
    let mut m0 = [1e30f32; 6];
    let mut m1 = [1e30f32; 6];
    for (i, p) in c.iter().enumerate() {
        let d = (y - p).norm_sqr();
        for b in 0..bps {
            if i >> (bps - 1 - b) & 1 == 1 {
                m1[b] = m1[b].min(d);
            } else {
                m0[b] = m0[b].min(d);
            }
        }
    }
    let nv = if nvar.is_finite() && nvar > 1e-12 {
        nvar
    } else {
        1e-12
    };
    for b in 0..bps.min(llr.len()) {
        let v = (m1[b] - m0[b]) / nv;
        llr[b] = if v.is_finite() {
            v.clamp(-1e4, 1e4)
        } else {
            0.0
        };
    }
}

/// One FEC block's tables (Annex C).
#[derive(Debug)]
pub struct Table {
    pub family: usize,
    pub subtype: usize,
    /// d length (user data + 4 flush bits).
    pub n: usize,
    pub symbols: usize,
    pub bps: usize,
    /// Interleaver, q index -> data index.
    pub perm: Vec<u16>,
    /// `symbols * bps` entries; per symbol b[n-1] .. b0, indices into d[N], p[N], q[N].
    pub map: Vec<u16>,
}

impl Table {
    pub fn data_bits(&self) -> usize {
        self.n - 4
    }
    pub fn data_bytes(&self) -> usize {
        (self.n - 4) / 8
    }
    pub fn modulation(&self) -> Mod {
        Mod::from_bits(self.bps)
    }
}

struct Tables {
    t: Vec<Table>,
    grid: [[Option<usize>; SUBTYPES]; 12],
}

fn tabs() -> &'static Tables {
    static T: OnceLock<Tables> = OnceLock::new();
    T.get_or_init(|| {
        let mut out = Tables {
            t: Vec::new(),
            grid: [[None; SUBTYPES]; 12],
        };
        let blob = include_bytes!("../data/tables.deflate");
        let raw = match miniz_oxide::inflate::decompress_to_vec_with_limit(blob, BLOB_RAW) {
            Ok(r) if r.len() == BLOB_RAW => r,
            _ => {
                log::warn!("bgan: the forward bearer tables did not inflate");
                return out;
            }
        };
        let rd = |o: usize| -> usize {
            raw.get(o..o + 2)
                .map(|b| usize::from(b[0]) | usize::from(b[1]) << 8)
                .unwrap_or(0)
        };
        for &(fam, sub, n, syms, bps, off) in INDEX {
            let (n, symbols, bps) = (usize::from(n), usize::from(syms), usize::from(bps));
            let mut o = off as usize;
            let mut perm = Vec::with_capacity(n);
            let mut prev = 0usize;
            for _ in 0..n {
                prev = (prev + rd(o)) % n;
                perm.push(prev as u16);
                o += 2;
            }
            let m = 3 * n;
            let mut map = Vec::with_capacity(symbols * bps);
            prev = 0;
            for _ in 0..symbols * bps {
                prev = (prev + rd(o)) % m;
                map.push(prev as u16);
                o += 2;
            }
            let (f, s) = (usize::from(fam), usize::from(sub));
            if f < 12 && s < SUBTYPES {
                out.grid[f][s] = Some(out.t.len());
            }
            out.t.push(Table {
                family: f,
                subtype: s,
                n,
                symbols,
                bps,
                perm,
                map,
            });
        }
        out
    })
}

/// The table of a family and subtype; `None` when not published (for example QPSK subtype H3).
pub fn table(family: i32, subtype: i32) -> Option<&'static Table> {
    let f = usize::try_from(family).ok()?;
    let s = usize::try_from(subtype).ok()?;
    let t = tabs();
    let i = (*t.grid.get(f)?.get(s)?)?;
    t.t.get(i)
}

/// Number of tables loaded (118 when the blob is good).
pub fn table_count() -> usize {
    tabs().t.len()
}

/// Frame layout: the symbol index in the frame of every data symbol (transmission order) and of every pilot.
#[derive(Clone, Debug, Default)]
pub struct FrameLayout {
    pub data_pos: Vec<usize>,
    pub pilot_pos: Vec<usize>,
}

pub fn frame_layout(b: &Bearer) -> FrameLayout {
    let mut f = FrameLayout {
        data_pos: Vec::with_capacity(b.teo * b.blocks),
        pilot_pos: Vec::with_capacity(b.ps),
    };
    let mut pos = b.uw;
    for _ in 0..b.ps {
        for _ in 0..b.ds {
            f.data_pos.push(pos);
            pos += 1;
        }
        f.pilot_pos.push(pos);
        pos += 1;
    }
    while pos < b.mos {
        f.data_pos.push(pos);
        pos += 1;
    }
    f
}

/// Which FEC block and which symbol of it the d-th data symbol of a frame is (outer interleaver included).
pub fn data_symbol_of(b: &Bearer, d: usize) -> (usize, usize) {
    if b.outer {
        (d % b.blocks, d / b.blocks)
    } else {
        (d / b.teo, d % b.teo)
    }
}

/// The scrambler over one bit per entry, initial state 0x6959.
pub fn scramble(bits: &mut [u8]) {
    let mut r: u32 = 0x6959; // bit 14 = stage #15 ... bit 0 = stage #1
    for b in bits {
        let fb = (r ^ (r >> 14)) & 1;
        *b ^= fb as u8;
        r = (r >> 1) | (fb << 14);
    }
}

/// One trellis step: state = T1 T2 T3 T4 (T1 is bit 3). Returns (next state, parity).
const fn step(s: usize, u: usize) -> (usize, u8) {
    let t1 = s >> 3 & 1;
    let t2 = s >> 2 & 1;
    let t3 = s >> 1 & 1;
    let t4 = s & 1;
    let w = u ^ t3 ^ t4;
    let p = w ^ t1 ^ t2 ^ t4;
    ((w << 3) | (t1 << 2) | (t2 << 1) | t3, p as u8)
}

const TRELLIS: [[(usize, u8); 2]; 16] = {
    let mut t = [[(0usize, 0u8); 2]; 16];
    let mut s = 0;
    while s < 16 {
        t[s][0] = step(s, 0);
        t[s][1] = step(s, 1);
        s += 1;
    }
    t
};

/// Table 5.11: the flush bits as a function of the final state.
#[rustfmt::skip]
const FLUSH: [[u8; 4]; 16] = [
    [0,0,0,0],[1,0,0,0],[1,1,0,0],[0,1,0,0],[0,1,1,0],[1,1,1,0],[1,0,1,0],[0,0,1,0],
    [0,0,1,1],[1,0,1,1],[1,1,1,1],[0,1,1,1],[0,1,0,1],[1,1,0,1],[1,0,0,1],[0,0,0,1],
];

/// Encode one FEC block: `bytes` = `data_bytes()` octets, MSB first (missing octets are zero); returns `t.symbols` points.
pub fn encode_block(t: &Table, bytes: &[u8]) -> Vec<Complex32> {
    let n = t.n;
    let dl = n - 4;
    let mut d = vec![0u8; n];
    let mut p = vec![0u8; n];
    let mut q = vec![0u8; n];
    for (i, v) in d.iter_mut().take(dl).enumerate() {
        *v = bytes.get(i / 8).map_or(0, |b| (b >> (7 - i % 8)) & 1);
    }
    scramble(&mut d[..dl]);
    let mut s = 0usize;
    for i in 0..dl {
        let (nx, pb) = TRELLIS[s][usize::from(d[i])];
        p[i] = pb;
        s = nx;
    }
    d[dl..dl + 4].copy_from_slice(&FLUSH[s]);
    for i in 0..4 {
        let (nx, pb) = TRELLIS[s][usize::from(d[dl + i])];
        p[dl + i] = pb;
        s = nx;
    }
    let mut s2 = 0usize;
    for i in 0..n {
        let (nx, pb) = TRELLIS[s2][usize::from(d[usize::from(t.perm[i])])];
        q[i] = pb;
        s2 = nx;
    }
    let bit = |m: usize| -> usize {
        usize::from(if m < n {
            d[m]
        } else if m < 2 * n {
            p[m - n]
        } else {
            q[m - 2 * n]
        })
    };
    let c = constellation(t.modulation());
    (0..t.symbols)
        .map(|i| {
            let mut v = 0usize;
            for b in 0..t.bps {
                v = v * 2 + bit(usize::from(t.map[i * t.bps + b]));
            }
            c[v % c.len()]
        })
        .collect()
}

const NEG: f32 = -1e30;

/// Early-stop test of the turbo decoder on the current decision.
pub type StopTest<'a> = &'a dyn Fn(&[u8]) -> bool;

/// Max-log-MAP over the 16-state trellis: systematic LLR `ls`, parity `lp`; extrinsic into `ext`;
/// `terminated`: the last state is 0.
#[allow(clippy::too_many_arguments)]
fn map_decode(
    n: usize,
    ls: &[f32],
    lp: &[f32],
    apriori: &[f32],
    a: &mut Vec<f32>,
    b: &mut Vec<f32>,
    ext: &mut [f32],
    terminated: bool,
) {
    a.clear();
    a.resize((n + 1) * 16, NEG);
    b.clear();
    b.resize((n + 1) * 16, NEG);
    a[0] = 0.0;
    for i in 0..n {
        let sa = (ls[i] + apriori[i]) * 0.5;
        let pa = lp[i] * 0.5;
        let (ap, an) = a.split_at_mut((i + 1) * 16);
        let ap = &ap[i * 16..];
        let an = &mut an[..16];
        for s in 0..16 {
            let v = ap[s];
            if v < -1e29 {
                continue;
            }
            for u in 0..2 {
                let (nx, pb) = TRELLIS[s][u];
                let g = (if u == 1 { -sa } else { sa }) + (if pb == 1 { -pa } else { pa });
                let t = &mut an[nx];
                *t = t.max(v + g);
            }
        }
    }
    if terminated {
        b[n * 16] = 0.0;
    } else {
        b[n * 16..].fill(0.0);
    }
    for i in (1..n).rev() {
        let sa = (ls[i] + apriori[i]) * 0.5;
        let pa = lp[i] * 0.5;
        let (bp, bn) = b.split_at_mut((i + 1) * 16);
        let bp = &mut bp[i * 16..];
        for s in 0..16 {
            let mut best = NEG;
            for u in 0..2 {
                let (nx, pb) = TRELLIS[s][u];
                let g = (if u == 1 { -sa } else { sa }) + (if pb == 1 { -pa } else { pa });
                best = best.max(g + bn[nx]);
            }
            bp[s] = best;
        }
    }
    for i in 0..n {
        let pa = lp[i] * 0.5;
        let ap = &a[i * 16..i * 16 + 16];
        let bn = &b[(i + 1) * 16..(i + 2) * 16];
        let (mut m0, mut m1) = (NEG, NEG);
        for s in 0..16 {
            if ap[s] < -1e29 {
                continue;
            }
            for u in 0..2 {
                let (nx, pb) = TRELLIS[s][u];
                let g = if pb == 1 { -pa } else { pa };
                let v = ap[s] + g + bn[nx];
                if u == 1 {
                    m1 = m1.max(v);
                } else {
                    m0 = m0.max(v);
                }
            }
        }
        ext[i] = m0 - m1;
    }
}

/// Turbo decoder of one FEC block (keeps its work buffers).
#[derive(Default)]
pub struct TurboDecoder {
    a: Vec<f32>,
    b: Vec<f32>,
    ld: Vec<f32>,
    lp: Vec<f32>,
    lq: Vec<f32>,
    ext1: Vec<f32>,
    ext2: Vec<f32>,
}

impl TurboDecoder {
    /// Decode from the channel LLRs (`t.symbols * t.bps`, table column order), up to `max_iter`
    /// iterations. Returns the `data_bytes()` octets, descrambled. `ok`, if given, is tested after every
    /// iteration on the current decision; decoding stops early when it returns true.
    pub fn decode(
        &mut self,
        t: &Table,
        llr: &[f32],
        max_iter: usize,
        ok: Option<StopTest>,
    ) -> Vec<u8> {
        let n = t.n;
        self.ld.clear();
        self.ld.resize(n, 0.0);
        self.lp.clear();
        self.lp.resize(n, 0.0);
        self.lq.clear();
        self.lq.resize(n, 0.0);
        for (i, &m) in t.map.iter().enumerate() {
            let v = llr.get(i).copied().unwrap_or(0.0);
            let v = if v.is_finite() { v } else { 0.0 };
            let m = usize::from(m);
            if m < n {
                self.ld[m] += v;
            } else if m < 2 * n {
                self.lp[m - n] += v;
            } else if m < 3 * n {
                self.lq[m - 2 * n] += v;
            }
        }
        let perm: Vec<usize> = t.perm.iter().map(|&p| usize::from(p)).collect();
        let ls2: Vec<f32> = perm.iter().map(|&p| self.ld[p]).collect();
        let mut ap1 = vec![0f32; n];
        let mut ap2 = vec![0f32; n];
        self.ext1.clear();
        self.ext1.resize(n, 0.0);
        self.ext2.clear();
        self.ext2.resize(n, 0.0);
        let mut out = vec![0u8; t.data_bytes()];
        let mut desc = vec![0u8; n - 4];
        for _ in 0..max_iter.max(1) {
            map_decode(
                n,
                &self.ld,
                &self.lp,
                &ap1,
                &mut self.a,
                &mut self.b,
                &mut self.ext1,
                true,
            );
            self.ext1.iter_mut().for_each(|v| *v *= 0.72);
            for i in 0..n {
                ap2[i] = self.ext1[perm[i]];
            }
            map_decode(
                n,
                &ls2,
                &self.lq,
                &ap2,
                &mut self.a,
                &mut self.b,
                &mut self.ext2,
                false,
            );
            self.ext2.iter_mut().for_each(|v| *v *= 0.72);
            for i in 0..n {
                ap1[perm[i]] = self.ext2[i];
            }
            for (i, d) in desc.iter_mut().enumerate() {
                *d = u8::from(self.ld[i] + ap1[i] + self.ext1[i] < 0.0);
            }
            scramble(&mut desc);
            out.fill(0);
            for (i, &d) in desc.iter().enumerate() {
                if let Some(o) = out.get_mut(i / 8) {
                    *o |= d << (7 - i % 8);
                }
            }
            if ok.is_some_and(|f| f(&out)) {
                break;
            }
        }
        out
    }
}
