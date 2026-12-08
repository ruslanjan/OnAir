// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CDR (China Digital Radio, GY/T 268.1-2013): the parameters and building blocks of the physical layer that the transmitter and the
//! receiver share. Port of `core/src/cdr/cdr_phy.cpp`. Clause and table numbers refer to GY/T 268.1-2013.
//!
//! The signal: OFDM at 816 ksps, sub-frames of 160 ms (a beacon and SN OFDM symbols), four sub-frames make a logical frame of 640 ms,
//! four logical frames a super frame. The spectrum is built from 100 kHz sub-bands (some only half used) placed around the centre of an
//! FM channel, so that an analogue FM programme can keep the middle (spectrum modes 9, 10, 22 and 23).

use onair_core::Complex32;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::{Arc, Mutex, OnceLock};

type C = Complex32;

pub const FS: f64 = 816_000.0;
pub const SUBFRAME_LEN: usize = 130_560;
pub const SI_BITS: usize = 48;
pub const SI_CODED: usize = 216;
pub const SI_SYMBOLS: usize = 108;

/// Table 1 and the tables of clause 5 that depend on the transmission mode.
#[derive(Debug, Clone, Copy)]
pub struct TxParams {
    pub tm: i32,
    pub ns: usize,
    pub nb: usize,
    pub tu: usize,
    pub tcp: usize,
    pub ts: usize,
    pub tbcp: usize,
    pub tb: usize,
    pub tg: usize,
    pub sn: usize,
    pub nv: usize,
    pub df: f64,
    pub dfb: f64,
    pub l: usize,
    pub nzc: i64,
    pub m: i64,
    pub si_rows: usize,
    pub si_per_row: usize,
    pub si_pos: [[usize; 4]; 2],
    pub sdis_rows: usize,
    pub sdis_valid: usize,
    pub msds_per_band: usize,
    pub sdis_per_band: usize,
    pub q: [usize; 3],
}

const TX: [TxParams; 3] = [
    TxParams {
        tm: 1,
        ns: 2048,
        nb: 1024,
        tu: 2048,
        tcp: 240,
        ts: 2288,
        tbcp: 384,
        tb: 2432,
        tg: 23,
        sn: 56,
        nv: 242,
        df: 398.4375,
        dfb: 796.875,
        l: 120,
        nzc: 967,
        m: 48,
        si_rows: 27,
        si_per_row: 4,
        si_pos: [[11, 55, 75, 103], [144, 164, 192, 228]],
        sdis_rows: 2,
        sdis_valid: 0,
        msds_per_band: 46080,
        sdis_per_band: 1704,
        q: [846, 1698, 2550],
    },
    TxParams {
        tm: 2,
        ns: 1024,
        nb: 512,
        tu: 1024,
        tcp: 140,
        ts: 1164,
        tbcp: 332,
        tb: 1356,
        tg: 12,
        sn: 111,
        nv: 122,
        df: 796.875,
        dfb: 1593.75,
        l: 60,
        nzc: 487,
        m: 12,
        si_rows: 54,
        si_per_row: 2,
        si_pos: [[15, 43, 0, 0], [84, 104, 0, 0]],
        sdis_rows: 3,
        sdis_valid: 72,
        msds_per_band: 46080,
        sdis_per_band: 1576,
        q: [782, 1570, 2358],
    },
    TxParams {
        tm: 3,
        ns: 2048,
        nb: 1024,
        tu: 2048,
        tcp: 56,
        ts: 2104,
        tbcp: 168,
        tb: 2216,
        tg: 21,
        sn: 61,
        nv: 242,
        df: 398.4375,
        dfb: 796.875,
        l: 120,
        nzc: 967,
        m: 48,
        si_rows: 27,
        si_per_row: 4,
        si_pos: [[11, 55, 75, 103], [144, 164, 192, 228]],
        sdis_rows: 1,
        sdis_valid: 128,
        msds_per_band: 50688,
        sdis_per_band: 1360,
        q: [674, 1354, 2034],
    },
];

pub fn tx_params(tm: i32) -> Option<&'static TxParams> {
    if (1..=3).contains(&tm) {
        Some(&TX[tm as usize - 1])
    } else {
        None
    }
}

pub const QPSK: usize = 0;
pub const QAM16: usize = 1;
pub const QAM64: usize = 2;

pub fn mod_bits(m: usize) -> usize {
    2 + 2 * m
}

pub fn mod_text(m: i32) -> &'static str {
    match m {
        0 => "QPSK",
        1 => "16QAM",
        2 => "64QAM",
        _ => "-",
    }
}

/// Table 2: the six spectrum modes.
#[derive(Debug, Clone, Copy)]
pub struct SpectrumMode {
    pub index: i32,
    pub class_a: bool,
    pub ni: usize,
    pub nominal_khz: i32,
    pub halves: usize,
    pub half: [(usize, bool); 4],
    pub inner_khz: i32,
    pub outer_khz: i32,
    pub text: &'static str,
}

const SPEC: [SpectrumMode; 6] = [
    SpectrumMode {
        index: 1,
        class_a: false,
        ni: 1,
        nominal_khz: 0,
        halves: 2,
        half: [(3, false), (3, true), (0, false), (0, false)],
        inner_khz: 0,
        outer_khz: 50,
        text: "100 kHz, all digital",
    },
    SpectrumMode {
        index: 2,
        class_a: true,
        ni: 2,
        nominal_khz: 50,
        halves: 4,
        half: [(2, false), (2, true), (3, false), (3, true)],
        inner_khz: 0,
        outer_khz: 100,
        text: "200 kHz, all digital",
    },
    SpectrumMode {
        index: 9,
        class_a: true,
        ni: 1,
        nominal_khz: 150,
        halves: 2,
        half: [(1, false), (4, true), (0, false), (0, false)],
        inner_khz: 150,
        outer_khz: 200,
        text: "2 x 50 kHz beside stereo FM",
    },
    SpectrumMode {
        index: 10,
        class_a: false,
        ni: 2,
        nominal_khz: 200,
        halves: 4,
        half: [(1, false), (1, true), (5, false), (5, true)],
        inner_khz: 150,
        outer_khz: 250,
        text: "2 x 100 kHz beside stereo FM",
    },
    SpectrumMode {
        index: 22,
        class_a: false,
        ni: 1,
        nominal_khz: 100,
        halves: 2,
        half: [(2, false), (4, true), (0, false), (0, false)],
        inner_khz: 100,
        outer_khz: 150,
        text: "2 x 50 kHz beside mono FM",
    },
    SpectrumMode {
        index: 23,
        class_a: true,
        ni: 2,
        nominal_khz: 150,
        halves: 4,
        half: [(1, false), (1, true), (4, false), (4, true)],
        inner_khz: 100,
        outer_khz: 200,
        text: "2 x 100 kHz beside mono FM",
    },
];

pub fn spectrum_mode(index: i32) -> Option<&'static SpectrumMode> {
    SPEC.iter().find(|s| s.index == index)
}

pub const SPECTRUM_MODES: [i32; 6] = [1, 2, 9, 10, 22, 23];

pub fn nominal_code(khz: i32) -> i32 {
    khz / 50
}

/// Annex C: carrier numbers (FFT bins around the signal centre) of one half-sub-band, ascending; sync = the beacon's sync signal.
pub fn half_carriers(tm: i32, class_a: bool, band: usize, upper: bool, sync: bool) -> Vec<i32> {
    const OFDM13B: [i32; 5] = [-502, -250, 0, 250, 502];
    const OFDM13A: [i32; 4] = [-376, -126, 126, 376];
    const OFDM2B: [i32; 5] = [-250, -126, 0, 126, 250];
    const OFDM2A: [i32; 4] = [-188, -62, 62, 188];
    const SYNC13B: [i32; 5] = [-251, -125, 0, 125, 251];
    const SYNC13A: [i32; 4] = [-188, -63, 63, 188];
    const SYNC2B: [i32; 5] = [-125, -63, 0, 63, 125];
    const SYNC2A: [i32; 4] = [-94, -31, 31, 94];
    let t2 = tm == 2;
    if band < 1 || band > if class_a { 4 } else { 5 } {
        return Vec::new();
    }
    let c: &[i32] = match (sync, t2, class_a) {
        (true, true, true) => &SYNC2A,
        (true, true, false) => &SYNC2B,
        (true, false, true) => &SYNC13A,
        (true, false, false) => &SYNC13B,
        (false, true, true) => &OFDM2A,
        (false, true, false) => &OFDM2B,
        (false, false, true) => &OFDM13A,
        (false, false, false) => &OFDM13B,
    };
    let h = match (sync, t2) {
        (true, true) => 30,
        (true, false) => 60,
        (false, true) => 61,
        (false, false) => 121,
    };
    let centre = c[band - 1];
    (1..=h)
        .map(|i| {
            if upper {
                centre + i
            } else {
                centre - h - 1 + i
            }
        })
        .collect()
}

pub const ELEM_DATA: u8 = 0;
pub const ELEM_SI: u8 = 1;
pub const ELEM_PILOT: u8 = 2;

/// Where the symbols of one transmission mode / spectrum mode go.
#[derive(Debug)]
pub struct Layout {
    pub tm: i32,
    pub sm: i32,
    pub ni: usize,
    pub nv: usize,
    pub cols: usize,
    pub sn: usize,
    pub tp: &'static TxParams,
    pub spec: &'static SpectrumMode,
    pub carrier: Vec<i32>,
    pub sync_carrier: Vec<i32>,
    pub beacon_seq: Vec<C>,
    pub kind: Vec<u8>,
    pub si_sym: Vec<i16>,
    pub si_half: Vec<i16>,
    pub pilot: Vec<C>,
    /// Logical frame: element p = q * SN * cols + row * cols + col.
    pub sdis_pos: Vec<usize>,
    pub msds_pos: Vec<usize>,
}

impl Layout {
    pub fn elems(&self) -> usize {
        4 * self.sn * self.cols
    }
    pub fn codewords_for(&self, m: usize) -> usize {
        self.msds_pos.len() * mod_bits(m) / 9216
    }
    pub fn sdi_bits(&self, m: usize) -> usize {
        (self.tp.q[m.min(2)] + 6) * self.ni - 6
    }
    pub fn msd_bits(&self, m: usize, rate: usize) -> usize {
        self.codewords_for(m) * super::ldpc::info_bits(rate)
    }
}

/// 5.6.2: columns (1-based) of the scattered pilots in a row of type (a - 1) mod 3.
fn pilot_columns(tm: i32, ty: usize) -> Vec<usize> {
    let (up, lo, n_up, n_lo): ([i32; 3], [i32; 3], [i32; 3], [i32; 3]) = if tm == 2 {
        ([62, 66, 70], [61, 57, 53], [5, 4, 4], [5, 4, 4])
    } else {
        ([122, 126, 130], [121, 117, 113], [10, 9, 9], [10, 9, 9])
    };
    let mut c = Vec::new();
    for p in -n_lo[ty]..=0 {
        c.push((12 * p + lo[ty]) as usize);
    }
    for p in 0..=n_up[ty] {
        c.push((12 * p + up[ty]) as usize);
    }
    c
}

fn build_layout(tm: i32, sm: i32) -> Option<Layout> {
    let tp = tx_params(tm)?;
    let sp = spectrum_mode(sm)?;
    let (ni, nv, sn) = (sp.ni, tp.nv, tp.sn);
    let cols = nv * ni;
    let mut carrier = Vec::new();
    let mut sync_carrier = Vec::new();
    for &(band, upper) in &sp.half[..sp.halves] {
        carrier.extend(half_carriers(tm, sp.class_a, band, upper, false));
        sync_carrier.extend(half_carriers(tm, sp.class_a, band, upper, true));
    }
    if carrier.len() != cols || sync_carrier.len() != tp.l * ni {
        return None;
    }
    // 5.9.1: Pb(n) = exp(-j (-1)^n 2 pi m (n (n + 1) / 2) / Nzc)
    let beacon_seq = (0..sync_carrier.len() as i64)
        .map(|n| {
            let tri = (n * (n + 1) / 2) % tp.nzc;
            let ph = 2.0 * PI * tp.m as f64 * tri as f64 / tp.nzc as f64
                * if n & 1 != 0 { -1.0 } else { 1.0 };
            C::new(ph.cos() as f32, -ph.sin() as f32)
        })
        .collect();
    let mut kind = vec![ELEM_DATA; sn * cols];
    let mut si_sym = vec![-1i16; sn * cols];
    let mut si_half = vec![-1i16; sn * cols];
    let mut pilot = vec![C::new(0.0, 0.0); sn * cols];
    for a in 0..sn {
        let pc = pilot_columns(tm, a % 3);
        for t in 0..ni {
            for u in 0..2 {
                for k in 0..tp.si_per_row {
                    let e = a * cols + t * nv + tp.si_pos[u][k] - 1;
                    kind[e] = ELEM_SI;
                    si_sym[e] = ((a % tp.si_rows) * tp.si_per_row + k) as i16;
                    si_half[e] = (2 * t + u) as i16;
                }
            }
            for &b in &pc {
                let e = a * cols + t * nv + b - 1;
                if kind[e] != ELEM_DATA {
                    return None;
                }
                kind[e] = ELEM_PILOT;
            }
        }
    }
    // 5.5 / 5.6.2: the pilot symbols from the x^11 + x^9 + 1 register (initial 10100101010), QPSK with beta = sqrt 2, rows 1 to 3;
    // later rows repeat them
    {
        let init = [1u16, 0, 1, 0, 0, 1, 0, 1, 0, 1, 0];
        let mut r: u16 = init.iter().enumerate().map(|(i, &b)| b << i).sum();
        for a in 0..3.min(sn) {
            for c in 0..cols {
                let e = a * cols + c;
                if kind[e] != ELEM_PILOT {
                    continue;
                }
                let b = [((r >> 10) & 1) as u8, ((r >> 2) & 1) as u8];
                let fb = ((r >> 8) ^ (r >> 10)) & 1;
                r = ((r << 1) | fb) & 0x7FF;
                pilot[e] = map_bits(&b, QPSK, 2f32.sqrt());
            }
        }
        for a in 3..sn {
            for c in 0..cols {
                let e = a * cols + c;
                if kind[e] == ELEM_PILOT {
                    pilot[e] = pilot[(a % 3) * cols + c];
                }
            }
        }
    }
    // 5.6.3: SDIS and MSDS fill orders
    let per_sub = sn * cols;
    let mut fill_index = vec![usize::MAX; 4 * per_sub];
    let mut is_msds = vec![false; 4 * per_sub];
    let mut fill = Vec::new();
    let mut sdis_pos = Vec::new();
    for t in 0..ni {
        for q in 0..4 {
            for a in 0..sn {
                let mut seen = 0;
                for b in 0..nv {
                    let c = t * nv + b;
                    if kind[a * cols + c] != ELEM_DATA {
                        continue;
                    }
                    let pos = q * per_sub + a * cols + c;
                    let sdis = a < tp.sdis_rows || (a == tp.sdis_rows && seen < tp.sdis_valid);
                    seen += 1;
                    if sdis {
                        sdis_pos.push(pos);
                    } else {
                        fill_index[pos] = fill.len();
                        fill.push(pos);
                        is_msds[pos] = true;
                    }
                }
            }
        }
    }
    if sdis_pos.len() != tp.sdis_per_band * ni || fill.len() != tp.msds_per_band * ni {
        return None;
    }
    // 5.7: interleaving blocks B_j
    let rows_per_sub = sn - tp.sdis_rows;
    let r = interleaver(tp.msds_per_band);
    let mut msds_pos = vec![usize::MAX; fill.len()];
    for j in 1..=ni {
        let mut list = Vec::with_capacity(tp.msds_per_band);
        for rp in 1..=4 * rows_per_sub {
            let k = (rp - 1) / rows_per_sub;
            let a = tp.sdis_rows + (rp - 1) % rows_per_sub;
            let lm1 = (((j as i64 - 1) - (rp as i64 - 1) * (ni as i64 - 1)).rem_euclid(ni as i64))
                as usize;
            for b in 0..nv {
                let pos = k * per_sub + a * cols + lm1 * nv + b;
                if is_msds[pos] {
                    list.push(pos);
                }
            }
        }
        if list.len() != tp.msds_per_band || r.len() != tp.msds_per_band {
            return None;
        }
        for n in 0..tp.msds_per_band {
            msds_pos[fill_index[list[r[n]]]] = list[n];
        }
    }
    if msds_pos.contains(&usize::MAX) {
        return None;
    }
    Some(Layout {
        tm,
        sm,
        ni,
        nv,
        cols,
        sn,
        tp,
        spec: sp,
        carrier,
        sync_carrier,
        beacon_seq,
        kind,
        si_sym,
        si_half,
        pilot,
        sdis_pos,
        msds_pos,
    })
}

/// Cached; None for invalid modes.
pub fn layout_for(tm: i32, sm: i32) -> Option<Arc<Layout>> {
    static CACHE: OnceLock<Mutex<HashMap<i32, Option<Arc<Layout>>>>> = OnceLock::new();
    let key = tm * 100 + sm;
    let cache = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    if let Ok(c) = cache.lock()
        && let Some(v) = c.get(&key)
    {
        return v.clone();
    }
    let l = build_layout(tm, sm).map(Arc::new);
    if let Ok(mut c) = cache.lock() {
        c.insert(key, l.clone());
    }
    l
}

/// 5.10 sub-frame allocation: the logical frame p and logical sub-frame q that physical sub-frame `sub` of physical frame `frame`
/// carries. alloc 1..3.
pub fn phys_to_logical(alloc: i32, frame: usize, sub: usize) -> (usize, usize) {
    match alloc {
        2 => {
            let z = (frame & 1) * 4 + sub;
            ((frame & !1) + (z & 1), z >> 1)
        }
        3 => (sub, frame),
        _ => (frame, sub),
    }
}

pub fn logical_to_phys(alloc: i32, p: usize, q: usize) -> (usize, usize) {
    for f in 0..4 {
        for s in 0..4 {
            if phys_to_logical(alloc, f, s) == (p, q) {
                return (f, s);
            }
        }
    }
    (p, q)
}

/// 5.3.1: v_n = u_R(n) for a block of nmux.
pub fn interleaver(nmux: usize) -> Arc<Vec<usize>> {
    static CACHE: OnceLock<Mutex<HashMap<usize, Arc<Vec<usize>>>>> = OnceLock::new();
    let cache = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    if let Ok(c) = cache.lock()
        && let Some(v) = c.get(&nmux)
    {
        return v.clone();
    }
    let mut s = 1usize;
    while s < nmux {
        s <<= 1;
    }
    let g = (s / 4).saturating_sub(1);
    let mut v = Vec::with_capacity(nmux);
    let mut p = 0usize;
    for i in 0..s {
        if i > 0 {
            p = (5 * p + g) % s;
        }
        if p < nmux {
            v.push(p);
        }
    }
    let v = Arc::new(v);
    if let Ok(mut c) = cache.lock() {
        c.insert(nmux, v.clone());
    }
    v
}

// ---------------------------------------------------------------- constellations (5.4.1)

fn level16(s: u8, a: u8) -> f32 {
    ((1 - 2 * s as i32) * (3 - 2 * a as i32)) as f32
}
fn level64(s: u8, a: u8, b: u8) -> f32 {
    ((1 - 2 * s as i32) * (7 - 4 * a as i32 - 2 * (a ^ b) as i32)) as f32
}
const Q16: f32 = 0.316_227_77;
const Q64: f32 = 0.154_303_35;

/// bits: mod_bits(m) values; beta: 1 for the data, sqrt 2 for the SI and the pilots (QPSK only).
pub fn map_bits(b: &[u8], m: usize, beta: f32) -> C {
    let g = |i: usize| b.get(i).copied().unwrap_or(0) & 1;
    match m {
        QPSK => {
            let a = beta * std::f32::consts::FRAC_1_SQRT_2;
            C::new(
                (1 - 2 * g(0) as i32) as f32 * a,
                (1 - 2 * g(1) as i32) as f32 * a,
            )
        }
        QAM16 => C::new(level16(g(0), g(2)) * Q16, level16(g(1), g(3)) * Q16),
        _ => C::new(
            level64(g(0), g(2), g(4)) * Q64,
            level64(g(1), g(3), g(5)) * Q64,
        ),
    }
}

fn axis_llr(x: f32, nvar: f32, m: usize, beta: f32, out: &mut [f32; 3]) {
    if m == QPSK {
        let a = beta * std::f32::consts::FRAC_1_SQRT_2;
        out[0] = 4.0 * a * x / nvar;
        return;
    }
    let nb = if m == QAM16 { 2 } else { 3 };
    let mut best = [[f32::MAX; 2]; 3];
    for v in 0..(1u8 << nb) {
        let s = (v >> (nb - 1)) & 1;
        let a = (v >> (nb - 2)) & 1;
        let b = if nb == 3 { v & 1 } else { 0 };
        let lv = if nb == 2 {
            level16(s, a) * Q16
        } else {
            level64(s, a, b) * Q64
        };
        let d = (x - lv) * (x - lv);
        let bits = [s, a, b];
        for k in 0..nb {
            let e = &mut best[k][bits[k] as usize];
            *e = e.min(d);
        }
    }
    for k in 0..nb {
        out[k] = (best[k][1] - best[k][0]) / nvar;
    }
}

/// Max-log LLRs, positive favours 0. nvar: noise variance of the complex point.
pub fn demap(z: C, nvar: f32, m: usize, llr: &mut [f32], beta: f32) {
    let nvar = if nvar.is_finite() {
        nvar.max(1e-6)
    } else {
        1.0
    };
    let (re, im) = if z.re.is_finite() && z.im.is_finite() {
        (z.re, z.im)
    } else {
        (0.0, 0.0)
    };
    let mut li = [0f32; 3];
    let mut lq = [0f32; 3];
    axis_llr(re, nvar, m, beta, &mut li);
    axis_llr(im, nvar, m, beta, &mut lq);
    let nb = m.min(2) + 1;
    for k in 0..nb {
        if 2 * k + 1 < llr.len() {
            llr[2 * k] = li[k];
            llr[2 * k + 1] = lq[k];
        }
    }
}

/// 5.1 PRBS x^12 + x^11 + x^8 + x^6 + 1, initial state 100000000000, restarted at every logical frame.
pub struct Prbs(u16);

impl Default for Prbs {
    fn default() -> Self {
        Prbs(1)
    }
}

impl Prbs {
    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) -> u8 {
        let s = self.0;
        let out = (s >> 11) & 1;
        let fb = ((s >> 5) ^ (s >> 7) ^ (s >> 10) ^ (s >> 11)) & 1;
        self.0 = ((s << 1) | fb) & 0xFFF;
        out as u8
    }
}

/// XOR with the PRBS from its start (scrambling and descrambling).
pub fn scramble_bits(bits: &mut [u8]) {
    let mut p = Prbs::default();
    for b in bits {
        *b ^= p.next();
    }
}

// ---------------------------------------------------------------- system information (4.6)

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SysInfo {
    pub multi_freq: bool,
    pub next_freq: i32,
    pub nominal: i32,
    pub spec: i32,
    pub frame: usize,
    pub subframe: usize,
    pub alloc: i32,
    pub sdi_mod: usize,
    pub msd_mod: usize,
    pub hier: i32,
    pub uniform: bool,
    pub rate_hi: usize,
    pub rate_lo: usize,
}

impl Default for SysInfo {
    fn default() -> Self {
        SysInfo {
            multi_freq: false,
            next_freq: 511,
            nominal: 0,
            spec: 1,
            frame: 0,
            subframe: 0,
            alloc: 1,
            sdi_mod: 0,
            msd_mod: 0,
            hier: 0,
            uniform: true,
            rate_hi: 3,
            rate_lo: 0,
        }
    }
}

/// The CRC of 4.6 (Figure 5): returns b42..b47 packed, MSB = b42.
pub fn crc6(bits: &[u8]) -> u32 {
    let mut r = [1u32; 6];
    for &b in bits {
        let f = (b as u32 & 1) ^ r[5];
        r[5] = r[4] ^ f;
        r[4] = r[3];
        r[3] = r[2] ^ f;
        r[2] = r[1] ^ f;
        r[1] = r[0] ^ f;
        r[0] = f;
    }
    (r[5] << 5) | (r[4] << 4) | (r[3] << 3) | (r[2] << 2) | (r[1] << 1) | r[0]
}

fn put_bits(b: &mut [u8], pos: usize, n: usize, v: u32) {
    for i in 0..n {
        b[pos + i] = ((v >> (n - 1 - i)) & 1) as u8;
    }
}
fn get_bits(b: &[u8], pos: usize, n: usize) -> u32 {
    (0..n).fold(0, |a, i| (a << 1) | (b[pos + i] & 1) as u32)
}

pub fn si_to_bits(si: &SysInfo) -> [u8; SI_BITS] {
    let mut b = [0u8; SI_BITS];
    b[0] = (!si.multi_freq) as u8;
    put_bits(
        &mut b,
        1,
        9,
        if si.multi_freq {
            si.next_freq as u32
        } else {
            511
        },
    );
    put_bits(&mut b, 10, 3, si.nominal as u32);
    put_bits(&mut b, 13, 6, si.spec as u32);
    put_bits(&mut b, 19, 2, si.frame as u32);
    put_bits(&mut b, 21, 2, si.subframe as u32);
    put_bits(&mut b, 23, 2, si.alloc as u32);
    put_bits(&mut b, 25, 2, si.sdi_mod as u32);
    put_bits(&mut b, 27, 2, si.msd_mod as u32);
    put_bits(&mut b, 29, 2, si.hier as u32);
    b[31] = si.uniform as u8;
    put_bits(&mut b, 32, 2, si.rate_hi as u32);
    put_bits(
        &mut b,
        34,
        2,
        if si.hier != 0 { si.rate_lo as u32 } else { 0 },
    );
    let c = crc6(&b[..42]);
    put_bits(&mut b, 42, 6, c);
    b
}

/// None: CRC error.
pub fn si_from_bits(b: &[u8]) -> Option<SysInfo> {
    if b.len() < SI_BITS || crc6(&b[..42]) != get_bits(b, 42, 6) {
        return None;
    }
    Some(SysInfo {
        multi_freq: b[0] == 0,
        next_freq: get_bits(b, 1, 9) as i32,
        nominal: get_bits(b, 10, 3) as i32,
        spec: get_bits(b, 13, 6) as i32,
        frame: get_bits(b, 19, 2) as usize,
        subframe: get_bits(b, 21, 2) as usize,
        alloc: get_bits(b, 23, 2) as i32,
        sdi_mod: get_bits(b, 25, 2) as usize,
        msd_mod: get_bits(b, 27, 2) as usize,
        hier: get_bits(b, 29, 2) as i32,
        uniform: b[31] != 0,
        rate_hi: get_bits(b, 32, 2) as usize,
        rate_lo: get_bits(b, 34, 2) as usize,
    })
}

/// 1/4 convolutional code (5.2.1), interleaver (5.3.2) and QPSK with beta = sqrt 2: 108 symbols.
pub fn si_symbols(si: &SysInfo) -> [C; SI_SYMBOLS] {
    let bits = si_to_bits(si);
    let mut code = [0u8; SI_CODED];
    conv_encode(&bits, &mut code);
    let r = interleaver(SI_CODED);
    let v: Vec<u8> = (0..SI_CODED).map(|n| code[r[n]]).collect();
    let mut out = [C::new(0.0, 0.0); SI_SYMBOLS];
    for (i, o) in out.iter_mut().enumerate() {
        *o = map_bits(&v[2 * i..2 * i + 2], QPSK, 2f32.sqrt());
    }
    out
}

// ---------------------------------------------------------------- convolutional code (5.2.1)

const G: [u32; 4] = [0o133, 0o171, 0o145, 0o133];

fn conv_out(state: u32, bit: u32) -> [u8; 4] {
    // register: bit 6 = a_i, bit 5 = a_i-1 ... bit 0 = a_i-6
    let r = (bit << 6) | state;
    G.map(|g| ((r & g).count_ones() & 1) as u8)
}

/// The 1/4 code of 5.2.1 (generators 133 171 145 133, 6 tail bits): 4 (n + 6) code bits.
pub fn conv_encode(a: &[u8], x: &mut [u8]) {
    let n = a.len();
    let mut state = 0u32;
    for i in 0..n + 6 {
        let bit = if i < n { (a[i] & 1) as u32 } else { 0 };
        let o = conv_out(state, bit);
        if 4 * i + 3 < x.len() {
            x[4 * i..4 * i + 4].copy_from_slice(&o);
        }
        state = ((bit << 6) | state) >> 1;
    }
}

/// Soft Viterbi: llr[4 (n + 6)] (positive favours 0), returns the n information bits.
pub fn conv_decode(llr: &[f32], n: usize) -> Vec<u8> {
    let steps = n + 6;
    let mut metric = vec![f32::NEG_INFINITY; 64];
    metric[0] = 0.0;
    let mut dec: Vec<u64> = vec![0; steps];
    let mut outs = [[0u8; 4]; 128];
    for s in 0..64u32 {
        for b in 0..2u32 {
            outs[(s * 2 + b) as usize] = conv_out(s, b);
        }
    }
    for (i, d) in dec.iter_mut().enumerate() {
        let l: [f32; 4] = std::array::from_fn(|k| {
            let v = llr.get(4 * i + k).copied().unwrap_or(0.0);
            if v.is_finite() { v } else { 0.0 }
        });
        let mut next = vec![f32::NEG_INFINITY; 64];
        let mut bits = 0u64;
        for s in 0..64u32 {
            let m = metric[s as usize];
            if m == f32::NEG_INFINITY {
                continue;
            }
            let max_b = if i < n { 2 } else { 1 };
            for b in 0..max_b {
                let o = &outs[(s * 2 + b) as usize];
                let bm: f32 = (0..4)
                    .map(|k| if o[k] == 0 { l[k] } else { -l[k] })
                    .sum::<f32>()
                    * 0.5;
                let ns = ((b << 6) | s) >> 1;
                let v = m + bm;
                if v > next[ns as usize] {
                    next[ns as usize] = v;
                    // remember the dropped bit (s & 1) to go back
                    if s & 1 != 0 {
                        bits |= 1 << ns;
                    } else {
                        bits &= !(1 << ns);
                    }
                }
            }
        }
        *d = bits;
        metric = next;
    }
    // trace back from state 0
    let mut s = 0u32;
    let mut out = vec![0u8; steps];
    for i in (0..steps).rev() {
        let dropped = ((dec[i] >> s) & 1) as u32;
        out[i] = ((s >> 5) & 1) as u8; // the newest bit sits in bit 5 of the next state
        s = ((s << 1) & 0x3F) | dropped;
    }
    out.truncate(n);
    out
}

// ---------------------------------------------------------------- GY/T 268.2 Annex C CRCs

pub fn crc8(d: &[u8]) -> u8 {
    let mut r = 0xFFu8;
    for &byte in d {
        for b in (0..8).rev() {
            let inb = (byte >> b) & 1;
            let top = r >> 7;
            r <<= 1;
            if inb ^ top != 0 {
                r ^= 0x31;
            }
        }
    }
    !r
}

/// MSB-first CRC-32 (MPEG-2) with the final inversion.
pub fn crc32(d: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &byte in d {
        c ^= (byte as u32) << 24;
        for _ in 0..8 {
            c = if c & 0x8000_0000 != 0 {
                (c << 1) ^ 0x04C1_1DB7
            } else {
                c << 1
            };
        }
    }
    !c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layouts_build() {
        for tm in 1..=3 {
            for sm in SPECTRUM_MODES {
                assert!(layout_for(tm, sm).is_some(), "tm {tm} sm {sm}");
            }
        }
    }

    #[test]
    fn si_round_trip_through_the_code() {
        let si = SysInfo {
            spec: 9,
            frame: 2,
            subframe: 3,
            alloc: 2,
            msd_mod: 1,
            rate_hi: 2,
            ..Default::default()
        };
        let b = si_to_bits(&si);
        assert_eq!(si_from_bits(&b), Some(si));
        let mut code = [0u8; SI_CODED];
        conv_encode(&b, &mut code);
        let mut llr: Vec<f32> = code
            .iter()
            .map(|&c| if c == 0 { 4.0 } else { -4.0 })
            .collect();
        for i in (0..llr.len()).step_by(7) {
            llr[i] = -llr[i] * 0.5;
        }
        assert_eq!(conv_decode(&llr, SI_BITS), b.to_vec());
    }
}
