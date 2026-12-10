// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T2 OFDM geometry (`core/src/t2/t2_tables.cpp`, `t2pilots.cpp`, `t2interleave.cpp`): FFT sizes and guard
//! intervals, the cell type of every carrier of every symbol (P2, data, frame-closing), the pilot values and the
//! frequency interleaver.

use super::tables::*;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// An FFT size of S2 field 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FftMode {
    pub code: u8,
    pub n: usize,
    pub n_p2: usize,
    pub k_normal: usize,
    pub k_ext: usize,
    pub name: &'static str,
}

const MODES: [FftMode; 8] = [
    FftMode {
        code: 0,
        n: 2048,
        n_p2: 8,
        k_normal: 1705,
        k_ext: 0,
        name: "2K",
    },
    FftMode {
        code: 1,
        n: 8192,
        n_p2: 2,
        k_normal: 6817,
        k_ext: 6913,
        name: "8K",
    },
    FftMode {
        code: 2,
        n: 4096,
        n_p2: 4,
        k_normal: 3409,
        k_ext: 0,
        name: "4K",
    },
    FftMode {
        code: 3,
        n: 1024,
        n_p2: 16,
        k_normal: 853,
        k_ext: 0,
        name: "1K",
    },
    FftMode {
        code: 4,
        n: 16384,
        n_p2: 1,
        k_normal: 13633,
        k_ext: 13921,
        name: "16K",
    },
    FftMode {
        code: 5,
        n: 32768,
        n_p2: 1,
        k_normal: 27265,
        k_ext: 27841,
        name: "32K",
    },
    FftMode {
        code: 1,
        n: 8192,
        n_p2: 2,
        k_normal: 6817,
        k_ext: 6913,
        name: "8K",
    },
    FftMode {
        code: 5,
        n: 32768,
        n_p2: 1,
        k_normal: 27265,
        k_ext: 27841,
        name: "32K",
    },
];

/// The mode of an S2 field 1 value (6 and 7 are 8K and 32K with the other S2 sequence).
pub fn fft_mode(code: u8) -> Option<FftMode> {
    MODES.get(code as usize).copied()
}

pub const NUM_GI: usize = 7;

/// Guard samples of guard interval `gi` (L1-pre order: 1/32 1/16 1/8 1/4 1/128 19/128 19/256).
pub fn guard_samples(n: usize, gi: u8) -> usize {
    match gi {
        0 => n / 32,
        1 => n / 16,
        2 => n / 8,
        3 => n / 4,
        4 => n / 128,
        5 => n * 19 / 128,
        6 => n * 19 / 256,
        _ => 0,
    }
}

pub fn guard_name(gi: u8) -> &'static str {
    ["1/32", "1/16", "1/8", "1/4", "1/128", "19/128", "19/256"]
        .get(gi as usize)
        .copied()
        .unwrap_or("?")
}

pub fn s1_name(s1: u8) -> &'static str {
    [
        "T2-Base SISO",
        "T2-Base MISO",
        "non-T2",
        "T2-Lite SISO",
        "T2-Lite MISO",
    ]
    .get(s1 as usize)
    .copied()
    .unwrap_or("reserved")
}

/// The sample rate of a channel bandwidth (MHz).
pub fn native_rate(bw_mhz: f64) -> f64 {
    match bw_mhz as u32 {
        8 => 64e6 / 7.0,
        7 => 8e6,
        6 => 48e6 / 7.0,
        5 => 40e6 / 7.0,
        10 => 80e6 / 7.0,
        _ => 131e6 / 71.0,
    }
}

pub const CELL_DATA: u8 = 0;
pub const CELL_P2_PILOT: u8 = 1;
pub const CELL_P2_PAPR: u8 = 2;
pub const CELL_TR_PAPR: u8 = 3;
pub const CELL_SCATTERED: u8 = 4;
pub const CELL_CONTINUAL: u8 = 5;

fn p2_papr(code: u8) -> &'static [u16] {
    match code {
        0 => &P2_PAPR_2K,
        1 => &P2_PAPR_8K,
        2 => &P2_PAPR_4K,
        3 => &P2_PAPR_1K,
        4 => &P2_PAPR_16K,
        _ => &P2_PAPR_32K,
    }
}

fn tr_papr(code: u8) -> &'static [u16] {
    match code {
        0 => &TR_PAPR_2K,
        1 => &TR_PAPR_8K,
        2 => &TR_PAPR_4K,
        3 => &TR_PAPR_1K,
        4 => &TR_PAPR_16K,
        _ => &TR_PAPR_32K,
    }
}

const SUPPORTED: [[bool; 8]; 6] = [
    [true, true, true, true, true, false, true, false],
    [true, true, true, true, true, false, true, true],
    [true, true, true, true, true, false, true, false],
    [true, true, true, true, true, false, false, false],
    [true, true, true, true, true, true, true, true],
    [false, true, false, true, false, true, true, true],
];
const HAS_FC: [[bool; 8]; 6] = [
    [true, true, true, true, true, false, true, false],
    [true, true, true, true, true, false, true, false],
    [true, true, true, true, true, false, true, false],
    [true, true, true, true, true, false, false, false],
    [true, true, true, true, true, true, true, false],
    [false, true, false, true, false, true, false, false],
];

/// What decides the pilot layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PilotConfig {
    /// S2 field 1 (0..5).
    pub fft: u8,
    pub ext: bool,
    /// 0..7 = PP1..PP8.
    pub pp: u8,
    /// Tone reservation in data and frame-closing symbols.
    pub tr: bool,
    pub gi: u8,
}

/// The cell types and pilot values of one pilot configuration.
pub struct PilotMap {
    pub cfg: PilotConfig,
    pub n: usize,
    pub k: usize,
    pub k_ext: usize,
    k_off: usize,
    pub dx: usize,
    pub dy: usize,
    pub n_p2: usize,
    pub has_fc: bool,
    pub c_p2: usize,
    pub c_data: usize,
    pub n_fc: usize,
    sp: f32,
    cp: f32,
    p2: f32,
    prbs: Vec<u8>,
    p2_types: Vec<u8>,
    fc_types: Vec<u8>,
    cont_mask: Vec<bool>,
}

impl PilotMap {
    pub fn new(c: PilotConfig) -> Option<PilotMap> {
        let m = fft_mode(c.fft)?;
        if c.fft > 5
            || c.pp > 7
            || (c.ext && m.k_ext == 0)
            || !SUPPORTED[c.fft as usize][c.pp as usize]
        {
            return None;
        }
        let e = PILOT_ENTRIES
            .iter()
            .find(|e| e.fft == c.fft && e.ext == c.ext as u8 && e.pp == c.pp)?;
        let n = m.n;
        let k = if c.ext { m.k_ext } else { m.k_normal };
        let big = match n {
            8192 => 48,
            16384 => 144,
            32768 => 288,
            _ => 0,
        };
        let k_ext = if c.ext { big } else { 0 };
        let k_off = if c.ext { 0 } else { big };
        let mut cont_mask = vec![false; k];
        for &i in e.cont {
            if let Some(v) = cont_mask.get_mut(i as usize) {
                *v = true;
            }
        }
        let mut prbs = vec![0u8; 27841 + 288];
        let mut sr = 0x7ffu32;
        for v in prbs.iter_mut() {
            let b = (sr ^ (sr >> 2)) & 1;
            *v = (sr & 1) as u8;
            sr >>= 1;
            if b != 0 {
                sr |= 0x400;
            }
        }
        let mut p2_types = vec![CELL_DATA; k];
        let step = if c.fft == 5 { 6 } else { 3 };
        for i in (0..k).step_by(step) {
            p2_types[i] = CELL_P2_PILOT;
        }
        if c.ext {
            for i in 0..k_ext {
                p2_types[i] = CELL_P2_PILOT;
                p2_types[i + k - k_ext] = CELL_P2_PILOT;
            }
        }
        for &v in p2_papr(c.fft) {
            if let Some(t) = p2_types.get_mut(v as usize + k_ext) {
                *t = CELL_P2_PAPR;
            }
        }
        let c_p2 = p2_types.iter().filter(|&&v| v == CELL_DATA).count();
        let gi = c.gi;
        let mut has_fc = HAS_FC[c.fft as usize][c.pp as usize];
        if (gi == 4 && c.pp == 6) || (gi == 0 && c.pp == 3) || ((gi == 1 || gi == 6) && c.pp == 1) {
            has_fc = false;
        }
        let dx = e.dx as usize;
        let mut fc_types = vec![CELL_DATA; k];
        for i in (0..k).step_by(dx) {
            fc_types[i] = CELL_SCATTERED;
        }
        if (c.fft == 3 && (c.pp == 3 || c.pp == 4)) || (c.fft == 0 && c.pp == 6) {
            fc_types[k - 2] = CELL_SCATTERED;
        }
        fc_types[0] = CELL_SCATTERED;
        fc_types[k - 1] = CELL_SCATTERED;
        if c.tr {
            for &v in p2_papr(c.fft) {
                if let Some(t) = fc_types.get_mut(v as usize + k_ext) {
                    *t = CELL_TR_PAPR;
                }
            }
        }
        let n_fc = fc_types.iter().filter(|&&v| v == CELL_DATA).count();
        let mut pm = PilotMap {
            cfg: c,
            n,
            k,
            k_ext,
            k_off,
            dx,
            dy: e.dy as usize,
            n_p2: m.n_p2,
            has_fc,
            c_p2,
            c_data: 0,
            n_fc,
            sp: e.sp,
            cp: e.cp,
            p2: e.p2,
            prbs,
            p2_types,
            fc_types,
            cont_mask,
        };
        let mut t = Vec::new();
        pm.symbol_types(pm.n_p2, pm.n_p2 + 2, &mut t);
        pm.c_data = t.iter().filter(|&&v| v == CELL_DATA).count();
        Some(pm)
    }

    pub fn is_fc(&self, l: usize, num_syms: usize) -> bool {
        self.has_fc && l + 1 == num_syms
    }

    /// Data cells of symbol `l` of a frame with `num_syms` symbols after P1.
    pub fn cells_of(&self, l: usize, num_syms: usize) -> usize {
        if l < self.n_p2 {
            self.c_p2
        } else if self.is_fc(l, num_syms) {
            self.n_fc
        } else {
            self.c_data
        }
    }

    /// Cell type of every carrier of symbol `l`.
    pub fn symbol_types(&self, l: usize, num_syms: usize, t: &mut Vec<u8>) {
        t.clear();
        if l < self.n_p2 {
            t.extend_from_slice(&self.p2_types);
            return;
        }
        if self.is_fc(l, num_syms) {
            t.extend_from_slice(&self.fc_types);
            return;
        }
        let k = self.k;
        t.extend(
            self.cont_mask
                .iter()
                .map(|&c| if c { CELL_CONTINUAL } else { CELL_DATA }),
        );
        let dxy = self.dx * self.dy;
        let want = self.dx * (l % self.dy);
        // (i - k_ext) mod dxy == want
        let first = (want + self.k_ext) % dxy;
        for i in (first..k).step_by(dxy) {
            t[i] = CELL_SCATTERED;
        }
        t[0] = CELL_SCATTERED;
        t[k - 1] = CELL_SCATTERED;
        if self.cfg.tr {
            let shift = if !self.cfg.ext {
                self.dx * (l % self.dy)
            } else {
                self.dx * ((l + self.k_ext / self.dx) % self.dy)
            };
            for &v in tr_papr(self.cfg.fft) {
                if let Some(c) = t.get_mut(v as usize + shift) {
                    *c = CELL_TR_PAPR;
                }
            }
        }
    }

    /// The pilot value (real) at carrier `k` of symbol `l`.
    pub fn pilot(&self, l: usize, k: usize, ty: u8) -> f32 {
        let pn = (PILOT_PN[(l >> 3) % PILOT_PN.len()] >> (7 - (l & 7))) & 1;
        let bit = self.prbs[(k + self.k_off).min(self.prbs.len() - 1)] ^ pn;
        let amp = match ty {
            CELL_P2_PILOT => self.p2,
            CELL_CONTINUAL => self.cp,
            _ => self.sp,
        };
        if bit != 0 { -amp } else { amp }
    }
}

const BP1E: [u8; 9] = [8, 7, 6, 5, 0, 1, 2, 3, 4];
const BP1O: [u8; 9] = [6, 8, 7, 4, 1, 0, 5, 2, 3];
const BP2E: [u8; 10] = [4, 3, 9, 6, 2, 8, 1, 5, 7, 0];
const BP2O: [u8; 10] = [6, 9, 4, 8, 5, 1, 0, 7, 2, 3];
const BP4E: [u8; 11] = [6, 3, 0, 9, 4, 2, 1, 8, 5, 10, 7];
const BP4O: [u8; 11] = [5, 9, 1, 4, 3, 0, 8, 10, 7, 2, 6];
const BP8E: [u8; 12] = [7, 1, 4, 2, 9, 6, 8, 10, 0, 3, 11, 5];
const BP8O: [u8; 12] = [11, 4, 9, 3, 1, 2, 5, 0, 6, 7, 10, 8];
const BP16E: [u8; 13] = [9, 7, 6, 10, 12, 5, 1, 11, 0, 2, 3, 4, 8];
const BP16O: [u8; 13] = [6, 8, 10, 12, 2, 0, 4, 1, 11, 3, 5, 9, 7];
const BP32: [u8; 14] = [7, 13, 3, 4, 9, 2, 12, 11, 1, 8, 10, 0, 5, 6];

fn freq_seq_compute(fft: u8, n_cells: usize, odd: bool) -> Vec<u32> {
    let (degree, logic, pe, po): (usize, &[u8], &[u8], &[u8]) = match fft {
        3 => (9, &[0, 4], &BP1E, &BP1O),
        0 => (10, &[0, 3], &BP2E, &BP2O),
        2 => (11, &[0, 2], &BP4E, &BP4O),
        1 => (12, &[0, 1, 4, 6], &BP8E, &BP8O),
        4 => (13, &[0, 1, 4, 5, 9, 11], &BP16E, &BP16O),
        5 => (14, &[0, 1, 2, 12], &BP32, &BP32),
        _ => return Vec::new(),
    };
    let max_states = 1usize << (degree + 1);
    let mask = (1u32 << degree) - 1;
    let mut he = Vec::with_capacity(n_cells);
    let mut ho = Vec::with_capacity(n_cells);
    let mut lfsr = 0u32;
    for i in 0..max_states {
        if i < 2 {
            lfsr = 0;
        } else if i == 2 {
            lfsr = 1;
        } else {
            let mut r = 0;
            for &l in logic {
                r ^= (lfsr >> l) & 1;
            }
            lfsr &= mask;
            lfsr >>= 1;
            lfsr |= r << (degree - 1);
        }
        let mut ev = 0usize;
        let mut od = 0usize;
        for nb in 0..degree {
            ev |= (((lfsr >> nb) & 1) as usize) << pe[nb];
            od |= (((lfsr >> nb) & 1) as usize) << po[nb];
        }
        ev += (i % 2) * (max_states / 2);
        od += (i % 2) * (max_states / 2);
        if ev < n_cells {
            he.push(ev as u32);
        }
        if od < n_cells {
            ho.push(od as u32);
        }
    }
    if fft == 5 {
        let mut inv = vec![0u32; n_cells];
        for (j, &h) in ho.iter().enumerate() {
            if let Some(v) = inv.get_mut(h as usize) {
                *v = j as u32;
            }
        }
        he = inv;
    }
    if odd { ho } else { he }
}

/// The frequency interleaver of a symbol with `n_cells` data cells: interleaved cell j carries logical cell H[j]
/// (cached per FFT size, cell count and parity).
pub fn freq_seq(fft: u8, n_cells: usize, odd: bool) -> Arc<Vec<u32>> {
    static CACHE: OnceLock<Mutex<HashMap<(u8, usize, bool), Arc<Vec<u32>>>>> = OnceLock::new();
    let c = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    let key = (fft, n_cells, odd);
    if let Ok(g) = c.lock()
        && let Some(v) = g.get(&key)
    {
        return v.clone();
    }
    let mut v = freq_seq_compute(fft, n_cells, odd);
    // a sequence that does not cover the cells (an impossible cell count) is padded to stay in range
    if v.len() < n_cells {
        v.extend(v.len() as u32..n_cells as u32);
    }
    let a = Arc::new(v);
    if let Ok(mut g) = c.lock() {
        if g.len() > 64 {
            g.clear();
        }
        g.insert(key, a.clone());
    }
    a
}
