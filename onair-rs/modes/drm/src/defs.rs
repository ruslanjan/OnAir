// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What ETSI ES 201 980 (V4.3.1) fixes: the OFDM parameters, the position and phase of every pilot, FAC and SDC cell, the cell counts of the
//! channels and the code rate tables. Shared by the receiver and the test signal generator. Robustness modes A to D are DRM30 (below 30 MHz),
//! mode E is DRM+ (VHF).

use crate::tables::*;
use num_complex::Complex32;
use std::sync::{Arc, OnceLock};

pub const MODE_A: usize = 0;
pub const MODE_B: usize = 1;
pub const MODE_C: usize = 2;
pub const MODE_D: usize = 3;
pub const MODE_E: usize = 4;

/// The parameters of a robustness mode (Tables 2, 47, 58, 60, clause 8.5.3.1, clause 7.6).
#[derive(Clone, Copy, Debug)]
pub struct ModeParams {
    pub name: char,
    /// Tu and Tg in units of T = 83 1/3 us (the sample period at 12 kHz).
    pub tu12: usize,
    pub tg12: usize,
    /// OFDM symbols per transmission frame.
    pub ns: usize,
    /// Transmission frames per super frame (3, mode E 4).
    pub frames: usize,
    /// Gain reference pattern: carriers k0 + x n + x y p in the symbols with s mod y = n.
    pub gx: i32,
    pub gy: i32,
    pub gk0: i32,
    /// Symbols at the start of the super frame that carry the SDC.
    pub sdc_symbols: usize,
    /// Depth of the long time interleaver in multiplex frames.
    pub depth: usize,
}

impl ModeParams {
    pub fn spacing_hz(&self) -> f64 {
        12000.0 / self.tu12 as f64
    }
    pub fn symbol_secs(&self) -> f64 {
        (self.tu12 + self.tg12) as f64 / 12000.0
    }
    pub fn frame_secs(&self) -> f64 {
        self.ns as f64 * self.symbol_secs()
    }
}

const MODES: [ModeParams; 5] = [
    ModeParams {
        name: 'A',
        tu12: 288,
        tg12: 32,
        ns: 15,
        frames: 3,
        gx: 4,
        gy: 5,
        gk0: 2,
        sdc_symbols: 2,
        depth: 5,
    },
    ModeParams {
        name: 'B',
        tu12: 256,
        tg12: 64,
        ns: 15,
        frames: 3,
        gx: 2,
        gy: 3,
        gk0: 1,
        sdc_symbols: 2,
        depth: 5,
    },
    ModeParams {
        name: 'C',
        tu12: 176,
        tg12: 64,
        ns: 20,
        frames: 3,
        gx: 2,
        gy: 2,
        gk0: 1,
        sdc_symbols: 3,
        depth: 5,
    },
    ModeParams {
        name: 'D',
        tu12: 112,
        tg12: 88,
        ns: 24,
        frames: 3,
        gx: 1,
        gy: 3,
        gk0: 1,
        sdc_symbols: 3,
        depth: 5,
    },
    ModeParams {
        name: 'E',
        tu12: 27,
        tg12: 3,
        ns: 40,
        frames: 4,
        gx: 4,
        gy: 4,
        gk0: 2,
        sdc_symbols: 5,
        depth: 6,
    },
];

pub fn mode_params(mode: usize) -> &'static ModeParams {
    &MODES[mode.min(4)]
}

/// Table 49: carrier range per spectrum occupancy 0..5; (0, 0) where the mode does not have it.
const RANGE: [[[i32; 2]; 6]; 5] = [
    [
        [2, 102],
        [2, 114],
        [-102, 102],
        [-114, 114],
        [-98, 314],
        [-110, 350],
    ],
    [
        [1, 91],
        [1, 103],
        [-91, 91],
        [-103, 103],
        [-87, 279],
        [-99, 311],
    ],
    [[0, 0], [0, 0], [0, 0], [-69, 69], [0, 0], [-67, 213]],
    [[0, 0], [0, 0], [0, 0], [-44, 44], [0, 0], [-43, 135]],
    [[-106, 106], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0]],
];

/// Table 59: carriers with a further power boost (amplitude 2 instead of sqrt 2).
const BOOST: [[[i32; 4]; 6]; 5] = [
    [
        [2, 6, 98, 102],
        [2, 6, 110, 114],
        [-102, -98, 98, 102],
        [-114, -110, 110, 114],
        [-98, -94, 310, 314],
        [-110, -106, 346, 350],
    ],
    [
        [1, 3, 89, 91],
        [1, 3, 101, 103],
        [-91, -89, 89, 91],
        [-103, -101, 101, 103],
        [-87, -85, 277, 279],
        [-99, -97, 309, 311],
    ],
    [
        [0, 0, 0, 0],
        [0, 0, 0, 0],
        [0, 0, 0, 0],
        [-69, -67, 67, 69],
        [0, 0, 0, 0],
        [-67, -65, 211, 213],
    ],
    [
        [0, 0, 0, 0],
        [0, 0, 0, 0],
        [0, 0, 0, 0],
        [-44, -43, 43, 44],
        [0, 0, 0, 0],
        [-43, -42, 134, 135],
    ],
    [
        [-106, -102, 102, 106],
        [0, 0, 0, 0],
        [0, 0, 0, 0],
        [0, 0, 0, 0],
        [0, 0, 0, 0],
        [0, 0, 0, 0],
    ],
];

const OCC_KHZ: [[f64; 6]; 2] = [
    [4.5, 5.0, 9.0, 10.0, 18.0, 20.0],
    [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
];

/// Part of the band that every spectrum occupancy of the mode shares and where no gain reference is boosted.
pub const SAFE: [[i32; 2]; 5] = [[8, 96], [5, 87], [-63, 63], [-40, 40], [-100, 100]];
/// Widest carrier range of the mode (union over the occupancies).
pub const WIDE: [[i32; 2]; 5] = [
    [-114, 350],
    [-103, 311],
    [-69, 213],
    [-44, 135],
    [-106, 106],
];

pub fn pos_mod(a: i32, m: i32) -> i32 {
    a.rem_euclid(m)
}

pub fn occupancy_valid(mode: usize, occ: i32) -> bool {
    mode <= 4 && (0..=5).contains(&occ) && RANGE[mode][occ as usize] != [0, 0]
}

pub fn carrier_range(mode: usize, occ: i32) -> (i32, i32) {
    let r = RANGE[mode.min(4)][occ.clamp(0, 5) as usize];
    (r[0], r[1])
}

pub fn occupancy_khz(mode: usize, occ: i32) -> f64 {
    OCC_KHZ[(mode == MODE_E) as usize][occ.clamp(0, 5) as usize]
}

/// Table 50: carriers around DC that are never used.
pub fn carrier_unused(mode: usize, k: i32) -> bool {
    match mode {
        MODE_A => (-1..=1).contains(&k),
        MODE_B | MODE_C | MODE_D => k == 0,
        _ => false,
    }
}

pub fn phasor(phase1024: i32, amp: f64) -> Complex32 {
    let a = 2.0 * std::f64::consts::PI * pos_mod(phase1024, 1024) as f64 / 1024.0;
    Complex32::new((amp * a.cos()) as f32, (amp * a.sin()) as f32)
}

fn is_boosted(mode: usize, occ: i32, k: i32) -> bool {
    (0..=5).contains(&occ) && BOOST[mode][occ as usize].contains(&k)
}

fn is_gain_pos(mp: &ModeParams, s: i32, k: i32) -> bool {
    let n = s % mp.gy;
    pos_mod(k - mp.gk0 - n * mp.gx, mp.gx * mp.gy) == 0
}

fn gain_phase(mode: usize, mp: &ModeParams, s: i32, k: i32) -> i32 {
    // clause 8.4.4.3.1
    let n = s % mp.gy;
    let m = s / mp.gy;
    let p = (k - mp.gk0 - n * mp.gx) / (mp.gx * mp.gy);
    let (nu, mu) = (n as usize, m as usize);
    let (w, z, q) = match mode {
        MODE_A => (GAIN_W_A[nu][mu], GAIN_Z_A[nu][mu], GAIN_Q_A),
        MODE_B => (GAIN_W_B[nu][mu], GAIN_Z_B[nu][mu], GAIN_Q_B),
        MODE_C => (GAIN_W_C[nu][mu], GAIN_Z_C[nu][mu], GAIN_Q_C),
        MODE_D => (GAIN_W_D[nu][mu], GAIN_Z_D[nu][mu], GAIN_Q_D),
        _ => {
            let (r, z, qm) = (GAIN_R_E[nu][mu], GAIN_Z_E[nu][mu], GAIN_Q_E[nu][mu]);
            return pos_mod(p * p * r + p * z + qm, 1024);
        }
    };
    pos_mod(4 * z + p * w + p * p * (1 + s) * q, 1024)
}

pub fn time_refs(mode: usize) -> &'static [[i32; 2]] {
    [TIME_REF_A, TIME_REF_B, TIME_REF_C, TIME_REF_D, TIME_REF_E][mode.min(4)]
}

pub fn freq_refs(mode: usize) -> &'static [[i32; 2]] {
    [FREQ_REF_A, FREQ_REF_B, FREQ_REF_C, FREQ_REF_D, &[]][mode.min(4)]
}

pub fn fac_cells(mode: usize) -> &'static [[i32; 2]] {
    [FAC_A, FAC_B, FAC_C, FAC_D, FAC_E][mode.min(4)]
}

fn lookup(t: &[[i32; 2]], key: i32) -> Option<i32> {
    t.iter().find(|e| e[0] == key).map(|e| e[1])
}

/// Kind of a cell.
pub const CELL_NONE: u8 = 0;
pub const CELL_FREQ: u8 = 1;
pub const CELL_TIME: u8 = 2;
pub const CELL_GAIN: u8 = 3;
pub const CELL_AFS: u8 = 4;
pub const CELL_FAC: u8 = 5;
pub const CELL_SDC: u8 = 6;
pub const CELL_MSC: u8 = 7;

/// Reference cell of the transmission frame: carrier k in symbol s (0 .. ns-1) of any frame, with its kind. `occ` < 0: no boosted carriers.
pub fn pilot_ref(mode: usize, occ: i32, s: i32, k: i32) -> Option<(Complex32, u8)> {
    let mode = mode.min(4);
    let mp = mode_params(mode);
    let mut amp = std::f64::consts::SQRT_2;
    let (ph, kind) = if let Some(ph) = (mode != MODE_E)
        .then(|| lookup(freq_refs(mode), k))
        .flatten()
    {
        // clause 8.4.2.2: the tones stay continuous from symbol to symbol
        let ph = if mode == MODE_D && (k == 7 || k == 21) && s & 1 == 1 {
            ph + 512
        } else {
            ph
        };
        (ph, CELL_FREQ)
    } else if let Some(ph) = (s == 0).then(|| lookup(time_refs(mode), k)).flatten() {
        (ph, CELL_TIME)
    } else if is_gain_pos(mp, s, k) {
        if is_boosted(mode, occ, k) {
            amp = 2.0;
        }
        (gain_phase(mode, mp, s, k), CELL_GAIN)
    } else {
        return None;
    };
    Some((phasor(ph, amp), kind))
}

/// One pilot: carrier, kind, reference value (amplitude included).
#[derive(Clone, Copy, Debug)]
pub struct Pilot {
    pub k: i32,
    pub kind: u8,
    pub r: Complex32,
}

/// The cell structure of one transmission super frame. Symbols are numbered from the start of the super frame; cells of the FAC, SDC and MSC
/// are listed in the order the data uses them (by symbol, then carrier).
#[derive(Debug)]
pub struct Layout {
    pub mode: usize,
    pub occ: i32,
    pub kmin: i32,
    pub kmax: i32,
    pub ns: usize,
    pub frames: usize,
    pub n_fac: usize,
    pub n_sdc: usize,
    pub n_sfa: usize,
    pub n_mux: usize,
    pub cell: Vec<u8>,
    pub pilots: Vec<Vec<Pilot>>,
    /// (symbol of the transmission frame, carrier)
    pub fac_cells: Vec<(usize, i32)>,
    /// (symbol of the super frame, carrier)
    pub sdc_cells: Vec<(usize, i32)>,
    pub msc_cells: Vec<(usize, i32)>,
}

impl Layout {
    pub fn width(&self) -> usize {
        (self.kmax - self.kmin + 1) as usize
    }
    pub fn symbols(&self) -> usize {
        self.ns * self.frames
    }
}

fn build(mode: usize, occ: i32) -> Layout {
    let mp = mode_params(mode);
    let (kmin, kmax) = carrier_range(mode, occ);
    let w = (kmax - kmin + 1) as usize;
    let nsym = mp.ns * mp.frames;
    let mut cell = vec![CELL_NONE; nsym * w];
    let mut pilots = vec![Vec::new(); nsym];
    for gs in 0..nsym {
        let s = gs % mp.ns;
        let frame = gs / mp.ns;
        for k in kmin..=kmax {
            if carrier_unused(mode, k) {
                continue;
            }
            let at = gs * w + (k - kmin) as usize;
            if let Some((r, kd)) = pilot_ref(mode, occ, s as i32, k) {
                cell[at] = kd;
                pilots[gs].push(Pilot { k, kind: kd, r });
            } else if mode == MODE_E && ((frame == 0 && s == 4) || (frame == 3 && s == 39)) {
                // clause 8.4.5: AFS reference cells (power gain 1)
                if let Some(e) = AFS_REFS.iter().find(|e| e[0] == k) {
                    let ph = if frame == 0 { e[1] } else { e[2] };
                    cell[at] = CELL_AFS;
                    pilots[gs].push(Pilot {
                        k,
                        kind: CELL_AFS,
                        r: phasor(ph, 1.0),
                    });
                }
            }
        }
    }
    let fac_cells: Vec<(usize, i32)> = fac_cells(mode)
        .iter()
        .map(|c| (c[0] as usize, c[1]))
        .collect();
    for f in 0..mp.frames {
        for &(s, k) in &fac_cells {
            let at = (f * mp.ns + s) * w + (k - kmin) as usize;
            if cell[at] == CELL_NONE {
                cell[at] = CELL_FAC;
            }
        }
    }
    let (mut sdc_cells, mut msc_cells) = (Vec::new(), Vec::new());
    for gs in 0..nsym {
        for k in kmin..=kmax {
            if carrier_unused(mode, k) {
                continue;
            }
            let at = gs * w + (k - kmin) as usize;
            if cell[at] != CELL_NONE {
                continue;
            }
            if gs < mp.sdc_symbols {
                cell[at] = CELL_SDC;
                sdc_cells.push((gs, k));
            } else {
                cell[at] = CELL_MSC;
                msc_cells.push((gs, k));
            }
        }
    }
    Layout {
        mode,
        occ,
        kmin,
        kmax,
        ns: mp.ns,
        frames: mp.frames,
        n_fac: fac_cells.len(),
        n_sdc: sdc_cells.len(),
        n_sfa: msc_cells.len(),
        n_mux: msc_cells.len() / mp.frames,
        cell,
        pilots,
        fac_cells,
        sdc_cells,
        msc_cells,
    }
}

/// The layout of a mode and occupancy (cached); `None` for an occupancy the mode does not have.
pub fn layout(mode: usize, occ: i32) -> Option<Arc<Layout>> {
    static CACHE: [OnceLock<Arc<Layout>>; 30] = [const { OnceLock::new() }; 30];
    if !occupancy_valid(mode, occ) {
        return None;
    }
    Some(
        CACHE[mode * 6 + occ as usize]
            .get_or_init(|| Arc::new(build(mode, occ)))
            .clone(),
    )
}

// ---- channel coding parameters (clause 7)

/// A code rate rx / ry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rate {
    pub rx: i32,
    pub ry: i32,
}

struct RateSet {
    n: usize,
    r: [Rate; 3],
    lcm: i32,
}

const fn rs(n: usize, r: [(i32, i32); 3], lcm: i32) -> RateSet {
    RateSet {
        n,
        r: [
            Rate {
                rx: r[0].0,
                ry: r[0].1,
            },
            Rate {
                rx: r[1].0,
                ry: r[1].1,
            },
            Rate {
                rx: r[2].0,
                ry: r[2].1,
            },
        ],
        lcm,
    }
}

// Table 29 (mode E 4-QAM), Table 30 (A..D 16-QAM), Table 31 (mode E 16-QAM), Table 32 (A..D 64-QAM)
const QAM4E: [RateSet; 4] = [
    rs(1, [(1, 4), (0, 1), (0, 1)], 4),
    rs(1, [(1, 3), (0, 1), (0, 1)], 3),
    rs(1, [(2, 5), (0, 1), (0, 1)], 5),
    rs(1, [(1, 2), (0, 1), (0, 1)], 2),
];
const QAM16: [RateSet; 2] = [
    rs(2, [(1, 3), (2, 3), (0, 1)], 3),
    rs(2, [(1, 2), (3, 4), (0, 1)], 4),
];
const QAM16E: [RateSet; 4] = [
    rs(2, [(1, 6), (1, 2), (0, 1)], 6),
    rs(2, [(1, 4), (4, 7), (0, 1)], 28),
    rs(2, [(1, 3), (2, 3), (0, 1)], 3),
    rs(2, [(1, 2), (3, 4), (0, 1)], 4),
];
const QAM64: [RateSet; 4] = [
    rs(3, [(1, 4), (1, 2), (3, 4)], 4),
    rs(3, [(1, 3), (2, 3), (4, 5)], 15),
    rs(3, [(1, 2), (3, 4), (7, 8)], 8),
    rs(3, [(2, 3), (4, 5), (8, 9)], 45),
];

fn rate_set(mode: usize, qam_bits: i32, pl: i32) -> Option<&'static RateSet> {
    if !(0..4).contains(&pl) {
        return None;
    }
    let pl = pl as usize;
    if mode == MODE_E {
        return match qam_bits {
            2 => Some(&QAM4E[pl]),
            4 => Some(&QAM16E[pl]),
            _ => None,
        };
    }
    match qam_bits {
        4 if pl < 2 => Some(&QAM16[pl]),
        6 => Some(&QAM64[pl]),
        _ => None,
    }
}

/// Code rate of a level (qam bits 2, 4 or 6 per cell; level 0 .. bits/2 - 1).
pub fn msc_rate(mode: usize, qam_bits: i32, pl: i32, level: usize) -> Rate {
    match rate_set(mode, qam_bits, pl) {
        Some(r) if level < r.n => r.r[level],
        _ => Rate { rx: 1, ry: 2 },
    }
}

/// RYlcm of Tables 30 to 32.
pub fn msc_ry_lcm(mode: usize, qam_bits: i32, pl: i32) -> i32 {
    rate_set(mode, qam_bits, pl).map(|r| r.lcm).unwrap_or(0)
}

/// Number of protection levels the tables define.
pub fn msc_prot_levels(mode: usize, qam_bits: i32) -> i32 {
    if mode == MODE_E {
        return if qam_bits == 2 || qam_bits == 4 { 4 } else { 0 };
    }
    match qam_bits {
        4 => 2,
        6 => 4,
        _ => 0,
    }
}

/// The SDC data field length in bytes for an SDC mode (Tables 21, 25, 36 to 38), 0 when undefined.
pub fn sdc_data_bytes(mode: usize, occ: i32, sdc_mode: i32) -> usize {
    let Some(l) = layout(mode, occ) else { return 0 };
    let n = l.n_sdc as i32;
    let bits = if mode == MODE_E {
        let ry = if sdc_mode == 0 { 2 } else { 4 };
        (2 * n - 12) / ry
    } else if sdc_mode == 0 {
        let m = (2 * n - 12) / 3;
        m + 2 * m
    } else {
        (2 * n - 12) / 2
    };
    ((bits - 4 - 16) / 8).max(0) as usize
}
