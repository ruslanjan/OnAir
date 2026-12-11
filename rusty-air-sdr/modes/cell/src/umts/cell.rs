// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UMTS / WCDMA downlink cell search (3GPP TS 25.213): primary and secondary synchronisation channels and the CPICH at
//! 3.84 Mchip/s, from a block at 7.68 Msps. For every cell heard: its primary scrambling code, the code group, level
//! and Ec/Io, the frame timing and the frequency offset; the P-CCPCH is decoded for the operator (MIB), core network
//! (SIB 1) and cell identity (SIB 3). Code tables: TS 25.213 clauses 5.1.2, 5.2.3 and table 4.

use super::bch::{BchInfo, BchParser, bch_decode, bch_encode, make_mib, make_sib3};
use super::ssc::SEQ;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;
use std::sync::LazyLock;

pub const CHIP_RATE: f64 = 3.84e6;
pub const CHIPS_PER_SLOT: usize = 2560;
pub const CHIPS_PER_FRAME: usize = 38400;

const A: [i8; 16] = [1, 1, 1, 1, 1, 1, -1, -1, 1, -1, 1, -1, 1, -1, -1, 1];
const Z: [i8; 16] = [1, 1, 1, -1, 1, 1, -1, -1, 1, -1, 1, -1, -1, -1, -1, -1];
const PSC_SEQ: [i8; 16] = [1, 1, 1, -1, -1, 1, -1, -1, 1, 1, 1, -1, 1, -1, 1, 1];

static PSC: LazyLock<[f32; 256]> = LazyLock::new(|| {
    let mut o = [0f32; 256];
    for i in 0..16 {
        for k in 0..16 {
            o[i * 16 + k] = (PSC_SEQ[i] * A[k]) as f32;
        }
    }
    o
});

static SSC: LazyLock<Vec<[f32; 256]>> = LazyLock::new(|| {
    let b: Vec<i8> = (0..16).map(|i| if i < 8 { A[i] } else { -A[i] }).collect();
    (0..16)
        .map(|k| {
            let m = 16 * k;
            let mut v = [0f32; 256];
            for (i, x) in v.iter_mut().enumerate() {
                let h = if (i & m).count_ones() & 1 != 0 { -1 } else { 1 };
                *x = (h * Z[i >> 4] * b[i & 15]) as f32;
            }
            v
        })
        .collect()
});

struct Gold {
    x: Vec<u8>,
    y: Vec<u8>,
}

static GOLD: LazyLock<Gold> = LazyLock::new(|| {
    let l = 262_143 + 131_072 + 38_400 + 1;
    let mut x = vec![0u8; l];
    let mut y = vec![0u8; l];
    x[0] = 1;
    y[..18].iter_mut().for_each(|v| *v = 1);
    for i in 0..l - 18 {
        x[i + 18] = x[i + 7] ^ x[i];
        y[i + 18] = y[i + 10] ^ y[i + 7] ^ y[i + 5] ^ y[i];
    }
    Gold { x, y }
});

/// The downlink scrambling code n, one frame of chips (+-1 +-j).
pub fn scramble(n: usize) -> Vec<Complex32> {
    let g = &*GOLD;
    const NN: usize = 262_143;
    (0..CHIPS_PER_FRAME)
        .map(|i| {
            let zi = g.x[(i + n) % NN] ^ g.y[i];
            let ii = (i + 131_072) % NN;
            let zq = g.x[(ii + n) % NN] ^ g.y[ii];
            Complex32::new(
                if zi != 0 { -1.0 } else { 1.0 },
                if zq != 0 { -1.0 } else { 1.0 },
            )
        })
        .collect()
}

/// One cell found in a block.
#[derive(Clone, Debug, Default)]
pub struct UmtsCell {
    pub psc: usize,
    pub group: usize,
    pub frame_offset: usize,
    pub cfo_hz: f64,
    pub ec_io_db: f64,
    pub rscp_dbfs: f64,
    pub info: BchInfo,
    pub bch_blocks: usize,
    /// The broadcast channel blocks of this search, in the order they were sent.
    pub blocks: Vec<[u8; super::bch::BCH_INFO]>,
}

mod search;
pub(crate) use search::*;

/// Finds the cells in a block of samples at 7.68 Msps. `max_cfo`: the carrier offset range to search.
pub fn cell_search(x2: &[Complex32], max_cfo: f64, max_cells: usize) -> Vec<UmtsCell> {
    let mut st = Strongest::default();
    let mut found = search_block(x2, max_cfo, max_cells, Some(&mut st));
    // a sample clock a few ppm off moves the chips through the samples within the block: with the clock measured on
    // the P-SCH the block is resampled to the cell's chip clock and searched again; the better search is kept
    if st.ok
        && let Some((pos0, rate)) = clock_of(x2, &st)
    {
        let k0 = 2.0 * (pos0 / 2.0).floor();
        let off = pos0 - k0 - (pos0 - k0).round();
        if (rate - 1.0).abs() > 0.5e-6 || off.abs() > 0.2 {
            let n = x2.len();
            let mut y = Vec::with_capacity(n);
            for k in 0.. {
                let t = pos0 + (k as f64 - k0) * rate;
                if t + 2.0 >= n as f64 {
                    break;
                }
                if t < 1.0 {
                    y.push(Complex32::new(0.0, 0.0));
                    continue;
                }
                y.push(lagrange(x2, t));
            }
            if y.len() % 2 == 1 {
                y.pop();
            }
            let again = search_block(&y, max_cfo, max_cells, None);
            let score = |v: &[UmtsCell]| v.iter().map(|c| 100 + c.bch_blocks).sum::<usize>();
            if score(&again) > score(&found) {
                found = again;
            }
        }
    }
    found
}

/// The carrier offset to try when `cell_search` found nothing: see `wide_offset`.
pub fn carrier_offset(x2: &[Complex32]) -> Option<f64> {
    wide_offset(x2)
}

/// A test cell of the generator.
#[derive(Clone, Debug)]
pub struct TxCell {
    pub code: usize,
    pub cfo_hz: f64,
    pub amp: f32,
    pub chip_offset: usize,
    pub data_power: f32,
    pub mcc: u32,
    pub mnc: u32,
    pub cell_identity: u32,
}

/// SCH + CPICH + P-CCPCH (MIB and SIB 3 alternating) and a dummy code channel of one cell: 4 frames at 7.68 Msps,
/// without frequency offset or noise (the generator adds them).
pub fn generate_loop(c: &TxCell, seed: u64) -> Vec<Complex32> {
    let samples = CHIPS_PER_FRAME * 2 * 4;
    let mut rng = crate::util::Rng::new(seed);
    let (p, s) = (&*PSC, &*SSC);
    let g = c.code / 8;
    let code = scramble(16 * c.code);
    let tb = [
        bch_encode(&make_mib(c.mcc, c.mnc, 2)),
        bch_encode(&make_sib3(c.cell_identity)),
    ];
    let one = Complex32::new(1.0, 1.0);
    let mut chips: Vec<Complex32> = code.iter().map(|&x| x * one * 0.3).collect();
    if c.data_power > 0.0 {
        let a = c.data_power.sqrt();
        for (i, ch) in chips.iter_mut().enumerate() {
            let b = rng.next_u32() & 3;
            let sym = Complex32::new(
                if b & 1 != 0 { 1.0 } else { -1.0 },
                if b & 2 != 0 { 1.0 } else { -1.0 },
            );
            *ch += code[i] * sym * a;
        }
    }
    for sl in 0..15 {
        let cc = SEQ[g][sl] as usize;
        for i in 0..256 {
            chips[sl * CHIPS_PER_SLOT + i] += one * 0.35 * p[i] + one * 0.35 * s[cc][i];
        }
    }
    let frames: Vec<Vec<Complex32>> = (0..4)
        .map(|f| {
            let mut fr = chips.clone();
            let t = &tb[(f / 2) % 2];
            for sl in 0..15 {
                for sy in 0..9 {
                    let o = (f & 1) * 270 + sl * 18 + sy * 2;
                    let sv = Complex32::new(
                        if t[o] != 0 { -1.0 } else { 1.0 },
                        if t[o + 1] != 0 { -1.0 } else { 1.0 },
                    );
                    for i in 0..256 {
                        let ci = sl * CHIPS_PER_SLOT + 256 + sy * 256 + i;
                        fr[ci] += code[ci] * sv * if i < 128 { 0.3 } else { -0.3 };
                    }
                }
            }
            fr
        })
        .collect();
    (0..samples)
        .map(|i| {
            let ch0 = (i / 2 + c.chip_offset) % (4 * CHIPS_PER_FRAME);
            frames[ch0 / CHIPS_PER_FRAME][ch0 % CHIPS_PER_FRAME] * c.amp
        })
        .collect()
}
