// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LTE downlink broadcast physical layer (3GPP TS 36.211 / 36.212 / 36.213), written from the specifications:
//! the resource grid and OFDM, PSS / SSS, the cell-specific reference signals, transmit diversity, the control region
//! (PCFICH, PHICH, PDCCH quadruplets), DCI format 1A for SI-RNTI, the transport block sizes and the PDSCH mapping.
//! Only what a cell broadcasts to everyone is handled.

use crate::dsp::fft_plan;
use crate::fec::{SUBBLOCK_PERM_CONV, gold};
use rusty_air_sdr_core::Complex32;
use std::f32::consts::FRAC_1_SQRT_2;
use std::f64::consts::PI;

pub const MAX_RB: usize = 110;
pub const SI_RNTI: u32 = 0xFFFF;
const ZERO: Complex32 = Complex32::new(0.0, 0.0);

/// One LTE cell's set-up (FDD, normal cyclic prefix).
#[derive(Clone, Copy, Debug)]
pub struct CellCfg {
    pub pci: usize,
    pub n_rb: usize,
    pub ports: usize,
    pub phich_dur: usize,
    pub phich_res: usize,
}

pub fn nfft_for(n_rb: usize) -> usize {
    match n_rb {
        0..=6 => 128,
        7..=15 => 256,
        16..=25 => 512,
        26..=50 => 1024,
        _ => 2048,
    }
}

pub fn cp_len(lsf: usize, nfft: usize) -> usize {
    if lsf.is_multiple_of(7) {
        160 * nfft / 2048
    } else {
        144 * nfft / 2048
    }
}

/// First sample (of the cyclic prefix) of symbol `lsf` of a subframe.
pub fn sym_start(lsf: usize, nfft: usize) -> usize {
    (lsf / 7) * (15 * nfft / 2) + (0..lsf % 7).map(|i| cp_len(i, nfft) + nfft).sum::<usize>()
}

/// FFT bin of subcarrier k (0 .. 12 nRb - 1).
pub fn bin(k: usize, n_rb: usize, nfft: usize) -> usize {
    let half = 6 * n_rb;
    if k < half {
        nfft - half + k
    } else {
        k - half + 1
    }
}

pub fn bw_index_to_rb(i: usize) -> usize {
    [6, 15, 25, 50, 75, 100].get(i).copied().unwrap_or(0)
}

pub fn rb_to_bw_index(n: usize) -> usize {
    [6, 15, 25, 50, 75, 100]
        .iter()
        .position(|&r| r == n)
        .unwrap_or(0)
}

pub fn pss(nid2: usize) -> [Complex32; 62] {
    let u = [25.0, 29.0, 34.0][nid2 % 3];
    let mut d = [ZERO; 62];
    for (n, v) in d.iter_mut().enumerate() {
        let nf = n as f64;
        let a = if n < 31 {
            -PI * u * nf * (nf + 1.0) / 63.0
        } else {
            -PI * u * (nf + 1.0) * (nf + 2.0) / 63.0
        };
        *v = Complex32::new(a.cos() as f32, a.sin() as f32);
    }
    d
}

fn mseq(taps: &[usize]) -> [i32; 31] {
    let mut x = [0i32; 36];
    x[4] = 1;
    for i in 0..26 {
        x[i + 5] = taps.iter().fold(0, |v, &t| v ^ x[i + t]);
    }
    let mut o = [0i32; 31];
    for i in 0..31 {
        o[i] = 1 - 2 * x[i];
    }
    o
}

/// SSS of subframe 0 or 5.
pub fn sss(nid1: usize, nid2: usize, sf: usize) -> [f32; 62] {
    let s = mseq(&[2, 0]);
    let c = mseq(&[3, 0]);
    let z = mseq(&[4, 2, 1, 0]);
    let qp = nid1 / 30;
    let q = (nid1 + qp * (qp + 1) / 2) / 30;
    let mp = nid1 + q * (q + 1) / 2;
    let m0 = mp % 31;
    let m1 = (m0 + mp / 31 + 1) % 31;
    let mut d = [0f32; 62];
    for n in 0..31 {
        let (s0, s1) = (s[(n + m0) % 31], s[(n + m1) % 31]);
        let (c0, c1) = (c[(n + nid2) % 31], c[(n + nid2 + 3) % 31]);
        let (z0, z1) = (z[(n + m0 % 8) % 31], z[(n + m1 % 8) % 31]);
        if sf == 0 {
            d[2 * n] = (s0 * c0) as f32;
            d[2 * n + 1] = (s1 * c1 * z0) as f32;
        } else {
            d[2 * n] = (s1 * c0) as f32;
            d[2 * n + 1] = (s0 * c1 * z1) as f32;
        }
    }
    d
}

/// The cell-specific reference signal r(m'), m' = 0 .. 2 * 110 - 1, for slot ns and symbol l of the slot.
pub fn crs_seq(pci: usize, ns: usize, l: usize) -> Vec<Complex32> {
    let cinit =
        (1024 * (7 * (ns as u32 + 1) + l as u32 + 1) * (2 * pci as u32 + 1)) + 2 * pci as u32 + 1;
    let c = gold(cinit, 4 * MAX_RB);
    (0..2 * MAX_RB)
        .map(|m| {
            Complex32::new(
                FRAC_1_SQRT_2 * (1.0 - 2.0 * c[2 * m] as f32),
                FRAC_1_SQRT_2 * (1.0 - 2.0 * c[2 * m + 1] as f32),
            )
        })
        .collect()
}

/// Does symbol `lsf` carry reference signals of port p, and at which subcarrier offset (k mod 6)?
pub fn crs_shift(pci: usize, lsf: usize, p: usize) -> Option<usize> {
    let (l, ns_odd) = (lsf % 7, (lsf / 7) % 2);
    let v = if p <= 1 {
        if l != 0 && l != 4 {
            return None;
        }
        if (p == 0) == (l == 0) { 0 } else { 3 }
    } else {
        if l != 1 {
            return None;
        }
        if p == 2 { 3 * ns_odd } else { 3 + 3 * ns_odd }
    };
    Some((v + pci % 6) % 6)
}

pub fn crs_at(pci: usize, lsf: usize, k: usize, p: usize) -> bool {
    crs_shift(pci, lsf, p) == Some(k % 6)
}

pub fn crs_any(pci: usize, lsf: usize, k: usize, ports: usize) -> bool {
    (0..ports).any(|p| crs_at(pci, lsf, k, p))
}

/// One subframe of one antenna port or of the received signal: 14 x 12 nRb.
#[derive(Clone)]
pub struct Grid {
    pub n_sc: usize,
    pub v: Vec<Complex32>,
}

impl Grid {
    pub fn new(n_sc: usize) -> Grid {
        Grid {
            n_sc,
            v: vec![ZERO; 14 * n_sc],
        }
    }
    pub fn at(&self, l: usize, k: usize) -> Complex32 {
        self.v[l * self.n_sc + k]
    }
    pub fn set(&mut self, l: usize, k: usize, x: Complex32) {
        self.v[l * self.n_sc + k] = x;
    }
}

mod ofdm;
pub use ofdm::*;

/// The channel of each port from the reference signals of one subframe, the noise variance and the levels.
pub struct Chan {
    pub h: Vec<Grid>,
    pub noise: f32,
    pub rsrp: f32,
    pub rssi: f32,
}

/// `cell.n_rb` is the grid width; `rb_off` the RB of the grid's first subcarrier within the carrier (for the CRS
/// sequence index; 0 for the whole carrier).
pub fn chan_est(
    y: &Grid,
    pci: usize,
    n_rb_cell: usize,
    sf: usize,
    ports: usize,
    rb_off: usize,
) -> Chan {
    let nsc = y.n_sc;
    let mut out = Chan {
        h: Vec::with_capacity(ports),
        noise: 1e-3,
        rsrp: 0.0,
        rssi: 0.0,
    };
    let (mut resid, mut rsrp, mut rssi) = (0f64, 0f64, 0f64);
    let (mut nres, mut nrs, mut nrssi) = (0usize, 0usize, 0usize);
    for p in 0..ports {
        let mut syms = Vec::new();
        let mut fr: Vec<Vec<Complex32>> = Vec::new();
        for lsf in 0..14 {
            let Some(sh) = crs_shift(pci, lsf, p) else {
                continue;
            };
            let r = crs_seq(pci, 2 * sf + lsf / 7, lsf % 7);
            let (mut pos, mut ls) = (Vec::new(), Vec::new());
            let mut k = sh;
            while k < nsc {
                let m = (k + 12 * rb_off) / 6 + MAX_RB - n_rb_cell;
                if let Some(rv) = r.get(m) {
                    pos.push(k);
                    ls.push(y.at(lsf, k) * rv.conj());
                }
                k += 6;
            }
            let n = ls.len();
            let mut sm = vec![ZERO; n];
            for i in 0..n {
                sm[i] = if n == 1 {
                    ls[0]
                } else if i == 0 {
                    (ls[0] + ls[1]) * 0.5
                } else if i + 1 == n {
                    (ls[i] + ls[i - 1]) * 0.5
                } else {
                    ls[i - 1] * 0.25 + ls[i] * 0.5 + ls[i + 1] * 0.25
                };
                if p == 0 {
                    if i > 0 && i + 1 < n {
                        resid += (ls[i] - sm[i]).norm_sqr() as f64;
                        nres += 1;
                    }
                    rsrp += ls[i].norm_sqr() as f64;
                    nrs += 1;
                }
            }
            if p == 0 {
                rssi += (0..nsc)
                    .map(|k| y.at(lsf, k).norm_sqr() as f64)
                    .sum::<f64>();
                nrssi += 1;
            }
            syms.push(lsf);
            fr.push(interp(&pos, &sm, nsc));
        }
        let mut hg = Grid::new(nsc);
        for k in 0..nsc {
            let col: Vec<Complex32> = fr.iter().map(|f| f[k]).collect();
            for (l, v) in interp(&syms, &col, 14).into_iter().enumerate() {
                hg.set(l, k, v);
            }
        }
        out.h.push(hg);
    }
    out.noise = if nres > 0 {
        (resid / nres as f64 / 0.375) as f32
    } else {
        1e-3
    };
    if nrs > 0 {
        let raw = rsrp / nrs as f64;
        out.rsrp = (raw - out.noise as f64).max(0.05 * raw).max(1e-12) as f32;
    }
    if nrssi > 0 {
        out.rssi = (rssi / nrssi as f64) as f32;
    }
    out
}

mod ctrl;
pub use ctrl::*;

mod dci;
pub use dci::*;

fn sync_or_pbch(n_rb: usize, sf: usize, lsf: usize, k: usize) -> bool {
    if k + 36 < 6 * n_rb || k >= 6 * n_rb + 36 {
        return false;
    }
    (sf == 0 && (7..11).contains(&lsf)) || ((sf == 0 || sf == 5) && (lsf == 5 || lsf == 6))
}

/// PDSCH REs (symbol, subcarrier) in mapping order.
pub fn pdsch_res(
    c: &CellCfg,
    sf: usize,
    cfi: usize,
    prb0: &[usize],
    prb1: &[usize],
) -> Vec<(usize, usize)> {
    let mut v = Vec::new();
    for slot in 0..2 {
        let prb = if slot == 0 { prb0 } else { prb1 };
        for lsf in slot * 7..slot * 7 + 7 {
            if lsf < ctrl_syms(cfi, c.n_rb) {
                continue;
            }
            for &r in prb {
                for k in 12 * r..12 * r + 12 {
                    if k < 12 * c.n_rb
                        && !crs_any(c.pci, lsf, k, c.ports)
                        && !sync_or_pbch(c.n_rb, sf, lsf, k)
                    {
                        v.push((lsf, k));
                    }
                }
            }
        }
    }
    v
}

/// The PBCH REs of subframe 0 in a grid of `n_rb` RBs (the 4 ports' reference signal places reserved).
pub fn pbch_res(pci: usize, n_rb: usize) -> Vec<(usize, usize)> {
    let mut v = Vec::with_capacity(240);
    for l in 7..11 {
        for kk in 0..72 {
            let k = 6 * n_rb - 36 + kk;
            if l <= 8 && k % 3 == (pci % 6) % 3 {
                continue;
            }
            v.push((l, k));
        }
    }
    v
}

pub fn crc_mask(ports: usize) -> u32 {
    match ports {
        1 => 0,
        2 => 0xFFFF,
        _ => 0x5555,
    }
}

#[cfg(test)]
mod tests;
