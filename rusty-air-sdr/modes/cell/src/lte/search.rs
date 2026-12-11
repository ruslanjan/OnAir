// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LTE cell search over one block of samples: the block is brought down to 1.92 Msps (the central six resource
//! blocks) for the PSS search (three N_ID2, carrier offset hypotheses, correlation energy folded over the 5 ms half
//! frame); each PSS peak is followed through the block (timing per half frame: the sample clock; the carrier offset
//! from the two PSS halves), the SSS names the cell and the frame timing, the PBCH gives the MIB (each 10 ms frame
//! alone, then the frames of one 40 ms period combined), and, when the whole carrier is in the block, PCFICH, the
//! PDCCH common search space on SI-RNTI and the PDSCH (turbo code, CRC24A) give SIB1.

use super::asn::{Sib1, sib1_parse};
use super::phy::{
    CFI_CODE, CellCfg, Chan, DciSi, Grid, SI_RNTI, bin, bw_index_to_rb, chan_est, control,
    crc_mask, dci_parse, dci1a_size, nfft_for, ofdm_demod, pbch_res, pdsch_res, prbs, pss, sss,
    txd_decode,
};
use crate::dsp::{fft_plan, resample_block};
use crate::fec::{
    CRC16, CRC24A, check_crc, conv_rate_recover, gold, turbo_decode, turbo_rate_recover,
    turbo_size_for, viterbi_tb,
};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

const FS_Y: f64 = 1.92e6;
const HALF: f64 = 9600.0;
const NFFT: usize = 4096;
const ZERO: Complex32 = Complex32::new(0.0, 0.0);
/// The useful part of the PSS starts this far into subframe 0 / 5 (1.92 Msps).
const PSS_AT: f64 = 832.0;

#[derive(Clone, Copy, Debug)]
pub struct Mib {
    pub n_rb: usize,
    pub ports: usize,
    pub phich_dur: usize,
    pub phich_res: usize,
    /// SFN of the block's first whole frame.
    pub sfn0: usize,
    pub tail: u32,
}

#[derive(Clone, Debug)]
pub struct CellResult {
    pub pci: usize,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub pss_db: f32,
    pub sss_sig: f32,
    pub mib: Option<Mib>,
    pub sib1: Option<Sib1>,
    pub cfi: usize,
    pub rsrp_db: f32,
    pub rsrq_db: f32,
    pub sinr_db: f32,
    pub dci_seen: usize,
    pub tb_fail: usize,
}

#[derive(Clone, Copy, Debug)]
pub struct SearchOpts {
    pub max_cfo_hz: f64,
    pub min_pss_db: f32,
    pub max_cells: usize,
    pub want_si: bool,
}

impl Default for SearchOpts {
    fn default() -> Self {
        SearchOpts {
            max_cfo_hz: 25e3,
            min_pss_db: 9.0,
            max_cells: 6,
            want_si: true,
        }
    }
}

fn pss_time(nid2: usize) -> Vec<Complex32> {
    let d = pss(nid2);
    let mut b = vec![ZERO; 128];
    for (n, &v) in d.iter().enumerate() {
        b[bin(5 + n, 6, 128)] = v;
    }
    fft_plan(128, true).process(&mut b);
    let e = b.iter().map(|v| v.norm_sqr()).sum::<f32>().sqrt();
    b.iter().map(|v| v / e).collect()
}

struct Peak {
    nid2: usize,
    cfo: f64,
    t: usize,
    db: f32,
}

fn pss_peaks(
    y: &[Complex32],
    tpl: &[Vec<Complex32>; 3],
    max_cfo: f64,
    min_db: f32,
    per: usize,
) -> Vec<Peak> {
    let mut out = Vec::new();
    let fl = HALF as usize;
    if y.len() < fl + 256 {
        return out;
    }
    let shift = 8i64;
    let hz_per = FS_Y / NFFT as f64 * shift as f64;
    let nh = ((max_cfo / hz_per).ceil().max(0.0) as i64).min(24);
    let nhyp = (2 * nh + 1) as usize;
    let fwd = fft_plan(NFFT, false);
    let inv = fft_plan(NFFT, true);
    let spec: Vec<Vec<Complex32>> = tpl
        .iter()
        .map(|t| {
            let mut s = vec![ZERO; NFFT];
            s[..128].copy_from_slice(t);
            fwd.process(&mut s);
            s.iter().map(|v| v.conj() / NFFT as f32).collect()
        })
        .collect();
    let nc = y.len() - 128 + 1;
    let step = NFFT - 128;
    let mut fold = vec![vec![0f32; fl]; 3 * nhyp];
    let (mut b, mut c) = (vec![ZERO; NFFT], vec![ZERO; NFFT]);
    let mut s = 0;
    while s < nc {
        for (i, v) in b.iter_mut().enumerate() {
            *v = y.get(s + i).copied().unwrap_or(ZERO);
        }
        fwd.process(&mut b);
        for (n2, t) in spec.iter().enumerate() {
            for h in -nh..=nh {
                let sh = h * shift;
                for i in 0..NFFT {
                    c[i] = b[i] * t[(i as i64 - sh).rem_euclid(NFFT as i64) as usize];
                }
                inv.process(&mut c);
                let fo = &mut fold[n2 * nhyp + (h + nh) as usize];
                for (tq, v) in c.iter().enumerate().take(step) {
                    if s + tq >= nc {
                        break;
                    }
                    fo[(s + tq) % fl] += v.norm_sqr();
                }
            }
        }
        s += step;
    }
    for n2 in 0..3 {
        let mean: Vec<f64> = (0..nhyp)
            .map(|h| {
                (fold[n2 * nhyp + h].iter().map(|&v| v as f64).sum::<f64>() / fl as f64).max(1e-30)
            })
            .collect();
        for _ in 0..per {
            let (mut bh, mut bt, mut bdb) = (0, 0, -100f32);
            for h in 0..nhyp {
                let (pk, &pv) = fold[n2 * nhyp + h]
                    .iter()
                    .enumerate()
                    .max_by(|a, b| a.1.total_cmp(b.1))
                    .unwrap_or((0, &0.0));
                let db = (10.0 * ((pv as f64).max(1e-30) / mean[h]).log10()) as f32;
                if db > bdb {
                    (bh, bt, bdb) = (h, pk, db);
                }
            }
            if bdb.is_nan() || bdb < min_db {
                break;
            }
            out.push(Peak {
                nid2: n2,
                cfo: (bh as f64 - nh as f64) * hz_per,
                t: bt,
                db: bdb,
            });
            for h in 0..nhyp {
                for d in -64i64..=64 {
                    fold[n2 * nhyp + h][(bt as i64 + d).rem_euclid(fl as i64) as usize] = 0.0;
                }
            }
        }
    }
    out.sort_by(|a, b| b.db.total_cmp(&a.db));
    out
}

fn mixed(y: &[Complex32], cfo: f64) -> Vec<Complex32> {
    let mut v = y.to_vec();
    crate::dsp::mix_down(&mut v, cfo, FS_Y, 0.0);
    v
}

fn dot(y: &[Complex32], t: &[Complex32]) -> Complex32 {
    y.iter().zip(t).map(|(a, b)| b.conj() * a).sum()
}

fn sym_fft(y: &[Complex32], u: usize) -> Option<Vec<Complex32>> {
    let mut b = y.get(u..u + 128)?.to_vec();
    fft_plan(128, false).process(&mut b);
    Some((0..62).map(|n| b[bin(5 + n, 6, 128)] / 128.0).collect())
}

struct Ctx<'a> {
    x: &'a [Complex32],
    fs: f64,
    off: f64,
}

impl Ctx<'_> {
    /// `n` samples at `rate` from the y-domain position `t_y`, the clock scaled by `clock`, the carrier offset out.
    fn grab(&self, t_y: f64, cfo: f64, rate: f64, bw: f64, clock: f64, n: usize) -> Vec<Complex32> {
        resample_block(
            self.x,
            self.fs,
            rate,
            self.off + cfo,
            bw,
            t_y * self.fs / FS_Y,
            n,
            clock,
        )
    }
}

fn pbch_llr(g: &Grid, ch: &Chan, pci: usize, ports: usize) -> Vec<f32> {
    let res = pbch_res(pci, 6);
    let r: Vec<Complex32> = res.iter().map(|&(l, k)| g.at(l, k)).collect();
    let h: Vec<Vec<Complex32>> = (0..ports)
        .map(|p| res.iter().map(|&(l, k)| ch.h[p].at(l, k)).collect())
        .collect();
    let mut o = Vec::with_capacity(480);
    txd_decode(&r, &h, ports, ch.noise, &mut o);
    o
}

fn mib_try(e: &[f32], ports: usize) -> Option<(usize, usize, usize, usize, u32)> {
    let d = conv_rate_recover(e, 40);
    let b = viterbi_tb(&d, 40);
    if !check_crc(&b, CRC16, 16, crc_mask(ports)) {
        return None;
    }
    let v = |a: usize, n: usize| {
        b[a..a + n]
            .iter()
            .fold(0usize, |s, &x| (s << 1) | x as usize)
    };
    let n_rb = bw_index_to_rb(v(0, 3));
    (n_rb > 0).then(|| (n_rb, v(3, 1), v(4, 2), v(6, 8), v(14, 10) as u32))
}

mod decode;
pub use decode::*;
