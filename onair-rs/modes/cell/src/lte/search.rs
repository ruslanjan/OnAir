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
use onair_core::Complex32;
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

/// All the LTE cells in a block recorded at `fs` with the carrier `offset_hz` from 0 Hz.
pub fn search_decode(x: &[Complex32], fs: f64, offset_hz: f64, o: &SearchOpts) -> Vec<CellResult> {
    let mut out: Vec<CellResult> = Vec::new();
    if !(fs.is_finite() && offset_hz.is_finite())
        || fs < FS_Y * 0.97
        || (x.len() as f64) < fs * 0.025
    {
        return out;
    }
    let c = Ctx {
        x,
        fs,
        off: offset_hz,
    };
    let n_y = (x.len() as f64 * FS_Y / fs).floor() as usize;
    let y = resample_block(x, fs, FS_Y, offset_hz, 1.2e6, 0.0, n_y, 1.0);
    let tpl = [pss_time(0), pss_time(1), pss_time(2)];
    let peaks = pss_peaks(&y, &tpl, o.max_cfo_hz, o.min_pss_db, 2);
    for pk in peaks.iter().take(3 * o.max_cells) {
        if out.len() >= o.max_cells {
            break;
        }
        let t = &tpl[pk.nid2];
        // follow the PSS: the carrier offset (twice), then the timing of every half frame
        let mut cfo = pk.cfo;
        let mut pos: Vec<(f64, f64)> = Vec::new();
        let mut yc = Vec::new();
        for pass in 0..3 {
            yc = mixed(&y, cfo);
            let mut split = ZERO;
            pos.clear();
            let mut m = 0;
            loop {
                let c0 = pk.t as f64 + m as f64 * HALF;
                if c0 + 140.0 >= n_y as f64 {
                    break;
                }
                let (mut best, mut bv, mut vals) = (0i64, -1f32, [0f32; 7]);
                for d in -3i64..=3 {
                    let u = c0 as i64 + d;
                    let v = if u >= 0 {
                        yc.get(u as usize..u as usize + 128)
                            .map_or(0.0, |w| dot(w, t).norm_sqr())
                    } else {
                        0.0
                    };
                    vals[(d + 3) as usize] = v;
                    if v > bv {
                        (best, bv) = (u, v);
                    }
                }
                if best >= 0 && bv > 0.0 {
                    let i = (best - c0 as i64 + 3) as usize;
                    let mut frac = 0.0;
                    if (1..6).contains(&i) {
                        let (a, b2, cc) = (vals[i - 1], vals[i], vals[i + 1]);
                        let den = a - 2.0 * b2 + cc;
                        if den < 0.0 {
                            frac = (0.5 * (a - cc) / den).clamp(-0.5, 0.5) as f64;
                        }
                    }
                    pos.push((m as f64, best as f64 + frac));
                    let u = best as usize;
                    let c1 = dot(&yc[u..u + 64], &t[..64]);
                    let c2 = dot(&yc[u + 64..u + 128], &t[64..]);
                    split += c2 * c1.conj();
                }
                m += 1;
            }
            if pass < 2 && split.norm() > 0.0 {
                cfo += split.arg() as f64 / (2.0 * PI * 64.0 / FS_Y);
            }
        }
        if pos.len() < 4 {
            continue;
        }
        // timing line: t(m) = t0 + slope m
        let n = pos.len() as f64;
        let (sm, st) = (
            pos.iter().map(|p| p.0).sum::<f64>(),
            pos.iter().map(|p| p.1).sum::<f64>(),
        );
        let smm = pos.iter().map(|p| p.0 * p.0).sum::<f64>();
        let smt = pos.iter().map(|p| p.0 * p.1).sum::<f64>();
        let den = n * smm - sm * sm;
        let slope = if den > 0.0 {
            (n * smt - sm * st) / den
        } else {
            HALF
        };
        let slope = if (slope / HALF - 1.0).abs() < 2e-4 {
            slope
        } else {
            HALF
        };
        let t0 = (st - slope * sm) / n;
        let clock = slope / HALF;
        // SSS: the cell identity group and which half frame is subframe 0
        let mut score = vec![[0f32; 2]; 168];
        let tables: Vec<[[f32; 62]; 2]> = (0..168)
            .map(|n1| [sss(n1, pk.nid2, 0), sss(n1, pk.nid2, 5)])
            .collect();
        let ps = pss(pk.nid2);
        for &(m, _) in &pos {
            let tp = (t0 + slope * m).round();
            if tp < 137.0 {
                continue;
            }
            let (Some(yp), Some(ys)) = (sym_fft(&yc, tp as usize), sym_fft(&yc, tp as usize - 137))
            else {
                continue;
            };
            let e: Vec<Complex32> = (0..62)
                .map(|i| ys[i] * (yp[i] * ps[i].conj()).conj())
                .collect();
            for (n1, tb) in tables.iter().enumerate() {
                for par in 0..2 {
                    let which = (m as usize + par) % 2;
                    let a: f32 = e.iter().zip(&tb[which]).map(|(v, &d)| v.re * d).sum();
                    score[n1][par] += a;
                }
            }
        }
        let flat: Vec<f32> = score.iter().flat_map(|s| s.iter().copied()).collect();
        let (bi, &bv) = flat
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .unwrap_or((0, &0.0));
        let others: Vec<f64> = flat
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != bi)
            .map(|(_, &v)| v as f64)
            .collect();
        let mu = others.iter().sum::<f64>() / others.len() as f64;
        let sd = (others.iter().map(|v| (v - mu).powi(2)).sum::<f64>() / others.len() as f64)
            .sqrt()
            + 1e-30;
        let sig = ((bv as f64 - mu) / sd) as f32;
        if sig.is_nan() || sig < 4.5 {
            continue;
        }
        let (nid1, par) = (bi / 2, bi % 2);
        let pci = 3 * nid1 + pk.nid2;
        if out.iter().any(|q| q.pci == pci) {
            continue;
        }
        // the first frame start: a half frame m with (m + par) even is subframe 0
        let mut m0 = par as f64;
        while t0 + slope * m0 - PSS_AT < 0.0 {
            m0 += 2.0;
        }
        let f0 = t0 + slope * m0 - PSS_AT;
        let frame_y = 2.0 * slope;
        let n_frames = ((n_y as f64 - f0) / frame_y).floor().max(0.0) as usize;
        let mut r = CellResult {
            pci,
            cfo_hz: cfo,
            clock_ppm: (clock - 1.0) * 1e6,
            pss_db: pk.db,
            sss_sig: sig,
            mib: None,
            sib1: None,
            cfi: 0,
            rsrp_db: -200.0,
            rsrq_db: -99.0,
            sinr_db: -99.0,
            dci_seen: 0,
            tb_fail: 0,
        };
        // PBCH, from subframe 0 of each frame at 1.92 Msps
        let grids: Vec<Grid> = (0..n_frames)
            .map(|f| {
                ofdm_demod(
                    &c.grab(f0 + f as f64 * frame_y, cfo, FS_Y, 1.2e6, clock, 1920),
                    6,
                    128,
                )
            })
            .collect();
        let scr = gold(pci as u32, 1920);
        let mut llrs: Vec<[Vec<f32>; 3]> = Vec::new();
        let mut meas: Option<Chan> = None;
        let mut found: Option<(usize, usize, usize, usize, usize, u32)> = None;
        for (f, g) in grids.iter().enumerate() {
            let mut per: [Vec<f32>; 3] = Default::default();
            for (pi, ports) in [1usize, 2, 4].into_iter().enumerate() {
                let ch = chan_est(g, pci, 6, 0, ports, 0);
                per[pi] = pbch_llr(g, &ch, pci, ports);
                if found.is_none() {
                    for seg in 0..4 {
                        let mut e = vec![0f32; 1920];
                        for (i, &v) in per[pi].iter().enumerate().take(480) {
                            e[seg * 480 + i] = if scr[seg * 480 + i] != 0 { -v } else { v };
                        }
                        if let Some((n_rb, dur, res, sfn8, tail)) = mib_try(&e, ports) {
                            let sfn = (sfn8 * 4 + seg + 1024 - f % 1024) % 1024;
                            found = Some((n_rb, ports, dur, res, sfn, tail));
                            meas = Some(ch);
                            break;
                        }
                    }
                }
            }
            llrs.push(per);
        }
        if found.is_none() {
            // the frames of one 40 ms period combined: frame f is segment s0 + f
            'comb: for s0 in 0..4 {
                for (pi, ports) in [1usize, 2, 4].into_iter().enumerate() {
                    let mut e = vec![0f32; 1920];
                    let mut used = 0;
                    for (f, per) in llrs.iter().enumerate() {
                        let seg = s0 + f;
                        if seg >= 4 {
                            break;
                        }
                        for (i, &v) in per[pi].iter().enumerate().take(480) {
                            e[seg * 480 + i] = if scr[seg * 480 + i] != 0 { -v } else { v };
                        }
                        used += 1;
                    }
                    if used < 2 {
                        continue;
                    }
                    if let Some((n_rb, dur, res, sfn8, tail)) = mib_try(&e, ports) {
                        found = Some((n_rb, ports, dur, res, (sfn8 * 4 + s0) % 1024, tail));
                        meas = Some(chan_est(&grids[0], pci, 6, 0, ports, 0));
                        break 'comb;
                    }
                }
            }
        }
        let ch = meas.unwrap_or_else(|| {
            chan_est(
                &grids.first().cloned().unwrap_or(Grid::new(72)),
                pci,
                6,
                0,
                1,
                0,
            )
        });
        r.rsrp_db = (10.0 * (ch.rsrp as f64).max(1e-15).log10()) as f32;
        r.sinr_db = (10.0 * (ch.rsrp as f64 / (ch.noise as f64).max(1e-15)).log10()) as f32;
        r.rsrq_db = (10.0 * (6.0 * ch.rsrp as f64 / (ch.rssi as f64).max(1e-15)).log10()) as f32;
        if let Some((n_rb, ports, dur, res, sfn0, tail)) = found {
            r.mib = Some(Mib {
                n_rb,
                ports,
                phich_dur: dur,
                phich_res: res,
                sfn0,
                tail,
            });
            let cfg = CellCfg {
                pci,
                n_rb,
                ports,
                phich_dur: dur,
                phich_res: res,
            };
            if o.want_si && fs >= 12.0 * n_rb as f64 * 15e3 * 1.05 {
                for f in 0..n_frames {
                    if (sfn0 + f) % 2 != 0 || r.sib1.is_some() {
                        continue;
                    }
                    let t_sf = f0 + f as f64 * frame_y + 5.0 * frame_y / 10.0;
                    si_subframe(&c, &cfg, t_sf, cfo, clock, &mut r);
                }
            }
        } else if sig < 6.0 {
            continue;
        }
        out.push(r);
    }
    out
}

/// SIB1 in subframe 5 starting at the y-domain position `t_y`.
fn si_subframe(c: &Ctx, cfg: &CellCfg, t_y: f64, cfo: f64, clock: f64, r: &mut CellResult) {
    let (n_rb, pci, ports, sf) = (cfg.n_rb, cfg.pci, cfg.ports, 5usize);
    let nfft = nfft_for(n_rb);
    let rate = 15e3 * nfft as f64;
    let x = c.grab(
        t_y,
        cfo,
        rate,
        (12 * n_rb + 2) as f64 * 15e3,
        clock,
        15 * nfft,
    );
    let g = ofdm_demod(&x, n_rb, nfft);
    let ch = chan_est(&g, pci, n_rb, sf, ports, 0);
    let gather = |res: &[(usize, usize)], o: &mut Vec<f32>| {
        let rv: Vec<Complex32> = res.iter().map(|&(l, k)| g.at(l, k)).collect();
        let h: Vec<Vec<Complex32>> = (0..ports)
            .map(|p| res.iter().map(|&(l, k)| ch.h[p].at(l, k)).collect())
            .collect();
        txd_decode(&rv, &h, ports, ch.noise, o);
    };
    // PCFICH
    let ctl1 = control(cfg, 1);
    let res: Vec<(usize, usize)> = ctl1
        .pcfich
        .iter()
        .flat_map(|rg| rg.k.iter().map(move |&k| (rg.l, k)))
        .collect();
    let mut l = Vec::new();
    gather(&res, &mut l);
    let cs = gold(
        ((sf as u32 + 1) * (2 * pci as u32 + 1) * 512) + pci as u32,
        32,
    );
    let sc: Vec<f32> = (0..3)
        .map(|ci| {
            (0..32.min(l.len()))
                .map(|i| {
                    let v = if cs[i] != 0 { -l[i] } else { l[i] };
                    v * (1.0 - 2.0 * CFI_CODE[ci][i] as f32)
                })
                .sum()
        })
        .collect();
    let cfi = sc
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .map_or(1, |(i, _)| i + 1);
    r.cfi = cfi;
    // PDCCH: the common search space on SI-RNTI
    let ctl = control(cfg, cfi);
    let m = ctl.pdcch_quad.len();
    let mut llr = Vec::with_capacity(8 * m);
    for rg in &ctl.pdcch_quad {
        let res: Vec<(usize, usize)> = rg.k.iter().map(|&k| (rg.l, k)).collect();
        gather(&res, &mut llr);
    }
    let cs = gold(sf as u32 * 512 + pci as u32, 8 * m);
    for (v, &s) in llr.iter_mut().zip(&cs) {
        if s != 0 {
            *v = -*v;
        }
    }
    let k = dci1a_size(n_rb) + 16;
    let mut dci: Option<DciSi> = None;
    'cand: for lvl in [4usize, 8] {
        let mut cce = 0;
        while cce + lvl <= ctl.n_cce.min(16) {
            let e = &llr[72 * cce..72 * (cce + lvl)];
            let b = viterbi_tb(&conv_rate_recover(e, k), k);
            if check_crc(&b, CRC16, 16, SI_RNTI)
                && let Some(d) = dci_parse(&b[..k - 16], n_rb)
            {
                dci = Some(d);
                break 'cand;
            }
            cce += lvl;
        }
    }
    let Some(d) = dci else { return };
    r.dci_seen += 1;
    let (p0, p1) = prbs(&d, n_rb);
    if p0.iter().chain(&p1).any(|&v| v >= n_rb) {
        return;
    }
    let res = pdsch_res(cfg, sf, cfi, &p0, &p1);
    let mut l = Vec::with_capacity(2 * res.len());
    gather(&res, &mut l);
    let nl = if ports > 1 { 2 } else { 1 };
    let e_len = (nl * 2) * (l.len() / (nl * 2));
    let cs = gold((SI_RNTI << 14) + ((sf as u32) << 9) + pci as u32, e_len);
    let e: Vec<f32> = l[..e_len]
        .iter()
        .zip(&cs)
        .map(|(&v, &s)| if s != 0 { -v } else { v })
        .collect();
    let b = d.tbs + 24;
    let kk = turbo_size_for(b);
    if kk < b {
        return;
    }
    let f = kk - b;
    let mut dd = Vec::new();
    turbo_rate_recover(&e, kk, f, d.rv, &mut dd);
    let chk = |o: &[u8]| check_crc(&o[f..], CRC24A, 24, 0);
    match turbo_decode(&dd, kk, f, 8, Some(&chk)) {
        Some(o) => r.sib1 = sib1_parse(&o[f..f + d.tbs]),
        None => r.tb_fail += 1,
    }
}
