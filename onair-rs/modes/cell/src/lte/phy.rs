// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LTE downlink broadcast physical layer (3GPP TS 36.211 / 36.212 / 36.213), written from the specifications:
//! the resource grid and OFDM, PSS / SSS, the cell-specific reference signals, transmit diversity, the control region
//! (PCFICH, PHICH, PDCCH quadruplets), DCI format 1A for SI-RNTI, the transport block sizes and the PDSCH mapping.
//! Only what a cell broadcasts to everyone is handled.

use crate::dsp::fft_plan;
use crate::fec::{SUBBLOCK_PERM_CONV, gold};
use onair_core::Complex32;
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

pub fn qpsk(b0: u8, b1: u8) -> Complex32 {
    Complex32::new(
        if b0 != 0 {
            -FRAC_1_SQRT_2
        } else {
            FRAC_1_SQRT_2
        },
        if b1 != 0 {
            -FRAC_1_SQRT_2
        } else {
            FRAC_1_SQRT_2
        },
    )
}

/// Transmit diversity (6.3.3.3 / 6.3.4.3): symbols to per-port symbols; padded to a multiple of the ports.
pub fn txd_encode(d0: &[Complex32], ports: usize) -> Vec<Vec<Complex32>> {
    let mut d = d0.to_vec();
    while !d.len().is_multiple_of(ports) {
        d.push(ZERO);
    }
    let s = FRAC_1_SQRT_2;
    let mut y = vec![vec![ZERO; d.len()]; ports];
    match ports {
        1 => y[0] = d,
        2 => {
            for i in (0..d.len()).step_by(2) {
                let (x0, x1) = (d[i], d[i + 1]);
                y[0][i] = x0 * s;
                y[1][i] = -x1.conj() * s;
                y[0][i + 1] = x1 * s;
                y[1][i + 1] = x0.conj() * s;
            }
        }
        _ => {
            for i in (0..d.len()).step_by(4) {
                let (x0, x1, x2, x3) = (d[i], d[i + 1], d[i + 2], d[i + 3]);
                y[0][i] = x0 * s;
                y[2][i] = -x1.conj() * s;
                y[0][i + 1] = x1 * s;
                y[2][i + 1] = x0.conj() * s;
                y[1][i + 2] = x2 * s;
                y[3][i + 2] = -x3.conj() * s;
                y[1][i + 3] = x3 * s;
                y[3][i + 3] = x2.conj() * s;
            }
        }
    }
    y
}

/// The inverse on received REs r with per-port channel h[p][j] and noise variance nv: 2 LLRs per symbol (positive = 0).
pub fn txd_decode(r: &[Complex32], h: &[Vec<Complex32>], ports: usize, nv: f32, o: &mut Vec<f32>) {
    let nv = nv.max(1e-9);
    let n = r.len();
    let push = |o: &mut Vec<f32>, z: Complex32, sc: f32| {
        o.push(sc * z.re);
        o.push(sc * z.im);
    };
    if ports == 1 {
        let sc = 2.0 * std::f32::consts::SQRT_2 / nv;
        for j in 0..n {
            push(o, r[j] * h[0][j].conj(), sc);
        }
        return;
    }
    let sc = 2.0 / nv;
    let pair = |o: &mut Vec<f32>, j: usize, pa: usize, pb: usize| {
        let ha = (h[pa][j] + h[pa][j + 1]) * 0.5;
        let hb = (h[pb][j] + h[pb][j + 1]) * 0.5;
        let (r0, r1) = (r[j], r[j + 1]);
        push(o, ha.conj() * r0 + hb * r1.conj(), sc);
        push(o, ha.conj() * r1 - hb * r0.conj(), sc);
    };
    if ports == 2 {
        let mut j = 0;
        while j + 1 < n {
            pair(o, j, 0, 1);
            j += 2;
        }
        if n % 2 == 1 {
            o.extend([0.0, 0.0]);
        }
        return;
    }
    let mut j = 0;
    while j + 3 < n {
        pair(o, j, 0, 2);
        pair(o, j + 2, 1, 3);
        j += 4;
    }
    for _ in n - n % 4..n {
        o.extend([0.0, 0.0]);
    }
}

/// OFDM: one subframe grid to 15 nfft time samples (appended).
pub fn ofdm_mod(g: &Grid, n_rb: usize, nfft: usize, out: &mut Vec<Complex32>) {
    let ifft = fft_plan(nfft, true);
    let mut b = vec![ZERO; nfft];
    for l in 0..14 {
        b.fill(ZERO);
        for k in 0..g.n_sc {
            b[bin(k, n_rb, nfft)] = g.at(l, k);
        }
        ifft.process(&mut b);
        let cp = cp_len(l, nfft);
        out.extend_from_slice(&b[nfft - cp..]);
        out.extend_from_slice(&b);
    }
}

/// And back: `x` holds the subframe (15 nfft samples); Y scaled so a subcarrier's amplitude is that of its tone.
pub fn ofdm_demod(x: &[Complex32], n_rb: usize, nfft: usize) -> Grid {
    let mut g = Grid::new(12 * n_rb);
    if x.len() < 15 * nfft {
        return g;
    }
    let fft = fft_plan(nfft, false);
    let mut b = vec![ZERO; nfft];
    for l in 0..14 {
        let cp = cp_len(l, nfft);
        let off = cp / 4;
        let s = sym_start(l, nfft) + cp - off;
        b.copy_from_slice(&x[s..s + nfft]);
        fft.process(&mut b);
        for k in 0..g.n_sc {
            let bi = bin(k, n_rb, nfft);
            let fb = if bi < nfft / 2 {
                bi as f64
            } else {
                bi as f64 - nfft as f64
            };
            let a = 2.0 * PI * fb * off as f64 / nfft as f64;
            g.set(
                l,
                k,
                b[bi] / nfft as f32 * Complex32::new(a.cos() as f32, a.sin() as f32),
            );
        }
    }
    g
}

/// Linear interpolation over 0..n from values at ascending positions, extrapolated at both ends.
fn interp(pos: &[usize], val: &[Complex32], n: usize) -> Vec<Complex32> {
    match pos.len() {
        0 => vec![ZERO; n],
        1 => vec![val[0]; n],
        m => {
            let mut j = 0;
            (0..n)
                .map(|i| {
                    while j + 2 < m && pos[j + 1] <= i {
                        j += 1;
                    }
                    let t = (i as f32 - pos[j] as f32) / (pos[j + 1] as f32 - pos[j] as f32);
                    val[j] + (val[j + 1] - val[j]) * t
                })
                .collect()
        }
    }
}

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

pub const CFI_CODE: [[u8; 32]; 3] = [
    [
        0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1,
        0, 1,
    ],
    [
        1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1,
        1, 0,
    ],
    [
        1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0,
        1, 1,
    ],
];

/// A resource element group: 4 REs (subcarriers k) in symbol l.
#[derive(Clone, Copy, Debug, Default)]
pub struct Reg {
    pub l: usize,
    pub k0: usize,
    pub k: [usize; 4],
}

pub struct Control {
    pub pcfich: Vec<Reg>,
    pub phich: Vec<Reg>,
    /// Quadruplet i of the PDCCH bit stream: its REG.
    pub pdcch_quad: Vec<Reg>,
    pub n_cce: usize,
}

pub fn phich_groups(c: &CellCfg) -> usize {
    let ng = [1.0 / 6.0, 0.5, 1.0, 2.0][c.phich_res & 3];
    (ng * c.n_rb as f64 / 8.0 - 1e-9).ceil() as usize
}

fn regs_of(c: &CellCfg, l: usize) -> Vec<Reg> {
    let nsc = 12 * c.n_rb;
    let rs = l == 0 || (l == 1 && c.ports == 4);
    let mut v = Vec::new();
    if rs {
        for k0 in (0..nsc).step_by(6) {
            let mut r = Reg { l, k0, k: [0; 4] };
            let mut n = 0;
            for k in k0..k0 + 6 {
                if k % 3 != (c.pci % 6) % 3 && n < 4 {
                    r.k[n] = k;
                    n += 1;
                }
            }
            v.push(r);
        }
    } else {
        for k0 in (0..nsc).step_by(4) {
            v.push(Reg {
                l,
                k0,
                k: [k0, k0 + 1, k0 + 2, k0 + 3],
            });
        }
    }
    v
}

pub fn ctrl_syms(cfi: usize, n_rb: usize) -> usize {
    cfi + usize::from(n_rb <= 10)
}

pub fn control(c: &CellCfg, cfi_in: usize) -> Control {
    let cfi = ctrl_syms(cfi_in, c.n_rb).min(4);
    let nsc = 12 * c.n_rb;
    let regs: Vec<Vec<Reg>> = (0..cfi).map(|l| regs_of(c, l)).collect();
    let mut used: Vec<Vec<u8>> = regs.iter().map(|r| vec![0; r.len()]).collect();
    let mut o = Control {
        pcfich: Vec::new(),
        phich: Vec::new(),
        pdcch_quad: Vec::new(),
        n_cce: 0,
    };
    let kb = 6 * (c.pci % (2 * c.n_rb));
    for i in 0..4 {
        let k = (kb + (i * c.n_rb / 2) * 6) % nsc;
        for (j, r) in regs[0].iter().enumerate() {
            if r.k0 == k {
                used[0][j] = 1;
                o.pcfich.push(*r);
            }
        }
    }
    let free: Vec<Vec<usize>> = (0..cfi)
        .map(|l| (0..regs[l].len()).filter(|&j| used[l][j] == 0).collect())
        .collect();
    let n0 = free[0].len().max(1);
    for m in 0..phich_groups(c) {
        for i in 0..3 {
            let l = if c.phich_dur == 1 && cfi >= 3 { i } else { 0 };
            let nl = free[l].len();
            if nl == 0 {
                continue;
            }
            let ni = (c.pci * nl / n0 + m + i * nl / 3) % nl;
            let j = free[l][ni];
            used[l][j] = 2;
            o.phich.push(regs[l][j]);
        }
    }
    let mut list = Vec::new();
    let mut pos = vec![0usize; cfi];
    for k in 0..nsc {
        for l in 0..cfi {
            let p = &mut pos[l];
            if *p < regs[l].len() && regs[l][*p].k0 == k {
                if used[l][*p] == 0 {
                    list.push(regs[l][*p]);
                }
                *p += 1;
            }
        }
    }
    let m = list.len();
    o.n_cce = m / 9;
    if m == 0 {
        return o;
    }
    let rr = m.div_ceil(32);
    let nd = 32 * rr - m;
    let w: Vec<usize> = (0..32 * rr)
        .map(|kk| (kk % rr) * 32 + SUBBLOCK_PERM_CONV[kk / rr])
        .filter(|&y| y >= nd)
        .map(|y| y - nd)
        .collect();
    o.pdcch_quad = vec![Reg::default(); m];
    for (mp, reg) in list.iter().enumerate() {
        o.pdcch_quad[w[(mp + c.pci) % m]] = *reg;
    }
    o
}

fn ceil_log2(v: usize) -> usize {
    let mut b = 0;
    while (1usize << b) < v {
        b += 1;
    }
    b
}

pub fn dci1a_size(n_rb: usize) -> usize {
    let s = 15 + ceil_log2(n_rb * (n_rb + 1) / 2);
    if [12, 14, 16, 20, 24, 26, 32, 40, 44, 56].contains(&s) {
        s + 1
    } else {
        s
    }
}

/// A DCI format 1A on SI-RNTI.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DciSi {
    pub distributed: bool,
    pub gap: usize,
    pub rb_start: usize,
    pub l_crb: usize,
    pub mcs: usize,
    pub rv: usize,
    /// The TBS table column (2 or 3).
    pub n_prb_1a: usize,
    pub tbs: usize,
}

pub fn riv_make(s: usize, l: usize, n: usize) -> usize {
    if l - 1 <= n / 2 {
        n * (l - 1) + s
    } else {
        n * (n - l + 1) + (n - 1 - s)
    }
}

pub fn riv_parse(riv: usize, n: usize) -> Option<(usize, usize)> {
    (1..=n).find_map(|l| {
        (0..=n - l)
            .find(|&s| riv_make(s, l, n) == riv)
            .map(|s| (s, l))
    })
}

fn gaps_for(n_rb: usize) -> (usize, usize) {
    match n_rb {
        0..=10 => (n_rb.div_ceil(2), 0),
        11 => (4, 0),
        12..=19 => (8, 0),
        20..=26 => (12, 0),
        27..=44 => (18, 0),
        45..=49 => (27, 0),
        50..=63 => (27, 9),
        64..=79 => (32, 16),
        _ => (48, 16),
    }
}

fn n_vrb_gap1(n_rb: usize) -> usize {
    let (g1, _) = gaps_for(n_rb);
    2 * g1.min(n_rb - g1)
}

fn take(b: &[u8], p: &mut usize, n: usize) -> usize {
    let mut v = 0;
    for _ in 0..n {
        v = (v << 1) | b.get(*p).copied().unwrap_or(0) as usize;
        *p += 1;
    }
    v
}

pub fn dci_parse(b: &[u8], n_rb: usize) -> Option<DciSi> {
    if b.len() != dci1a_size(n_rb) {
        return None;
    }
    let mut p = 0;
    if take(b, &mut p, 1) != 1 {
        return None;
    }
    let mut d = DciSi {
        distributed: take(b, &mut p, 1) != 0,
        ..DciSi::default()
    };
    let riv = take(b, &mut p, ceil_log2(n_rb * (n_rb + 1) / 2));
    d.mcs = take(b, &mut p, 5);
    take(b, &mut p, 3);
    let ndi = take(b, &mut p, 1);
    d.rv = take(b, &mut p, 2);
    let tpc = take(b, &mut p, 2);
    d.n_prb_1a = if tpc & 1 != 0 { 3 } else { 2 };
    d.gap = if d.distributed && n_rb >= 50 { ndi } else { 0 };
    let (s, l) = riv_parse(riv, n_rb)?;
    d.rb_start = s;
    d.l_crb = l;
    if d.distributed {
        let (_, g2) = gaps_for(n_rb);
        let nv = if d.gap == 1 {
            (n_rb / (2 * g2.max(1))) * 2 * g2
        } else {
            n_vrb_gap1(n_rb)
        };
        if s + l > nv {
            return None;
        }
    }
    if d.mcs > 26 {
        return None;
    }
    d.tbs = tbs(d.mcs, d.n_prb_1a);
    (d.tbs > 0).then_some(d)
}

pub fn dci_build(d: &DciSi, n_rb: usize) -> Vec<u8> {
    let mut b = Vec::new();
    let mut put = |v: usize, n: usize| {
        for i in (0..n).rev() {
            b.push(((v >> i) & 1) as u8);
        }
    };
    put(1, 1);
    put(d.distributed as usize, 1);
    put(
        riv_make(d.rb_start, d.l_crb, n_rb),
        ceil_log2(n_rb * (n_rb + 1) / 2),
    );
    put(d.mcs, 5);
    put(0, 3);
    put(
        if d.distributed && n_rb >= 50 {
            d.gap
        } else {
            0
        },
        1,
    );
    put(d.rv, 2);
    put(if d.n_prb_1a == 3 { 1 } else { 0 }, 2);
    b.resize(dci1a_size(n_rb), 0);
    b
}

/// 36.213 Table 7.1.7.2.1-1, the columns N_PRB 1..10.
const TBS: [[u16; 10]; 27] = [
    [16, 32, 56, 88, 120, 152, 176, 208, 224, 256],
    [24, 56, 88, 144, 176, 208, 224, 256, 328, 344],
    [32, 72, 144, 176, 208, 256, 296, 328, 376, 424],
    [40, 104, 176, 208, 256, 328, 392, 440, 504, 568],
    [56, 120, 208, 256, 328, 408, 488, 552, 632, 696],
    [72, 144, 224, 328, 424, 504, 600, 680, 776, 872],
    [88, 176, 256, 392, 504, 600, 712, 808, 936, 1032],
    [104, 224, 328, 472, 584, 712, 840, 968, 1096, 1224],
    [120, 256, 392, 536, 680, 808, 968, 1096, 1256, 1384],
    [136, 296, 456, 616, 776, 936, 1096, 1256, 1416, 1544],
    [144, 328, 504, 680, 872, 1032, 1224, 1384, 1544, 1736],
    [176, 376, 584, 776, 1000, 1192, 1384, 1608, 1800, 2024],
    [208, 440, 680, 904, 1128, 1352, 1608, 1800, 2024, 2280],
    [224, 488, 744, 1000, 1256, 1544, 1800, 2024, 2280, 2536],
    [256, 552, 840, 1128, 1416, 1736, 1992, 2280, 2600, 2856],
    [280, 600, 904, 1224, 1544, 1800, 2152, 2472, 2728, 3112],
    [328, 632, 968, 1288, 1608, 1928, 2280, 2600, 2984, 3240],
    [336, 696, 1064, 1416, 1800, 2152, 2536, 2856, 3240, 3624],
    [376, 776, 1160, 1544, 1992, 2344, 2792, 3112, 3624, 4008],
    [408, 840, 1288, 1736, 2152, 2600, 2984, 3496, 3880, 4264],
    [440, 904, 1384, 1864, 2344, 2792, 3240, 3752, 4136, 4584],
    [488, 1000, 1480, 1992, 2472, 2984, 3496, 4008, 4584, 4968],
    [520, 1064, 1608, 2152, 2664, 3240, 3752, 4264, 4776, 5352],
    [552, 1128, 1736, 2280, 2856, 3496, 4008, 4584, 5160, 5736],
    [584, 1192, 1800, 2408, 2984, 3624, 4264, 4968, 5544, 5992],
    [616, 1256, 1864, 2536, 3112, 3752, 4392, 5160, 5736, 6200],
    [712, 1480, 2216, 2984, 3752, 4392, 5160, 5992, 6712, 7480],
];

pub fn tbs(itbs: usize, n_prb: usize) -> usize {
    if itbs < 27 && (1..=10).contains(&n_prb) {
        TBS[itbs][n_prb - 1] as usize
    } else {
        0
    }
}

fn rbg_size(n: usize) -> usize {
    match n {
        0..=10 => 1,
        11..=26 => 2,
        27..=63 => 3,
        _ => 4,
    }
}

/// PRBs of slot 0 and slot 1 of an allocation.
pub fn prbs(d: &DciSi, n_rb: usize) -> (Vec<usize>, Vec<usize>) {
    if !d.distributed {
        let v: Vec<usize> = (d.rb_start..d.rb_start + d.l_crb).collect();
        return (v.clone(), v);
    }
    let (g1, g2) = gaps_for(n_rb);
    let ngap = if d.gap == 1 { g2 } else { g1 };
    let nt = if d.gap == 1 { 2 * g2 } else { n_vrb_gap1(n_rb) };
    if nt == 0 {
        return (Vec::new(), Vec::new());
    }
    let p = rbg_size(n_rb);
    let nrow = nt.div_ceil(4 * p) * p;
    let nnull = 4 * nrow - nt;
    let fin = |x: usize| if x < nt / 2 { x } else { x + ngap - nt / 2 };
    let (mut s0, mut s1) = (Vec::new(), Vec::new());
    for v in d.rb_start..d.rb_start + d.l_crb {
        let (vt, base) = (v % nt, nt * (v / nt));
        let n1 = 2 * nrow * (vt % 2) + vt / 2 + base;
        let n2 = nrow * (vt % 4) + vt / 4 + base;
        let pp = if nnull != 0 && vt >= nt - nnull && vt % 2 == 1 {
            n1.saturating_sub(nrow)
        } else if nnull != 0 && vt >= nt - nnull {
            n1.saturating_sub(nrow / 2)
        } else if nnull != 0 && vt % 4 >= 2 {
            n2.saturating_sub(nnull / 2)
        } else {
            n2
        };
        let q = (pp.saturating_sub(base) + nt / 2) % nt + base;
        s0.push(fin(pp));
        s1.push(fin(q));
    }
    s0.sort_unstable();
    s1.sort_unstable();
    (s0, s1)
}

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
mod tests {
    use super::*;

    #[test]
    fn tables() {
        assert_eq!(sym_start(7, 128), 960);
        assert_eq!(sym_start(6, 128) + cp_len(6, 128), 832);
        for n in [6, 15, 25, 50, 75, 100] {
            let c = CellCfg {
                pci: 77,
                n_rb: n,
                ports: 2,
                phich_dur: 0,
                phich_res: 1,
            };
            let ctl = control(&c, 2);
            assert_eq!(ctl.pcfich.len(), 4);
            assert!(ctl.n_cce >= 2, "{n}");
            let d = DciSi {
                rb_start: 2,
                l_crb: 4,
                mcs: 5,
                rv: 3,
                n_prb_1a: 3,
                tbs: tbs(5, 3),
                ..DciSi::default()
            };
            assert_eq!(dci_parse(&dci_build(&d, n), n), Some(d));
        }
        assert_eq!(pbch_res(11, 50).len(), 240);
    }
}
