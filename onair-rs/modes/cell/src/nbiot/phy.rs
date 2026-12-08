// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The NB-IoT downlink broadcast physical layer (3GPP TS 36.211 clause 10 / 36.212 clause 6 / 36.213 clause 16 /
//! 36.331), written from the specifications. A carrier is one 180 kHz resource block (12 subcarriers of 15 kHz). Only
//! what a cell broadcasts to everyone is handled: NPSS / NSSS (the cell id), NRS (channel), NPBCH (MIB-NB) and the
//! NPDSCH that carries SIB1-NB.

use crate::dsp::fft_plan;
use crate::fec::{Bits, CRC16, append_crc, conv_encode, conv_rate_match, gold};
use crate::lte::asn::{BitReader, BitWriter, Plmn};
use crate::lte::phy::{crs_seq, txd_decode};
use onair_core::Complex32;
use std::f64::consts::PI;

/// The grid rate used here: 128 samples per useful symbol.
pub const FS: f64 = 1.92e6;
pub const NFFT: usize = 128;
pub const SUBFRAME: usize = 1920;
pub const FRAME: usize = 19200;
pub const SC: usize = 12;
pub const SYMS: usize = 14;
const ZERO: Complex32 = Complex32::new(0.0, 0.0);

pub fn sym_cp(l: usize) -> usize {
    if l.is_multiple_of(7) { 10 } else { 9 }
}

/// First sample of the useful part of symbol l within the subframe.
pub fn sym_useful(l: usize) -> usize {
    let (slot, ll) = (l / 7, l % 7);
    let start = if ll == 0 { 0 } else { 138 + (ll - 1) * 137 };
    slot * 960 + start + sym_cp(l)
}

pub const INBAND_SAME: u32 = 0;
pub const INBAND_DIFF: u32 = 1;
pub const GUARDBAND: u32 = 2;
pub const STANDALONE: u32 = 3;

pub fn op_mode_name(m: u32) -> &'static str {
    match m {
        INBAND_SAME => "in-band (same PCI)",
        INBAND_DIFF => "in-band (other PCI)",
        GUARDBAND => "guard band",
        _ => "standalone",
    }
}

pub fn raster_offset_khz(idx: u32) -> f64 {
    [-7.5, -2.5, 2.5, 7.5][idx as usize & 3]
}

/// MasterInformationBlock-NB, 34 bits.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Mib {
    pub sfn_msb: u32,
    pub hsfn_lsb: u32,
    pub sched: u32,
    pub value_tag: u32,
    pub ab: bool,
    pub mode: u32,
    pub crs_seq: u32,
    pub num_crs: u32,
    pub raster: u32,
}

pub fn mib_encode(m: &Mib) -> Bits {
    let mut w = BitWriter::default();
    w.u(m.sfn_msb & 15, 4);
    w.u(m.hsfn_lsb & 3, 2);
    w.u(m.sched & 15, 4);
    w.u(m.value_tag & 31, 5);
    w.bit(m.ab);
    w.u(m.mode & 3, 2);
    match m.mode {
        INBAND_SAME => w.u(m.crs_seq & 31, 5),
        INBAND_DIFF => {
            w.u(m.num_crs & 1, 1);
            w.u(m.raster & 3, 2);
            w.u(0, 2);
        }
        GUARDBAND => {
            w.u(m.raster & 3, 2);
            w.u(0, 3);
        }
        _ => w.u(0, 5),
    }
    w.u(0, 11);
    w.b
}

pub fn mib_parse(b: &[u8]) -> Option<Mib> {
    if b.len() < 34 {
        return None;
    }
    let mut r = BitReader::new(b);
    let mut m = Mib {
        sfn_msb: r.u(4),
        hsfn_lsb: r.u(2),
        sched: r.u(4),
        value_tag: r.u(5),
        ab: r.bit(),
        mode: r.u(2),
        ..Mib::default()
    };
    match m.mode {
        INBAND_SAME => m.crs_seq = r.u(5),
        INBAND_DIFF => {
            m.num_crs = r.u(1);
            m.raster = r.u(2);
            r.skip(2);
        }
        GUARDBAND => {
            m.raster = r.u(2);
            r.skip(3);
        }
        _ => r.skip(5),
    }
    r.ok().then_some(m)
}

/// SystemInformationBlockType1-NB: what a phone needs to camp.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Sib1 {
    pub hsfn_msb: u32,
    pub plmns: Vec<Plmn>,
    pub tac: u32,
    pub cell_id: u32,
    pub barred: bool,
    pub intra_freq_resel: bool,
    pub q_rx_lev_min_dbm: i32,
    pub q_qual_min_db: i32,
    pub p_max: Option<i32>,
    pub band: u32,
}

/// The complete BCCH-DL-SCH-Message-NB, padded with zeros to `pad_to` bits.
pub fn sib1_encode(s: &Sib1, pad_to: usize) -> Bits {
    let mut w = BitWriter::default();
    w.bit(false);
    w.bit(true);
    w.bit(s.p_max.is_some());
    for _ in 0..9 {
        w.bit(false);
    }
    w.u(s.hsfn_msb & 255, 8);
    w.range(s.plmns.len() as i32, 1, 6);
    for p in &s.plmns {
        w.bit(false);
        w.bit(true);
        for d in [p.mcc / 100 % 10, p.mcc / 10 % 10, p.mcc % 10] {
            w.u(d, 4);
        }
        w.bit(p.mnc_digits == 3);
        if p.mnc_digits == 3 {
            w.u(p.mnc / 100 % 10, 4);
        }
        w.u(p.mnc / 10 % 10, 4);
        w.u(p.mnc % 10, 4);
        w.bit(!p.reserved);
    }
    w.u(s.tac & 0xFFFF, 16);
    w.u(s.cell_id & 0xFFF_FFFF, 28);
    w.bit(!s.barred);
    w.bit(!s.intra_freq_resel);
    w.range((s.q_rx_lev_min_dbm / 2).clamp(-70, -22), -70, -22);
    w.range(s.q_qual_min_db.clamp(-34, -3), -34, -3);
    if let Some(p) = s.p_max {
        w.range(p.clamp(-30, 33), -30, 33);
    }
    w.range(s.band.clamp(1, 256) as i32, 1, 256);
    // schedulingInfoList: one SI message with SIB3-NB; the receiver stops reading before this
    w.range(1, 1, 8);
    w.u(2, 3);
    w.u(1, 2);
    w.range(1, 0, 31);
    w.u(0, 3);
    w.u(4, 3);
    w.u(0, 3);
    let mut b = w.b;
    if b.len() < pad_to {
        b.resize(pad_to, 0);
    }
    b
}

pub fn sib1_parse(b: &[u8]) -> Option<Sib1> {
    let mut r = BitReader::new(b);
    if r.bit() || !r.bit() {
        return None;
    }
    let has_pmax = r.bit();
    r.skip(9);
    let mut s = Sib1 {
        hsfn_msb: r.u(8),
        ..Sib1::default()
    };
    let n = r.range(1, 6);
    let mut prev = Plmn::default();
    for _ in 0..n {
        if !r.ok() {
            break;
        }
        let mut p = prev;
        let _attach = r.bit();
        if r.bit() {
            p.mcc = 0;
            for _ in 0..3 {
                let d = r.u(4);
                if d > 9 {
                    r.fail();
                }
                p.mcc = p.mcc * 10 + d;
            }
        }
        p.mnc_digits = if r.bit() { 3 } else { 2 };
        p.mnc = 0;
        for _ in 0..p.mnc_digits {
            let d = r.u(4);
            if d > 9 {
                r.fail();
            }
            p.mnc = p.mnc * 10 + d;
        }
        p.reserved = !r.bit();
        s.plmns.push(p);
        prev = p;
    }
    s.tac = r.u(16);
    s.cell_id = r.u(28);
    s.barred = !r.bit();
    s.intra_freq_resel = !r.bit();
    s.q_rx_lev_min_dbm = 2 * r.range(-70, -22);
    s.q_qual_min_db = r.range(-34, -3);
    s.p_max = has_pmax.then(|| r.range(-30, 33));
    s.band = r.range(1, 256) as u32;
    (r.ok() && !s.plmns.is_empty()).then_some(s)
}

/// Table 16.4.1.3-3: schedulingInfoSIB1 to repetitions (0 reserved).
pub fn sib1_reps(sched: u32) -> usize {
    if sched < 12 {
        [4, 8, 16][sched as usize % 3]
    } else {
        0
    }
}

/// Table 16.4.1.5.2-1: the transport block size (0 reserved).
pub fn sib1_tbs(sched: u32) -> usize {
    if sched < 12 {
        [208, 328, 440, 680][sched as usize / 3]
    } else {
        0
    }
}

/// Table 16.4.1.3-4: the first radio frame (n_f mod 256) of the repetitions.
pub fn sib1_start_frame(reps: usize, pci: usize) -> usize {
    match reps {
        4 => 16 * (pci % 4),
        8 => 16 * (pci % 2),
        _ => pci % 2,
    }
}

const NPSS_COVER: [f32; 11] = [1.0, 1.0, 1.0, 1.0, -1.0, -1.0, 1.0, 1.0, 1.0, -1.0, 1.0];

pub fn npss_cover(l: usize) -> f32 {
    if (3..=13).contains(&l) {
        NPSS_COVER[l - 3]
    } else {
        1.0
    }
}

pub fn npss_seq() -> [Complex32; 11] {
    std::array::from_fn(|n| {
        let ph = -PI * 5.0 * n as f64 * (n as f64 + 1.0) / 11.0;
        Complex32::new(ph.cos() as f32, ph.sin() as f32)
    })
}

/// NSSS d(n), n = 0 .. 131, for a cell and mfi = (n_f / 2) mod 4.
pub fn nsss_seq(pci: usize, mfi: usize) -> [Complex32; 132] {
    let rows = [0usize, 31, 63, 127];
    let (u, q) = (pci % 126 + 3, (pci / 126).min(3));
    std::array::from_fn(|n| {
        let (np, m) = (n % 131, n % 128);
        let b = if (rows[q] & m).count_ones() & 1 == 1 {
            -1.0
        } else {
            1.0
        };
        let ph = -2.0 * PI * mfi as f64 * n as f64 / 4.0
            - PI * u as f64 * np as f64 * (np as f64 + 1.0) / 131.0;
        Complex32::new((b * ph.cos()) as f32, (b * ph.sin()) as f32)
    })
}

/// The time-domain useful part (n samples) of one NPSS symbol without its cover code.
pub fn npss_symbol(n: usize) -> Vec<Complex32> {
    let d = npss_seq();
    (0..n)
        .map(|t| {
            let mut a = (0.0f64, 0.0f64);
            for (k, v) in d.iter().enumerate() {
                let ph =
                    2.0 * PI * (k as f64 - 6.0) * t as f64 / n as f64 + PI * t as f64 / n as f64;
                let (c, s) = (ph.cos(), ph.sin());
                a.0 += v.re as f64 * c - v.im as f64 * s;
                a.1 += v.re as f64 * s + v.im as f64 * c;
            }
            Complex32::new(a.0 as f32, a.1 as f32)
        })
        .collect()
}

/// NRS (10.2.6): the subcarrier base of port p in symbol l (the REs are base and base + 6), when it carries NRS.
pub fn nrs_base(port: usize, l: usize, pci: usize) -> Option<usize> {
    let ll = l % 7;
    if ll != 5 && ll != 6 {
        return None;
    }
    let v = if (port == 0) == (ll == 5) { 0 } else { 3 };
    Some((v + pci % 6) % 6)
}

pub fn nrs_value(pci: usize, sf: usize, l: usize, m: usize) -> Complex32 {
    crs_seq(pci, 2 * sf + l / 7, l % 7)[m + 109]
}

/// E-UTRA CRS of an in-band cell, port 0 .. 3.
pub fn crs_base(port: usize, l: usize, vshift: usize) -> Option<usize> {
    let (ll, slot) = (l % 7, l / 7);
    let v = if port <= 1 {
        if ll != 0 && ll != 4 {
            return None;
        }
        if (port == 0) == (ll == 0) { 0 } else { 3 }
    } else {
        if ll != 1 {
            return None;
        }
        if port == 2 { 3 * slot } else { 3 + 3 * slot }
    };
    Some((v + vshift) % 6)
}

/// The 100 NPBCH REs (NRS ports 0, 1 and CRS ports 0 .. 3 reserved).
pub fn npbch_res(pci: usize) -> Vec<(usize, usize)> {
    let mut out = Vec::with_capacity(100);
    for l in 3..SYMS {
        for k in 0..SC {
            let nrs = (0..2).any(|p| nrs_base(p, l, pci) == Some(k % 6));
            let crs = (0..4).any(|p| crs_base(p, l, pci % 6) == Some(k % 6));
            if !nrs && !crs {
                out.push((l, k));
            }
        }
    }
    out
}

pub fn npdsch_res(
    pci: usize,
    nrs_ports: usize,
    inband: bool,
    crs_ports: usize,
    crs_shift: usize,
) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    for l in if inband { 3 } else { 0 }..SYMS {
        for k in 0..SC {
            let nrs = (0..nrs_ports).any(|p| nrs_base(p, l, pci) == Some(k % 6));
            let crs = inband && (0..crs_ports).any(|p| crs_base(p, l, crs_shift) == Some(k % 6));
            if !nrs && !crs {
                out.push((l, k));
            }
        }
    }
    out
}

/// One subframe: 14 x 12.
pub type Grid = [[Complex32; SC]; SYMS];

pub fn empty_grid() -> Grid {
    [[ZERO; SC]; SYMS]
}

fn half_tw(t: i64) -> Complex32 {
    let a = PI * t as f64 / NFFT as f64;
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

/// One subframe grid to SUBFRAME samples.
pub fn modulate(g: &Grid, out: &mut [Complex32]) {
    let ifft = fft_plan(NFFT, true);
    let mut b = [ZERO; NFFT];
    for l in 0..SYMS {
        b.fill(ZERO);
        for k in 0..SC {
            b[(k + NFFT - 6) % NFFT] = g[l][k];
        }
        ifft.process(&mut b);
        let (cp, u) = (sym_cp(l) as i64, sym_useful(l) as i64);
        for n in -cp..NFFT as i64 {
            out[(u + n) as usize] = b[n.rem_euclid(NFFT as i64) as usize] * half_tw(n);
        }
    }
}

const ADV: i64 = 3;

/// The demodulator: `x` holds the subframe's samples.
pub fn demod(x: &[Complex32]) -> Grid {
    let mut g = empty_grid();
    if x.len() < SUBFRAME {
        return g;
    }
    let fft = fft_plan(NFFT, false);
    let mut b = [ZERO; NFFT];
    for (l, row) in g.iter_mut().enumerate() {
        let u = sym_useful(l) as i64 - ADV;
        for (n, v) in b.iter_mut().enumerate() {
            *v = x[(u + n as i64) as usize] * half_tw(n as i64 - ADV).conj();
        }
        fft.process(&mut b);
        for (k, y) in row.iter_mut().enumerate() {
            let m = k as i64 - 6;
            let a = 2.0 * PI * m as f64 * ADV as f64 / NFFT as f64;
            *y = b[m.rem_euclid(NFFT as i64) as usize]
                * Complex32::new(a.cos() as f32, a.sin() as f32)
                / NFFT as f32;
        }
    }
    g
}

pub struct Chan {
    /// Per port, per symbol (flat over the 180 kHz).
    pub h: [[Complex32; SYMS]; 2],
    pub nv: f32,
    pub rsrp: f32,
}

/// The channel from the NRS of a subframe; None when it has no pilot energy.
pub fn estimate_channel(y: &Grid, pci: usize, sf: usize, ports: usize) -> Option<Chan> {
    let mut c = Chan {
        h: [[ZERO; SYMS]; 2],
        nv: 1e-3,
        rsrp: 0.0,
    };
    let (mut resid, mut pw, mut nres, mut npw) = (0f64, 0f64, 0, 0);
    for p in 0..ports.min(2) {
        let mut hs = [ZERO; 2];
        for (s, hv) in hs.iter_mut().enumerate() {
            let mut z = [ZERO; 4];
            for li in 0..2 {
                let l = 7 * s + 5 + li;
                let base = nrs_base(p, l, pci)?;
                for m in 0..2 {
                    z[2 * li + m] = y[l][base + 6 * m] * nrs_value(pci, sf, l, m).conj();
                }
            }
            *hv = z.iter().sum::<Complex32>() * 0.25;
            for v in z {
                resid += (v - *hv).norm_sqr() as f64;
                nres += 1;
                if p == 0 {
                    pw += v.norm_sqr() as f64;
                    npw += 1;
                }
            }
        }
        let (m0, m1) = (hs[0].norm(), hs[1].norm());
        let (p0, dp) = (hs[0].arg(), (hs[1] * hs[0].conj()).arg());
        for l in 0..SYMS {
            let t = (l as f32 - 5.5) / 7.0;
            c.h[p][l] = Complex32::from_polar((m0 + (m1 - m0) * t).max(0.0), p0 + dp * t);
        }
    }
    c.rsrp = if npw > 0 {
        (pw / npw as f64) as f32
    } else {
        0.0
    };
    c.nv = if nres > 0 {
        (resid / nres as f64 * 4.0 / 3.0) as f32
    } else {
        1e-3
    };
    c.nv = c.nv.max(1e-4 * c.rsrp.max(1e-12));
    (c.rsrp.is_finite() && c.rsrp > 0.0).then_some(c)
}

/// LLRs (positive = 0) of the QPSK symbols on the REs; `rot` derotates each RE first (the Rel-14 NPBCH rotation).
pub fn demap(
    y: &Grid,
    c: &Chan,
    res: &[(usize, usize)],
    ports: usize,
    rot: Option<&[Complex32]>,
    out: &mut Vec<f32>,
) {
    let r: Vec<Complex32> = res
        .iter()
        .enumerate()
        .map(|(j, &(l, k))| y[l][k] * rot.map_or(Complex32::new(1.0, 0.0), |t| t[j].conj()))
        .collect();
    let h: Vec<Vec<Complex32>> = (0..ports)
        .map(|p| res.iter().map(|&(l, _)| c.h[p][l]).collect())
        .collect();
    txd_decode(&r, &h, ports, c.nv, out);
}

/// The coded NPBCH of a 640 ms period, scrambled: 1600 bits.
pub fn npbch_code(m: &Mib, ports: usize, pci: usize) -> Bits {
    let mut b = mib_encode(m);
    append_crc(&mut b, CRC16, 16, if ports == 2 { 0xFFFF } else { 0 });
    let mut e = conv_rate_match(&conv_encode(&b), 1600);
    for (x, s) in e.iter_mut().zip(gold(pci as u32, 1600)) {
        *x ^= s;
    }
    e
}

/// The Rel-14 NPBCH symbol rotation of frame n_f (36.211 10.2.4.4): 100 unit values.
pub fn npbch_rotation(pci: usize, nf: usize) -> Vec<Complex32> {
    let f = (nf % 8 + 1) as u32;
    let c = gold((pci as u32 + 1) * f * f * f * 512 + pci as u32, 200);
    (0..100)
        .map(|i| match (c[2 * i], c[2 * i + 1]) {
            (0, 0) => Complex32::new(1.0, 0.0),
            (1, 0) => Complex32::new(-1.0, 0.0),
            (0, _) => Complex32::new(0.0, 1.0),
            _ => Complex32::new(0.0, -1.0),
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_and_messages() {
        assert_eq!(npbch_res(100).len(), 100);
        assert_eq!(sym_useful(13) + NFFT, SUBFRAME);
        let m = Mib {
            sfn_msb: 9,
            hsfn_lsb: 1,
            sched: 4,
            value_tag: 5,
            ab: true,
            mode: GUARDBAND,
            raster: 2,
            ..Mib::default()
        };
        assert_eq!(mib_parse(&mib_encode(&m)), Some(m));
        let s = Sib1 {
            hsfn_msb: 3,
            plmns: vec![Plmn {
                mcc: 1,
                mnc: 1,
                mnc_digits: 2,
                reserved: false,
            }],
            tac: 0x1A2B,
            cell_id: 0x0123456,
            barred: false,
            intra_freq_resel: true,
            q_rx_lev_min_dbm: -128,
            q_qual_min_db: -20,
            p_max: Some(23),
            band: 8,
        };
        assert_eq!(sib1_parse(&sib1_encode(&s, 208)), Some(s));
        let mut x = vec![ZERO; SUBFRAME];
        let mut g = empty_grid();
        g[4][7] = Complex32::new(0.3, -0.2);
        modulate(&g, &mut x);
        let y = demod(&x);
        assert!((y[4][7] - g[4][7]).norm() < 1e-4 && y[4][6].norm() < 1e-4);
    }
}
