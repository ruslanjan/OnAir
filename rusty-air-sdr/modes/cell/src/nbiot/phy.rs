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
use rusty_air_sdr_core::Complex32;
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

mod ofdm;
pub use ofdm::*;

#[cfg(test)]
mod tests;
