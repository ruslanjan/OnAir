// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The physical layer of the NR SS/PBCH block (3GPP TS 38.211 / 38.212 / 38.213 / 38.104), written from the
//! specifications: PSS and SSS (the physical cell id), the PBCH DMRS (SSB index, half frame), the PBCH (polar code,
//! CRC24C) carrying the MIB, the bands and the sync raster, the OFDM timing and the test-signal synthesis.

use super::polar::PolarCode;
use crate::dsp::fft_plan;
use crate::fec::{Bits, CRC24C, append_crc, check_crc, gold};
use crate::util::Rng;
use onair_core::Complex32;
use std::f32::consts::FRAC_1_SQRT_2;
use std::sync::OnceLock;

// ------------------------------------------------------------------------------------------------ sequences

/// 38.211 7.4.2.2.
pub fn pss(nid2: usize) -> [f32; 127] {
    let mut x = [0u8; 134];
    x[..7].copy_from_slice(&[0, 1, 1, 0, 1, 1, 1]);
    for i in 0..127 {
        x[i + 7] = (x[i + 4] + x[i]) & 1;
    }
    let mut d = [0f32; 127];
    for (n, v) in d.iter_mut().enumerate() {
        *v = 1.0 - 2.0 * x[(n + 43 * nid2) % 127] as f32;
    }
    d
}

/// 38.211 7.4.2.3.
pub fn sss(nid1: usize, nid2: usize) -> [f32; 127] {
    let mut x0 = [0u8; 134];
    let mut x1 = [0u8; 134];
    x0[0] = 1;
    x1[0] = 1;
    for i in 0..127 {
        x0[i + 7] = (x0[i + 4] + x0[i]) & 1;
        x1[i + 7] = (x1[i + 1] + x1[i]) & 1;
    }
    let m0 = 15 * (nid1 / 112) + 5 * nid2;
    let m1 = nid1 % 112;
    let mut d = [0f32; 127];
    for (n, v) in d.iter_mut().enumerate() {
        *v = (1.0 - 2.0 * x0[(n + m0) % 127] as f32) * (1.0 - 2.0 * x1[(n + m1) % 127] as f32);
    }
    d
}

/// 38.211 7.4.1.4.1, `issb` 0..7.
pub fn pbch_dmrs(pci: usize, issb: usize) -> [Complex32; 144] {
    let cinit = ((1u32 << 11) * (issb as u32 + 1) * (pci as u32 / 4 + 1))
        .wrapping_add((1u32 << 6) * (issb as u32 + 1))
        .wrapping_add(pci as u32 % 4);
    let c = gold(cinit, 288);
    let s = FRAC_1_SQRT_2;
    let mut r = [Complex32::new(0.0, 0.0); 144];
    for (m, v) in r.iter_mut().enumerate() {
        *v = Complex32::new(
            s * (1.0 - 2.0 * c[2 * m] as f32),
            s * (1.0 - 2.0 * c[2 * m + 1] as f32),
        );
    }
    r
}

/// A resource element of the SS/PBCH block: symbol 0..3, subcarrier 0..239 (38.211 Table 7.4.3.1-1).
#[derive(Clone, Copy, Debug)]
pub struct Re {
    pub l: usize,
    pub k: usize,
}

fn in_pbch(l: usize, k: usize) -> bool {
    match l {
        1 | 3 => true,
        2 => !(48..192).contains(&k),
        _ => false,
    }
}

fn pbch_res(pci: usize, dmrs: bool) -> Vec<Re> {
    let nu = pci % 4;
    let mut v = Vec::with_capacity(if dmrs { 144 } else { 432 });
    for l in 1..=3 {
        for k in 0..240 {
            if in_pbch(l, k) && ((k % 4 == nu) == dmrs) {
                v.push(Re { l, k });
            }
        }
    }
    v
}

/// The 432 PBCH data REs in mapping order.
pub fn pbch_data_res(pci: usize) -> Vec<Re> {
    pbch_res(pci, false)
}

/// The 144 PBCH DMRS REs in mapping order.
pub fn pbch_dmrs_res(pci: usize) -> Vec<Re> {
    pbch_res(pci, true)
}

// ------------------------------------------------------------------------------------------------ MIB and the PBCH payload

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mib {
    /// 10 bits (6 in the MIB, 4 in the PBCH payload).
    pub sfn: usize,
    /// subCarrierSpacingCommon: false scs15or60, true scs30or120.
    pub scs30: bool,
    /// ssb-SubcarrierOffset with its MSB from the payload: 0..31 (FR1: >= 24 means no CORESET#0).
    pub k_ssb: usize,
    pub dmrs_type_a_pos: usize,
    pub coreset0: usize,
    pub ss0: usize,
    pub barred: bool,
    pub intra_freq_resel: bool,
    pub hrf: bool,
    pub ssb_idx: usize,
    pub lmax: usize,
}

impl Default for Mib {
    fn default() -> Self {
        Mib {
            sfn: 0,
            scs30: false,
            k_ssb: 0,
            dmrs_type_a_pos: 2,
            coreset0: 0,
            ss0: 0,
            barred: false,
            intra_freq_resel: true,
            hrf: false,
            ssb_idx: 0,
            lmax: 8,
        }
    }
}

/// BCCH-BCH-Message, 24 bits.
pub fn mib_bits(m: &Mib) -> Bits {
    let mut b = Bits::with_capacity(32);
    let mut put = |v: usize, n: usize| {
        for i in (0..n).rev() {
            b.push(((v >> i) & 1) as u8);
        }
    };
    put(0, 1);
    put((m.sfn >> 4) & 63, 6);
    put(m.scs30 as usize, 1);
    put(m.k_ssb & 15, 4);
    put((m.dmrs_type_a_pos == 3) as usize, 1);
    put(m.coreset0 & 15, 4);
    put(m.ss0 & 15, 4);
    put(!m.barred as usize, 1);
    put(!m.intra_freq_resel as usize, 1);
    put(0, 1);
    b
}

pub fn mib_parse(a: &[u8], m: &mut Mib) -> bool {
    if a.len() < 24 || a[0] != 0 {
        return false;
    }
    let mut p = 1;
    let mut get = |n: usize| {
        let mut v = 0usize;
        for _ in 0..n {
            v = (v << 1) | a[p] as usize;
            p += 1;
        }
        v
    };
    m.sfn = (get(6) << 4) | (m.sfn & 15);
    m.scs30 = get(1) != 0;
    m.k_ssb = (m.k_ssb & 16) | get(4);
    m.dmrs_type_a_pos = if get(1) != 0 { 3 } else { 2 };
    m.coreset0 = get(4);
    m.ss0 = get(4);
    m.barred = get(1) == 0;
    m.intra_freq_resel = get(1) == 0;
    true
}

/// 38.212 Table 7.1.1-1.
const G: [usize; 32] = [
    16, 23, 18, 17, 8, 30, 10, 6, 24, 7, 0, 5, 3, 2, 1, 4, 9, 11, 12, 13, 14, 15, 19, 20, 21, 22,
    25, 26, 27, 28, 29, 31,
];

/// Where bit i of the 32-bit payload goes (7.1.1).
fn payload_pos() -> [usize; 32] {
    let mut p = [0usize; 32];
    let (mut j_sfn, j_hrf, mut j_ssb, mut j_other) = (0, 10, 11, 14);
    for (i, v) in p.iter_mut().enumerate() {
        if (1..=6).contains(&i) || (24..=27).contains(&i) {
            *v = G[j_sfn];
            j_sfn += 1;
        } else if i == 28 {
            *v = G[j_hrf];
        } else if i >= 29 {
            *v = G[j_ssb];
            j_ssb += 1;
        } else {
            *v = G[j_other];
            j_other += 1;
        }
    }
    p
}

/// 7.1.2 scrambling (Lmax 4 / 8: the half frame bit and the 2nd and 3rd LSB of the SFN are not scrambled).
fn payload_scramble(a: &mut [u8], pci: usize, v: usize) {
    let p = payload_pos();
    let c = gold(pci as u32, 29 * 4);
    let mut keep = [false; 32];
    keep[p[25]] = true;
    keep[p[26]] = true;
    keep[p[28]] = true;
    let mut j = 0;
    for i in 0..32 {
        if !keep[i] {
            a[i] ^= c[j + v * 29];
            j += 1;
        }
    }
}

/// The PBCH transport block with its CRC24C (38.212 7.1.1 - 7.1.3): K = 56 bits.
pub fn pbch_payload(m: &Mib, pci: usize) -> Bits {
    let mut a = mib_bits(m);
    a.resize(32, 0);
    for b in 0..4 {
        a[24 + b] = ((m.sfn >> (3 - b)) & 1) as u8;
    }
    a[28] = m.hrf as u8;
    a[29] = ((m.k_ssb >> 4) & 1) as u8;
    a[30] = 0;
    a[31] = 0;
    let p = payload_pos();
    let mut ap = vec![0u8; 32];
    for i in 0..32 {
        ap[p[i]] = a[i];
    }
    let v = (((m.sfn >> 2) & 1) << 1) | ((m.sfn >> 1) & 1);
    payload_scramble(&mut ap, pci, v);
    append_crc(&mut ap, CRC24C, 24, 0);
    ap
}

/// The MIB of a 56-bit block whose CRC the caller has checked.
pub fn pbch_unpack(c: &[u8], pci: usize, lmax: usize) -> Option<Mib> {
    if c.len() < 56 {
        return None;
    }
    let p = payload_pos();
    let mut ap = c[..32].to_vec();
    let (b2, b1) = (ap[p[25]] as usize, ap[p[26]] as usize);
    payload_scramble(&mut ap, pci, (b2 << 1) | b1);
    let a: Vec<u8> = (0..32).map(|i| ap[p[i]]).collect();
    let mut r = Mib {
        sfn: (0..4).fold(0, |s, b| s | ((a[24 + b] as usize) << (3 - b))),
        k_ssb: (a[29] as usize) << 4,
        ..Mib::default()
    };
    if !mib_parse(&a, &mut r) {
        return None;
    }
    r.hrf = a[28] != 0;
    r.lmax = lmax;
    Some(r)
}

fn pbch_code() -> &'static PolarCode {
    static PC: OnceLock<PolarCode> = OnceLock::new();
    PC.get_or_init(|| PolarCode::new(56, 864, 9, true))
}

/// The 864 scrambled PBCH bits of an SSB (38.211 7.3.3.1 scrambling included).
pub fn pbch_encode(m: &Mib, pci: usize) -> Bits {
    let pc = pbch_code();
    let c = pbch_payload(m, pci);
    let mut e = pc.rate_match(&pc.encode(&c));
    let nu = if m.lmax == 4 {
        m.ssb_idx & 3
    } else {
        m.ssb_idx & 7
    };
    let s = gold(pci as u32, 864 * 8);
    for i in 0..864 {
        e[i] ^= s[i + nu * 864];
    }
    e
}

/// Decodes 864 soft values (positive = 0) for the SSB DMRS index `issb`, trying Lmax 8 and 4.
pub fn pbch_decode(llr: &[f32], pci: usize, issb: usize, list: usize) -> Option<Mib> {
    if llr.len() < 864 || issb > 7 {
        return None;
    }
    let s = gold(pci as u32, 864 * 8);
    let pc = pbch_code();
    let chk = |b: &[u8]| check_crc(b, CRC24C, 24, 0);
    for lmax in [8usize, 4] {
        if lmax == 4 && issb < 4 {
            break;
        }
        let nu = if lmax == 4 { issb & 3 } else { issb };
        let e: Vec<f32> = (0..864)
            .map(|i| {
                if s[i + nu * 864] != 0 {
                    -llr[i]
                } else {
                    llr[i]
                }
            })
            .collect();
        let d = pc.rate_recover(&e);
        let Some(c) = pc.decode(&d, list, &chk) else {
            continue;
        };
        let Some(mut r) = pbch_unpack(&c, pci, lmax) else {
            continue;
        };
        if lmax == 4 {
            if !r.hrf {
                continue;
            }
            r.ssb_idx = issb - 4;
        } else {
            r.ssb_idx = issb;
        }
        return Some(r);
    }
    None
}

// ------------------------------------------------------------------------------------------------ bands and the sync raster

pub struct NrBand {
    pub band: u32,
    pub dl_low_mhz: f64,
    pub dl_high_mhz: f64,
    pub scs_khz: u32,
    pub gscn_lo: i32,
    pub gscn_hi: i32,
    pub gscn_step: i32,
    pub tdd: bool,
    pub region: &'static str,
}

const fn b(
    band: u32,
    lo: f64,
    hi: f64,
    scs: u32,
    glo: i32,
    ghi: i32,
    step: i32,
    tdd: bool,
    region: &'static str,
) -> NrBand {
    NrBand {
        band,
        dl_low_mhz: lo,
        dl_high_mhz: hi,
        scs_khz: scs,
        gscn_lo: glo,
        gscn_hi: ghi,
        gscn_step: step,
        tdd,
        region,
    }
}

/// 38.104 Table 5.2-1 and 38.101-1 Table 5.4.3.3-1; the order is the preference when a GSCN lies in several bands.
pub const NR_BANDS: &[NrBand] = &[
    b(78, 3300.0, 3800.0, 30, 7711, 8051, 1, true, "3.5 GHz TDD"),
    b(77, 3300.0, 4200.0, 30, 7711, 8329, 1, true, "C-band TDD"),
    b(28, 758.0, 803.0, 15, 1901, 2002, 1, false, "APT 700"),
    b(20, 791.0, 821.0, 15, 1982, 2047, 1, false, "EU 800 DD"),
    b(8, 925.0, 960.0, 15, 2318, 2395, 1, false, "E-GSM 900"),
    b(3, 1805.0, 1880.0, 15, 4517, 4693, 1, false, "DCS 1800"),
    b(1, 2110.0, 2170.0, 15, 5279, 5419, 1, false, "IMT 2100"),
    b(7, 2620.0, 2690.0, 15, 6554, 6718, 1, false, "IMT-E 2600"),
    b(38, 2570.0, 2620.0, 15, 6431, 6544, 1, true, "TDD 2600"),
    b(40, 2300.0, 2400.0, 30, 5762, 5989, 1, true, "TDD 2300"),
    b(41, 2496.0, 2690.0, 30, 6252, 6714, 3, true, "TDD 2500"),
    b(41, 2496.0, 2690.0, 15, 6246, 6717, 3, true, "TDD 2500"),
    b(79, 4400.0, 5000.0, 30, 8480, 8880, 16, true, "4.7 GHz TDD"),
    b(48, 3550.0, 3700.0, 30, 7884, 7982, 1, true, "CBRS"),
    b(5, 869.0, 894.0, 15, 2177, 2230, 1, false, "CLR 850"),
    b(5, 869.0, 894.0, 30, 2183, 2224, 1, false, "CLR 850"),
    b(2, 1930.0, 1990.0, 15, 4829, 4969, 1, false, "PCS 1900"),
    b(25, 1930.0, 1995.0, 15, 4829, 4981, 1, false, "E-PCS 1900"),
    b(12, 729.0, 746.0, 15, 1828, 1858, 1, false, "Lower 700"),
    b(71, 617.0, 652.0, 15, 1547, 1624, 1, false, "600 MHz"),
    b(66, 2110.0, 2200.0, 15, 5279, 5494, 1, false, "AWS-3"),
    b(66, 2110.0, 2200.0, 30, 5285, 5488, 1, false, "AWS-3"),
    b(34, 2010.0, 2025.0, 15, 5030, 5056, 1, true, "TDD 2000"),
    b(34, 2010.0, 2025.0, 30, 5036, 5050, 1, true, "TDD 2000"),
    b(39, 1880.0, 1920.0, 15, 4706, 4795, 1, true, "TDD 1900"),
    b(50, 1432.0, 1517.0, 15, 3584, 3787, 1, true, "TDD 1500"),
];

pub fn band_info(band: u32) -> Option<&'static NrBand> {
    NR_BANDS.iter().find(|b| b.band == band)
}

pub fn gscn_to_hz(g: i32) -> f64 {
    if (2..=7498).contains(&g) {
        let n = (g + 1) / 3;
        let m = (g - 3 * n) * 2 + 3;
        n as f64 * 1.2e6 + m as f64 * 50e3
    } else if (7499..=22255).contains(&g) {
        3000e6 + (g - 7499) as f64 * 1.44e6
    } else {
        0.0
    }
}

/// The nearest GSCN; -1 out of range.
pub fn hz_to_gscn(hz: f64) -> i32 {
    if !hz.is_finite() || hz <= 0.0 {
        return -1;
    }
    if hz < 3000e6 - 0.5e6 {
        let mut best = -1;
        let mut bd = f64::MAX;
        let nc = (hz / 1.2e6).round() as i64;
        for n in nc - 1..=nc + 1 {
            if n < 1 {
                continue;
            }
            for m in [1i64, 3, 5] {
                let d = (n as f64 * 1.2e6 + m as f64 * 50e3 - hz).abs();
                if d < bd {
                    bd = d;
                    best = (3 * n + (m - 3) / 2) as i32;
                }
            }
        }
        return best;
    }
    let n = ((hz - 3000e6) / 1.44e6).round() as i64;
    if !(0..=14756).contains(&n) {
        return -1;
    }
    7499 + n as i32
}

/// The first band of the table holding the GSCN (0: none); `scs` 0 = any.
pub fn band_of_gscn(g: i32, scs: u32) -> u32 {
    NR_BANDS
        .iter()
        .find(|b| {
            (b.gscn_lo..=b.gscn_hi).contains(&g)
                && (g - b.gscn_lo) % b.gscn_step == 0
                && (scs == 0 || scs == b.scs_khz)
        })
        .map_or(0, |b| b.band)
}

/// The usual Lmax of a band (4 or 8).
pub fn lmax_for(band: u32, hz: f64) -> usize {
    match band_info(band) {
        Some(b) if b.tdd => {
            if hz > 2.4e9 {
                8
            } else {
                4
            }
        }
        _ => {
            if hz > 3e9 {
                8
            } else {
                4
            }
        }
    }
}

/// CORESET#0 of the MIB (38.213 Tables 13-1 to 13-4): (RBs, symbols, RB offset); None when the row is reserved.
pub fn coreset0_info(ssb_scs: u32, pdcch_scs: u32, idx: usize) -> Option<(u32, u32, u32)> {
    const T1: [(u32, u32, u32); 16] = [
        (24, 2, 0),
        (24, 2, 2),
        (24, 2, 4),
        (24, 3, 0),
        (24, 3, 2),
        (24, 3, 4),
        (48, 1, 12),
        (48, 1, 16),
        (48, 2, 12),
        (48, 2, 16),
        (48, 3, 12),
        (48, 3, 16),
        (96, 1, 38),
        (96, 2, 38),
        (96, 3, 38),
        (0, 0, 0),
    ];
    const T2: [(u32, u32, u32); 16] = [
        (24, 2, 5),
        (24, 2, 6),
        (24, 2, 7),
        (24, 2, 8),
        (24, 3, 5),
        (24, 3, 6),
        (24, 3, 7),
        (24, 3, 8),
        (48, 1, 18),
        (48, 1, 20),
        (48, 2, 18),
        (48, 2, 20),
        (48, 3, 18),
        (48, 3, 20),
        (0, 0, 0),
        (0, 0, 0),
    ];
    const T3: [(u32, u32, u32); 16] = [
        (48, 1, 2),
        (48, 1, 6),
        (48, 2, 2),
        (48, 2, 6),
        (48, 3, 2),
        (48, 3, 6),
        (96, 1, 28),
        (96, 2, 28),
        (96, 3, 28),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
    ];
    const T4: [(u32, u32, u32); 16] = [
        (24, 2, 0),
        (24, 2, 1),
        (24, 2, 2),
        (24, 2, 3),
        (24, 2, 4),
        (24, 3, 0),
        (24, 3, 1),
        (24, 3, 2),
        (24, 3, 3),
        (24, 3, 4),
        (48, 1, 12),
        (48, 1, 14),
        (48, 1, 16),
        (48, 2, 12),
        (48, 2, 14),
        (48, 2, 16),
    ];
    if idx > 15 {
        return None;
    }
    let t = match (ssb_scs == 15, pdcch_scs == 15) {
        (true, true) => &T1,
        (true, false) => &T2,
        (false, true) => &T3,
        (false, false) => &T4,
    };
    let r = t[idx];
    (r.0 != 0).then_some(r)
}

/// The first OFDM symbol of SSB i within the half frame (38.213 4.1, Case A / C).
pub fn ssb_first_symbol(i: usize, lmax: usize) -> Option<usize> {
    (i < lmax).then_some(if i & 1 != 0 { 8 } else { 2 } + 14 * (i >> 1))
}

// ------------------------------------------------------------------------------------------------ timing

/// OFDM at rate nfft * scs: symbol and cyclic prefix lengths of symbol l of a half frame (38.211 5.3.1).
#[derive(Clone, Copy, Debug)]
pub struct Numerology {
    pub scs_khz: u32,
    pub nfft: usize,
}

impl Numerology {
    pub fn rate(&self) -> f64 {
        1000.0 * self.scs_khz as f64 * self.nfft as f64
    }
    pub fn syms_per_half(&self) -> usize {
        70 * (self.scs_khz as usize / 15)
    }
    fn per_half_ms(&self) -> usize {
        7 << (self.scs_khz / 30)
    }
    pub fn cp_len(&self, l: usize) -> usize {
        let mu = self.scs_khz / 30;
        let base = self.nfft * 144 / 2048;
        let extra = self.nfft * 16 / 2048 * (1 << mu);
        base + if l.is_multiple_of(self.per_half_ms()) {
            extra
        } else {
            0
        }
    }
    /// The first sample of symbol l's cyclic prefix.
    pub fn sym_start(&self, l: usize) -> usize {
        let per = self.per_half_ms();
        let half_ms = (self.rate() * 0.0005).round() as usize;
        (l / per) * half_ms
            + (0..l % per)
                .map(|j| self.nfft + self.cp_len(j))
                .sum::<usize>()
    }
    pub fn half_len(&self) -> usize {
        (self.rate() * 0.005).round() as usize
    }
}

// ------------------------------------------------------------------------------------------------ test signal

#[derive(Clone, Debug)]
pub struct GenCell {
    pub pci: usize,
    pub scs_khz: u32,
    pub lmax: usize,
    /// The SSBs sent in each burst.
    pub ssb_mask: u32,
    /// Per SSB index, dB (empty: all 0 dB).
    pub beam_db: Vec<f32>,
    /// SSB burst period.
    pub period_ms: usize,
    /// sfn / hrf are the start; ssb_idx is set per SSB.
    pub mib: Mib,
    /// Fill the other symbols and the subcarriers around the SSB with random QPSK (other channels).
    pub load: bool,
    pub seed: u64,
}

impl GenCell {
    pub fn new(pci: usize, scs_khz: u32, lmax: usize, sfn: usize) -> GenCell {
        GenCell {
            pci,
            scs_khz,
            lmax,
            ssb_mask: if lmax == 8 { 0xFF } else { 0x0F },
            beam_db: Vec::new(),
            period_ms: 20,
            mib: Mib {
                sfn,
                scs30: scs_khz == 30,
                ..Mib::default()
            },
            load: true,
            seed: 5 + pci as u64,
        }
    }
}

/// `n_half` half frames from `g.mib.sfn` / `g.mib.hrf` at rate 256 * scs, rms about 0.2 on the SSB symbols.
pub fn generate(g: &GenCell, n_half: usize) -> Vec<Complex32> {
    let nm = Numerology {
        scs_khz: g.scs_khz,
        nfft: 256,
    };
    let (hl, nf) = (nm.half_len(), nm.nfft);
    let zero = Complex32::new(0.0, 0.0);
    let mut out = vec![zero; hl * n_half];
    let mut rng = Rng::new(g.seed);
    let ifft = fft_plan(nf, true);
    let pci = g.pci.min(1007);
    let d_p = pss(pci % 3);
    let d_s = sss(pci / 3, pci % 3);
    let data_re = pbch_data_res(pci);
    let dmrs_re = pbch_dmrs_res(pci);
    let qp = FRAC_1_SQRT_2;
    let scale = 0.2 / 240f32.sqrt();
    let mut grid = vec![zero; nf];
    let bin = |k: i32| ((k - 120 + nf as i32) as usize) % nf;
    let lmax = g.lmax.clamp(1, 8);
    let per_period = (g.period_ms / 5).max(1);
    let put_sym = |grid: &mut Vec<Complex32>, out: &mut Vec<Complex32>, half: usize, l: usize| {
        ifft.process(grid);
        let cp = nm.cp_len(l);
        let st = half * hl + nm.sym_start(l);
        for i in 0..cp {
            out[st + i] = grid[nf - cp + i] * scale;
        }
        for i in 0..nf {
            out[st + cp + i] = grid[i] * scale;
        }
    };
    for h in 0..n_half {
        let hf = h + g.mib.hrf as usize;
        let sfn = (g.mib.sfn + hf / 2) & 1023;
        let hrf = hf & 1 != 0;
        let mut ssb_at = vec![usize::MAX; nm.syms_per_half()];
        if hf.is_multiple_of(per_period) {
            for i in 0..lmax {
                if (g.ssb_mask >> i) & 1 != 0
                    && let Some(l) = ssb_first_symbol(i, lmax)
                {
                    ssb_at[l] = i;
                }
            }
        }
        let mut l = 0;
        while l < nm.syms_per_half() {
            if ssb_at[l] == usize::MAX {
                if g.load {
                    grid.fill(zero);
                    for k in -8..248 {
                        grid[bin(k)] = qpsk(&mut rng, qp) * 0.7;
                    }
                    put_sym(&mut grid, &mut out, h, l);
                }
                l += 1;
                continue;
            }
            let i = ssb_at[l];
            let gain = g.beam_db.get(i).map_or(1.0, |d| 10f32.powf(d / 20.0));
            let m = Mib {
                sfn,
                hrf,
                ssb_idx: i,
                lmax,
                ..g.mib
            };
            let e = pbch_encode(&m, pci);
            let issb = if lmax == 4 { i + 4 * hrf as usize } else { i };
            let r = pbch_dmrs(pci, issb);
            let mut sym = [[zero; 240]; 4];
            for n in 0..127 {
                sym[0][56 + n] = Complex32::new(d_p[n], 0.0);
                sym[2][56 + n] = Complex32::new(d_s[n], 0.0);
            }
            for (j, re) in data_re.iter().enumerate() {
                sym[re.l][re.k] = Complex32::new(
                    qp * (1.0 - 2.0 * e[2 * j] as f32),
                    qp * (1.0 - 2.0 * e[2 * j + 1] as f32),
                );
            }
            for (j, re) in dmrs_re.iter().enumerate() {
                sym[re.l][re.k] = r[j];
            }
            for (s, row) in sym.iter().enumerate() {
                grid.fill(zero);
                if g.load {
                    for k in (-8..0).chain(240..248) {
                        grid[bin(k)] = qpsk(&mut rng, qp) * 0.7;
                    }
                }
                for (k, &v) in row.iter().enumerate() {
                    if v != zero {
                        grid[bin(k as i32)] = v * gain;
                    }
                }
                if l + s < nm.syms_per_half() {
                    put_sym(&mut grid, &mut out, h, l + s);
                }
            }
            l += 4;
        }
    }
    out
}

fn qpsk(rng: &mut Rng, qp: f32) -> Complex32 {
    let b = rng.next_u32();
    Complex32::new(
        if b & 1 != 0 { -qp } else { qp },
        if b & 2 != 0 { -qp } else { qp },
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pbch_round_trip_and_raster() {
        for (lmax, idx, hrf) in [(8, 5, false), (4, 2, true), (4, 1, false)] {
            let m = Mib {
                sfn: 517,
                scs30: true,
                k_ssb: 19,
                dmrs_type_a_pos: 3,
                coreset0: 10,
                ss0: 3,
                barred: true,
                intra_freq_resel: false,
                hrf,
                ssb_idx: idx,
                lmax,
            };
            let e = pbch_encode(&m, 345);
            let llr: Vec<f32> = e.iter().map(|&b| if b != 0 { -1.0 } else { 1.0 }).collect();
            let issb = if lmax == 4 {
                idx + 4 * hrf as usize
            } else {
                idx
            };
            let r = pbch_decode(&llr, 345, issb, 8).expect("decode");
            let want_lmax = if lmax == 4 && hrf { 4 } else { 8 };
            assert_eq!(
                r,
                Mib {
                    lmax: want_lmax,
                    ..m
                }
            );
        }
        assert_eq!(hz_to_gscn(3541.44e6), 7875);
        assert_eq!(gscn_to_hz(7875), 3541.44e6);
        assert_eq!(band_of_gscn(7875, 30), 78);
        let g = hz_to_gscn(2139.85e6);
        assert!((gscn_to_hz(g) - 2139.85e6).abs() < 1.0);
        assert_eq!(band_of_gscn(g, 15), 1);
        let nm = Numerology {
            scs_khz: 30,
            nfft: 256,
        };
        assert_eq!(nm.sym_start(14), 3840);
        assert_eq!(nm.half_len(), 38400);
    }
}
