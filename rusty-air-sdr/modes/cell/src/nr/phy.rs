// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The physical layer of the NR SS/PBCH block (3GPP TS 38.211 / 38.212 / 38.213 / 38.104), written from the
//! specifications: PSS and SSS (the physical cell id), the PBCH DMRS (SSB index, half frame), the PBCH (polar code,
//! CRC24C) carrying the MIB, the bands and the sync raster, the OFDM timing and the test-signal synthesis.

use super::polar::PolarCode;
use crate::dsp::fft_plan;
use crate::fec::{Bits, CRC24C, append_crc, check_crc, gold};
use crate::util::Rng;
use rusty_air_sdr_core::Complex32;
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

mod band;
pub use band::*;

mod generator;
pub use generator::*;

#[cfg(test)]
mod tests;
