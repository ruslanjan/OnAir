// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! mioty uplink (ETSI TS 103 357 V1.1.1, TS-UNB, UL-ULP mode, standard TSMA mode, 2 380.371 Hz carrier spacing): a radio frame
//! is split into 24 core radio-bursts (plus one extension burst per payload byte beyond 20) of 36 MSK symbols at
//! 2 380.371 sym/s, spread over time and 24 carriers by a TSMA pattern.
//!
//! Receive chain: pilot search over the whole 100 kHz channel (FFT of each 12-symbol window against the pilot), a pattern
//! search that fits the 17 uplink TSMA patterns to the bursts found, coherent demodulation of every burst of the fitted pattern,
//! de-interleaving (clause 6.4.4.6), rate 1/3 K = 7 Viterbi, PN9 de-whitening, header and payload CRC-8, then the extension
//! frame. MAC fields of the fixed MAC mode are shown; the MAC payload is encrypted with the network key and stays encrypted.
//! Not implemented: the downlink, the sync burst, UL-ER mode, the narrow and wide TSMA modes. Port of core/src/xlink/mioty.cpp
//! (with its marked choices where the specification is open: MAC header bit 0 = LSB, the extension LFSR shifting right, the
//! code's tap order as in 802.11).

use super::rx::Row;
use crate::halow::phy::fft_plan;
use crate::util::hex_compact;
use onair_core::Complex32;
use rustfft::num_complex::Complex64;
use std::collections::HashSet;
use std::f64::consts::PI;

pub const SYM_RATE: f64 = 2380.371;
pub const CARRIER_STEP: f64 = 2380.371;
pub const SPS: usize = 48;
pub const RATE: f64 = SYM_RATE * SPS as f64;
const BURST_SYMS: usize = 36;
const TMPL_LEN: usize = 13 * SPS;
const SPSI: i64 = SPS as i64;

const CAR1: [[u8; 24]; 8] = [
    [
        5, 21, 13, 6, 22, 14, 1, 17, 9, 0, 16, 8, 7, 23, 15, 4, 20, 12, 3, 19, 11, 2, 18, 10,
    ],
    [
        4, 20, 12, 1, 17, 9, 0, 16, 8, 6, 22, 14, 7, 23, 15, 2, 18, 10, 5, 21, 13, 3, 19, 11,
    ],
    [
        4, 20, 12, 3, 19, 11, 6, 22, 14, 7, 23, 15, 0, 16, 8, 5, 21, 13, 2, 18, 10, 1, 17, 9,
    ],
    [
        6, 22, 14, 2, 18, 10, 7, 23, 15, 0, 16, 8, 1, 17, 9, 4, 20, 12, 5, 21, 13, 3, 19, 11,
    ],
    [
        7, 23, 15, 4, 20, 12, 3, 19, 11, 2, 18, 10, 6, 22, 14, 0, 16, 8, 1, 17, 9, 5, 21, 13,
    ],
    [
        3, 19, 11, 6, 22, 14, 2, 18, 10, 0, 16, 8, 7, 23, 15, 1, 17, 9, 4, 20, 12, 5, 21, 13,
    ],
    [
        3, 19, 11, 1, 17, 9, 5, 21, 13, 7, 23, 15, 0, 16, 8, 2, 18, 10, 6, 22, 14, 4, 20, 12,
    ],
    [
        0, 16, 8, 6, 22, 14, 3, 19, 11, 2, 18, 10, 4, 20, 12, 7, 23, 15, 5, 21, 13, 1, 17, 9,
    ],
];
const CAR2: [[u8; 24]; 8] = [
    [
        4, 20, 12, 0, 16, 8, 3, 19, 11, 5, 21, 13, 1, 17, 9, 7, 23, 15, 2, 18, 10, 6, 22, 14,
    ],
    [
        3, 19, 11, 7, 23, 15, 2, 18, 10, 5, 21, 13, 4, 20, 12, 0, 16, 8, 1, 17, 9, 6, 22, 14,
    ],
    [
        6, 22, 14, 0, 16, 8, 1, 17, 9, 4, 20, 12, 3, 19, 11, 5, 21, 13, 2, 18, 10, 7, 23, 15,
    ],
    [
        3, 19, 11, 1, 17, 9, 4, 20, 12, 5, 21, 13, 2, 18, 10, 7, 23, 15, 6, 22, 14, 0, 16, 8,
    ],
    [
        5, 21, 13, 2, 18, 10, 0, 16, 8, 6, 22, 14, 7, 23, 15, 1, 17, 9, 4, 20, 12, 3, 19, 11,
    ],
    [
        1, 17, 9, 3, 19, 11, 4, 20, 12, 6, 22, 14, 7, 23, 15, 5, 21, 13, 2, 18, 10, 0, 16, 8,
    ],
    [
        5, 21, 13, 1, 17, 9, 2, 18, 10, 4, 20, 12, 3, 19, 11, 0, 16, 8, 6, 22, 14, 7, 23, 15,
    ],
    [
        3, 19, 11, 6, 22, 14, 5, 21, 13, 1, 17, 9, 7, 23, 15, 2, 18, 10, 0, 16, 8, 4, 20, 12,
    ],
];
const TIM1: [[u16; 24]; 8] = [
    [
        0, 330, 387, 388, 330, 387, 354, 330, 387, 356, 330, 387, 432, 330, 387, 352, 330, 387,
        467, 330, 387, 620, 330, 387,
    ],
    [
        0, 330, 387, 435, 330, 387, 409, 330, 387, 398, 330, 387, 370, 330, 387, 361, 330, 387,
        472, 330, 387, 522, 330, 387,
    ],
    [
        0, 330, 387, 356, 330, 387, 439, 330, 387, 413, 330, 387, 352, 330, 387, 485, 330, 387,
        397, 330, 387, 444, 330, 387,
    ],
    [
        0, 330, 387, 352, 330, 387, 382, 330, 387, 381, 330, 387, 365, 330, 387, 595, 330, 387,
        604, 330, 387, 352, 330, 387,
    ],
    [
        0, 330, 387, 380, 330, 387, 634, 330, 387, 360, 330, 387, 393, 330, 387, 352, 330, 387,
        373, 330, 387, 490, 330, 387,
    ],
    [
        0, 330, 387, 364, 330, 387, 375, 330, 387, 474, 330, 387, 355, 330, 387, 478, 330, 387,
        464, 330, 387, 513, 330, 387,
    ],
    [
        0, 330, 387, 472, 330, 387, 546, 330, 387, 501, 330, 387, 356, 330, 387, 359, 330, 387,
        359, 330, 387, 364, 330, 387,
    ],
    [
        0, 330, 387, 391, 330, 387, 468, 330, 387, 512, 330, 387, 543, 330, 387, 354, 330, 387,
        391, 330, 387, 368, 330, 387,
    ],
];
const TIM2: [[u16; 24]; 8] = [
    [
        0, 373, 319, 545, 373, 319, 443, 373, 319, 349, 373, 319, 454, 373, 319, 578, 373, 319,
        436, 373, 319, 398, 373, 319,
    ],
    [
        0, 373, 319, 371, 373, 319, 410, 373, 319, 363, 373, 319, 354, 373, 319, 379, 373, 319,
        657, 373, 319, 376, 373, 319,
    ],
    [
        0, 373, 319, 414, 373, 319, 502, 373, 319, 433, 373, 319, 540, 373, 319, 428, 373, 319,
        467, 373, 319, 409, 373, 319,
    ],
    [
        0, 373, 319, 396, 373, 319, 516, 373, 319, 631, 373, 319, 471, 373, 319, 457, 373, 319,
        416, 373, 319, 354, 373, 319,
    ],
    [
        0, 373, 319, 655, 373, 319, 416, 373, 319, 367, 373, 319, 400, 373, 319, 415, 373, 319,
        342, 373, 319, 560, 373, 319,
    ],
    [
        0, 373, 319, 370, 373, 319, 451, 373, 319, 465, 373, 319, 593, 373, 319, 545, 373, 319,
        380, 373, 319, 365, 373, 319,
    ],
    [
        0, 373, 319, 393, 373, 319, 374, 373, 319, 344, 373, 319, 353, 373, 319, 620, 373, 319,
        503, 373, 319, 546, 373, 319,
    ],
    [
        0, 373, 319, 367, 373, 319, 346, 373, 319, 584, 373, 319, 579, 373, 319, 519, 373, 319,
        351, 373, 319, 486, 373, 319,
    ],
];
const CAR3: [u8; 24] = [
    1, 5, 4, 3, 2, 17, 21, 20, 19, 18, 9, 13, 12, 11, 10, 6, 0, 7, 22, 16, 23, 14, 8, 15,
];
const TIM3: [u16; 24] = [
    0, 66, 66, 66, 66, 66, 66, 66, 66, 66, 123, 66, 66, 66, 66, 60, 66, 66, 198, 66, 66, 255, 66,
    66,
];
const PILOT_CORE: [u8; 12] = [0, 1, 1, 1, 0, 1, 0, 0, 0, 0, 1, 0];
const PILOT_EXT: [u8; 12] = [0, 1, 0, 0, 1, 1, 1, 1, 1, 0, 1, 0];
const MAP_EVEN: [usize; 24] = [
    11, 24, 10, 25, 9, 26, 8, 27, 7, 28, 6, 29, 5, 30, 4, 31, 3, 32, 2, 33, 1, 34, 0, 35,
];
const MAP_ODD: [usize; 24] = [
    24, 11, 25, 10, 26, 9, 27, 8, 28, 7, 29, 6, 30, 5, 31, 4, 32, 3, 33, 2, 34, 1, 35, 0,
];
const TAPS: [u32; 3] = [0x5B, 0x65, 0x7D];
const NAMES: [&str; 17] = [
    "UPG1/1", "UPG1/2", "UPG1/3", "UPG1/4", "UPG1/5", "UPG1/6", "UPG1/7", "UPG1/8", "UPG2/1",
    "UPG2/2", "UPG2/3", "UPG2/4", "UPG2/5", "UPG2/6", "UPG2/7", "UPG2/8", "UPG3",
];

pub fn pattern_carrier(p: usize, s: usize) -> i32 {
    i32::from(if p < 8 {
        CAR1[p][s]
    } else if p < 16 {
        CAR2[p - 8][s]
    } else {
        CAR3[s]
    })
}
pub fn pattern_time(p: usize, s: usize) -> i64 {
    i64::from(if p < 8 {
        TIM1[p][s]
    } else if p < 16 {
        TIM2[p - 8][s]
    } else {
        TIM3[s]
    })
}
pub fn pattern_group_spacing(p: usize) -> i64 {
    if p < 16 { 337 } else { 66 }
}
pub fn pattern_name(p: usize) -> &'static str {
    NAMES.get(p).copied().unwrap_or("?")
}

/// CRC-8 0x9B, initial 0xFF, MSB first (clause 6.4.6.2).
pub fn crc8(bits: &[u8]) -> u8 {
    let mut c: u32 = 0xFF;
    for &b in bits {
        let fb = ((c >> 7) ^ u32::from(b)) & 1;
        c = (c << 1) & 0xFF;
        if fb != 0 {
            c ^= 0x9B;
        }
    }
    c as u8
}

fn symbol_of(bit: u8, n: usize) -> Complex32 {
    const R: [Complex32; 4] = [
        Complex32::new(1.0, 0.0),
        Complex32::new(0.0, -1.0),
        Complex32::new(-1.0, 0.0),
        Complex32::new(0.0, 1.0),
    ];
    R[n & 3] * if bit != 0 { -1.0 } else { 1.0 }
}
fn pulse(t: f64) -> f32 {
    if t.abs() < SPS as f64 {
        (PI * t / (2.0 * SPS as f64)).cos() as f32
    } else {
        0.0
    }
}
fn whiten(bits: &mut [u8]) {
    let mut l: u32 = 0x1FF;
    for b in bits {
        *b ^= (l & 1) as u8;
        let nb = (l ^ (l >> 5)) & 1;
        l = (l >> 1) | (nb << 8);
    }
}
fn par(v: u32) -> u8 {
    (v.count_ones() & 1) as u8
}
fn encode(inp: &[u8]) -> Vec<u8> {
    let mut o = Vec::with_capacity(inp.len() * 3);
    let mut s = 0u32;
    for &b in inp {
        let reg = u32::from(b & 1) | (s << 1);
        for t in TAPS {
            o.push(par(reg & t));
        }
        s = reg & 0x3F;
    }
    o
}
/// Soft Viterbi, rate 1/3; soft > 0 a one. terminated: the path ends in state 0.
fn viterbi(soft: &[f32], n: usize, terminated: bool) -> Vec<u8> {
    const NEG: f32 = -1e30;
    let mut dec = vec![0u64; n];
    let mut m = [NEG; 64];
    m[0] = 0.0;
    let mut nm = [0f32; 64];
    for i in 0..n {
        let sv = |k: usize| {
            let v = soft[3 * i + k];
            if v.is_finite() {
                v.clamp(-1e9, 1e9)
            } else {
                0.0
            }
        };
        let (s0, s1, s2) = (sv(0), sv(1), sv(2));
        let mut d = 0u64;
        for ns in 0..64usize {
            let b = (ns & 1) as u32;
            let (mut best, mut bt) = (NEG, 0u64);
            for t in 0..2usize {
                let ps = (ns >> 1) | (t << 5);
                if m[ps] <= NEG {
                    continue;
                }
                let reg = b | ((ps as u32) << 1);
                let mut v = m[ps];
                for (k, s) in [s0, s1, s2].iter().enumerate() {
                    v += if par(reg & TAPS[k]) != 0 { *s } else { -*s };
                }
                if v > best {
                    best = v;
                    bt = t as u64;
                }
            }
            nm[ns] = best;
            d |= bt << ns;
        }
        dec[i] = d;
        let mx = nm.iter().copied().fold(NEG, f32::max);
        for s in 0..64 {
            m[s] = if nm[s] <= NEG { NEG } else { nm[s] - mx };
        }
    }
    let mut s = 0usize;
    if !terminated {
        let mut b = NEG;
        for (k, &v) in m.iter().enumerate() {
            if v > b {
                b = v;
                s = k;
            }
        }
    }
    let mut out = vec![0u8; n];
    for i in (0..n).rev() {
        out[i] = (s & 1) as u8;
        s = (s >> 1) | ((dec[i] >> s & 1) as usize) << 5;
    }
    out
}
fn push_bits(v: &mut Vec<u8>, x: u32, n: u32) {
    for i in (0..n).rev() {
        v.push((x >> i & 1) as u8);
    }
}
fn val(v: &[u8], at: usize, nb: usize) -> u32 {
    v[at..at + nb].iter().fold(0, |a, &b| a << 1 | u32::from(b))
}

fn phy_payload(mpdu: &[u8], mmode: u32) -> (Vec<u8>, u8, u8) {
    let mut ci = Vec::new();
    for &b in mpdu {
        push_bits(&mut ci, u32::from(b), 8);
    }
    push_bits(&mut ci, mmode, 2);
    let pc = crc8(&ci);
    let mut h = Vec::new();
    push_bits(&mut h, u32::from(pc), 8);
    push_bits(&mut h, mpdu.len() as u32, 8);
    let hc = crc8(&h);
    let mut o = Vec::new();
    push_bits(&mut o, u32::from(hc), 8);
    push_bits(&mut o, u32::from(pc), 8);
    push_bits(&mut o, mpdu.len() as u32, 8);
    for i in 0..mpdu.len().max(20) {
        push_bits(&mut o, u32::from(mpdu.get(i).copied().unwrap_or(0)), 8);
    }
    push_bits(&mut o, mmode, 2);
    (o, hc, pc)
}

#[derive(Clone, Copy)]
struct Place {
    s: usize,
    m: usize,
}
fn placement(n: usize) -> Vec<Place> {
    let se = (n - 576) / 24;
    let g = 12 + se;
    let sub: Vec<usize> = (0..n)
        .map(|k| {
            if k < 288 {
                k % 24
            } else {
                let gi = (k - 288) / g;
                let ig = (k - 288) - gi * g;
                if ig < 12 { ig * 2 + (gi & 1) } else { ig + 12 }
            }
        })
        .collect();
    let mut cnt = vec![0usize; 24 + se];
    let pk: Vec<Place> = sub
        .iter()
        .map(|&s| {
            let o = cnt[s];
            cnt[s] += 1;
            Place {
                s,
                m: if s & 1 == 1 { MAP_ODD[o] } else { MAP_EVEN[o] },
            }
        })
        .collect();
    (0..n).map(|j| pk[(j + 48) % n]).collect()
}
fn lfsr_next(r: u16) -> u16 {
    let l = r & 1 != 0;
    let r = r >> 1;
    if l { r ^ 0xB4F3 } else { r }
}

struct Burst {
    t: f64,
    carrier: i32,
}
fn schedule(p: usize, se: usize, hc: u8, pc: u8) -> Vec<Burst> {
    let mut v = Vec::new();
    let mut t = 0f64;
    for s in 0..24 {
        if s > 0 {
            t += pattern_time(p, s) as f64;
        }
        v.push(Burst {
            t,
            carrier: pattern_carrier(p, s),
        });
    }
    let mut r = 0x8000 | u16::from(hc & 0x7F) << 8 | u16::from(pc);
    for _ in 0..se {
        r = lfsr_next(r);
        t += (pattern_group_spacing(p) + i64::from(r % 128)) as f64;
        v.push(Burst {
            t,
            carrier: i32::from((r / 256) % 25),
        });
    }
    v
}
fn cum_max() -> i64 {
    (0..17)
        .map(|p| (1..24).map(|s| pattern_time(p, s)).sum::<i64>())
        .max()
        .unwrap_or(0)
}

/// MAC fields of the fixed MAC mode (clause 6.3.2.2).
pub fn describe_mpdu(m: &[u8]) -> String {
    if m.len() < 10 {
        return "too short for the fixed MAC mode".into();
    }
    let h = m[0];
    let (mpf, full, attach) = (h >> 1 & 1 != 0, h >> 5 & 1 != 0, h >> 6 & 1 != 0);
    let na = if full { 8 } else { 2 };
    if m.len() < 1 + na + 3 + 4 {
        return "too short for the fixed MAC mode".into();
    }
    let addr = hex_compact(&m[1..1 + na]);
    let mut i = 1 + na;
    let cnt = u32::from(m[i]) << 16 | u32::from(m[i + 1]) << 8 | u32::from(m[i + 2]);
    i += 3;
    if mpf && i < m.len() {
        i += 1;
    }
    let pay = m.len() as i64 - i as i64 - 4;
    format!(
        "{} {addr}, counter {cnt}, {} payload bytes {}{}{}{}",
        if full { "EUI-64" } else { "short address" },
        pay.max(0),
        if attach {
            "(attach, unencrypted)"
        } else {
            "(encrypted)"
        },
        if h >> 2 & 1 != 0 { ", control" } else { "" },
        if h >> 3 & 1 != 0 {
            ", response wanted"
        } else {
            ""
        },
        if h >> 7 & 1 != 0 { ", ACK" } else { "" }
    )
}

/// Adds one uplink frame (test signal): burst 0's pilot centre at `start`, carrier 0 at `f0`.
pub fn add_frame(
    buf: &mut [Complex32],
    mpdu: &[u8],
    pattern: usize,
    fs: f64,
    f0: f64,
    start: i64,
    mmode: u32,
) {
    let (mut u, hc, pc) = phy_payload(mpdu, mmode);
    whiten(&mut u);
    u.extend([0; 6]);
    let c = encode(&u);
    let n = c.len();
    let se = (n - 576) / 24;
    let pl = placement(n);
    let mut bits = vec![[0u8; BURST_SYMS]; 24 + se];
    for j in 0..n {
        bits[pl[j].s][pl[j].m] = c[j];
    }
    for (s, b) in bits.iter_mut().enumerate() {
        for k in 0..12 {
            b[12 + k] = if s < 24 { PILOT_CORE[k] } else { PILOT_EXT[k] };
        }
    }
    let sc = schedule(pattern, se, hc, pc);
    let t = fs / SYM_RATE;
    for (s, b) in sc.iter().enumerate() {
        let tc = start as f64 + b.t * t;
        let f = f0 + f64::from(b.carrier) * CARRIER_STEP;
        let a = (tc - 19.0 * t).floor().max(0.0) as usize;
        let z = ((tc + 19.0 * t).ceil().max(0.0) as usize).min(buf.len());
        for i in a..z {
            let mut v = Complex32::default();
            for nn in 0..BURST_SYMS {
                let tn = tc + (nn as f64 + 0.5 - 18.0) * t;
                let d = (i as f64 - tn) / t;
                if d.abs() < 1.0 {
                    v += symbol_of(bits[s][nn], nn) * (PI * d / 2.0).cos() as f32;
                }
            }
            let ph = 2.0 * PI * f * i as f64 / fs;
            buf[i] += v * Complex32::new(ph.cos() as f32, ph.sin() as f32);
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub pattern: usize,
    pub psi: usize,
    pub mmode: u32,
    pub mpdu: Vec<u8>,
    /// carrier 0, Hz from the working band's centre
    pub freq_hz: f64,
    pub snr_db: f64,
    pub bursts_found: i32,
    pub at: i64,
}

#[derive(Clone, Copy)]
struct Ev {
    t: i64,
    f: f64,
    p: f32,
    used: bool,
}

pub struct MiotyRx {
    h: Vec<Complex32>,
    base: i64,
    n: i64,
    next: i64,
    tmpl: Vec<Complex32>,
    cand: Vec<Ev>,
    ev: Vec<Ev>,
    pub pilots: u64,
    tried: HashSet<i64>,
    last_search: i64,
    wts: Vec<f32>,
}

impl Default for MiotyRx {
    fn default() -> Self {
        let tmpl = (0..TMPL_LEN)
            .map(|i| {
                let t = i as f64 - TMPL_LEN as f64 / 2.0;
                (0..12)
                    .map(|k| {
                        let tn = (12.0 + k as f64 + 0.5 - 18.0) * SPS as f64;
                        symbol_of(PILOT_CORE[k], 12 + k) * pulse(t - tn)
                    })
                    .sum()
            })
            .collect();
        let w = 2 * SPS + 1;
        let mut wts = vec![0f32; 32 * w];
        for q in 0..32 {
            for k in 0..w {
                wts[q * w + k] = pulse(k as f64 - SPS as f64 - q as f64 / 32.0);
            }
        }
        MiotyRx {
            h: Vec::new(),
            base: 0,
            n: 0,
            next: TMPL_LEN as i64,
            tmpl,
            cand: Vec::new(),
            ev: Vec::new(),
            pilots: 0,
            tried: HashSet::new(),
            last_search: 0,
            wts,
        }
    }
}

fn c64(v: Complex32) -> Complex64 {
    Complex64::new(f64::from(v.re), f64::from(v.im))
}

impl MiotyRx {
    fn at(&self, i: i64) -> Complex32 {
        self.h
            .get((i - self.base) as usize)
            .copied()
            .unwrap_or_default()
    }
    fn have(&self, a: i64, z: i64) -> bool {
        a >= self.base && z <= self.n
    }

    fn detect(&mut self, w0: i64) {
        let mut x: Vec<Complex32> = (0..1024)
            .map(|i| {
                if i < TMPL_LEN {
                    self.at(w0 + i as i64) * self.tmpl[i].conj()
                } else {
                    Complex32::default()
                }
            })
            .collect();
        fft_plan(1024, false).process(&mut x);
        let pw: Vec<f32> = x.iter().map(|v| v.norm_sqr()).collect();
        let mean = pw.iter().map(|&v| f64::from(v)).sum::<f64>() / 1024.0;
        let mx = pw.iter().copied().fold(0f32, f32::max);
        let thr = ((18.0 * mean) as f32).max(0.1 * mx);
        let tc = w0 + TMPL_LEN as i64 / 2;
        for k in 0..1024usize {
            if pw[k].is_nan() || pw[k] < thr {
                continue;
            }
            if (-12i32..=12).any(|d| d != 0 && pw[(k as i32 + d + 1024) as usize & 1023] > pw[k]) {
                continue;
            }
            let f = (if k < 512 { k as f64 } else { k as f64 - 1024.0 }) * RATE / 1024.0;
            let mut merged = false;
            for c in self.cand.iter_mut() {
                if (c.t - tc).abs() <= 14 * SPSI && (c.f - f).abs() < 300.0 {
                    if pw[k] > c.p {
                        c.t = tc;
                        c.f = f;
                        c.p = pw[k];
                    }
                    merged = true;
                    break;
                }
            }
            if !merged && self.cand.len() < 4096 {
                self.cand.push(Ev {
                    t: tc,
                    f,
                    p: pw[k],
                    used: false,
                });
            }
        }
        let mut i = 0;
        while i < self.cand.len() {
            if self.cand[i].t < tc - 16 * SPSI {
                let e = self.cand.remove(i);
                if self.ev.len() < 20_000 {
                    self.ev.push(e);
                }
                self.pilots += 1;
            } else {
                i += 1;
            }
        }
    }

    /// Matched-filter output of symbol `n` of a burst centred at `tc`, carrier `f`.
    fn sym(&self, tc: f64, f: f64, n: usize) -> Complex64 {
        let tn = tc + (n as f64 + 0.5 - 18.0) * SPS as f64;
        let fl = tn.floor();
        let q = (((tn - fl) * 32.0 + 0.5) as usize).min(31);
        let a = fl as i64 - SPSI;
        let w = 2 * SPS + 1;
        let wts = &self.wts[q * w..q * w + w];
        let om = -2.0 * PI * f / RATE;
        let mut ph = Complex64::from_polar(1.0, om * a as f64);
        let step = Complex64::from_polar(1.0, om);
        let mut acc = Complex64::default();
        for (k, &wt) in wts.iter().enumerate() {
            acc += c64(self.at(a + k as i64)) * ph * f64::from(wt);
            ph *= step;
        }
        acc
    }

    fn pilot_fit(&self, tc: f64, f: f64, pilot: &[u8; 12]) -> (f64, Complex64) {
        let mut acc = Complex64::default();
        for k in 0..12 {
            acc += self.sym(tc, f, 12 + k) * c64(symbol_of(pilot[k], 12 + k)).conj();
        }
        (acc.norm_sqr(), acc / 12.0)
    }

    /// Refines a burst around (tc, f) and writes its 36 soft values (> 0 a one); (signal, noise).
    fn burst(&self, tc: &mut f64, f: &mut f64, pilot: &[u8; 12], soft: &mut [f32]) -> (f64, f64) {
        let (mut bt, mut bf, mut bm) = (*tc, *f, -1.0);
        for dt in (-24..=24).step_by(6) {
            for df in (-150..=150).step_by(30) {
                let m = self
                    .pilot_fit(*tc + f64::from(dt), *f + f64::from(df), pilot)
                    .0;
                if m > bm {
                    bm = m;
                    bt = *tc + f64::from(dt);
                    bf = *f + f64::from(df);
                }
            }
        }
        let (t1, f1) = (bt, bf);
        for dt in -5..=5 {
            for df in (-25..=25).step_by(5) {
                let m = self
                    .pilot_fit(t1 + f64::from(dt), f1 + f64::from(df), pilot)
                    .0;
                if m > bm {
                    bm = m;
                    bt = t1 + f64::from(dt);
                    bf = f1 + f64::from(df);
                }
            }
        }
        *tc = bt;
        *f = bf;
        let mut a1 = Complex64::default();
        let mut a2 = Complex64::default();
        for k in 0..12 {
            let v = self.sym(*tc, *f, 12 + k) * c64(symbol_of(pilot[k], 12 + k)).conj();
            if k < 6 {
                a1 += v;
            } else {
                a2 += v;
            }
        }
        let slope = (a2 * a1.conj()).arg() / 6.0;
        *f += slope * SYM_RATE / (2.0 * PI);
        let hh = self.pilot_fit(*tc, *f, pilot).1;
        let e: f64 = (0..12)
            .map(|k| (self.sym(*tc, *f, 12 + k) - hh * c64(symbol_of(pilot[k], 12 + k))).norm_sqr())
            .sum();
        let sig = hh.norm_sqr();
        let noise = e / 12.0 + 1e-12;
        for n2 in 0..BURST_SYMS {
            let r = self.sym(*tc, *f, n2) * hh.conj() * c64(symbol_of(0, n2)).conj();
            soft[n2] = (-r.re / noise) as f32;
        }
        (sig, noise)
    }

    /// One hypothesis: Ok(Some) decoded, Ok(None) failed, Err(()) not all samples in yet.
    fn decode(&self, pattern: usize, t0: i64, f0: f64, found: i32) -> Result<Option<Frame>, ()> {
        let mut soft = vec![0f32; 24 * BURST_SYMS];
        let mut tcs = [0f64; 24];
        let mut fs = [0f64; 24];
        let (mut sig_sum, mut noise_sum, mut dt_acc, mut df_acc) = (0f64, 0f64, 0f64, 0f64);
        let mut t = 0i64;
        for s in 0..24 {
            if s > 0 {
                t += pattern_time(pattern, s);
            }
            let mut tc = t0 as f64 + (t * SPSI) as f64 + dt_acc;
            let mut f = f0 + f64::from(pattern_carrier(pattern, s)) * CARRIER_STEP + df_acc;
            if !self.have(
                (tc - 21.0 * SPS as f64) as i64,
                (tc + 21.0 * SPS as f64) as i64,
            ) {
                return Err(());
            }
            let (tp, fp) = (tc, f);
            let (sg, nz) = self.burst(
                &mut tc,
                &mut f,
                &PILOT_CORE,
                &mut soft[s * BURST_SYMS..(s + 1) * BURST_SYMS],
            );
            if sg > 4.0 * nz {
                dt_acc += 0.5 * (tc - tp);
                df_acc += 0.5 * (f - fp);
            }
            tcs[s] = tc;
            fs[s] = f;
            sig_sum += sg;
            noise_sum += nz;
        }
        // PHY header first: the first 240 coded bits sit in the same core places whatever the extension length
        let p0 = placement(576);
        let c0: Vec<f32> = (0..240)
            .map(|j| soft[p0[j].s * BURST_SYMS + p0[j].m])
            .collect();
        let hb = viterbi(&c0, 80, false);
        let mut hv = hb[..24].to_vec();
        whiten(&mut hv);
        let (hc, pc, psi) = (
            val(&hv, 0, 8) as u8,
            val(&hv, 8, 8) as u8,
            val(&hv, 16, 8) as usize,
        );
        if crc8(&hv[8..24]) != hc || !(1..=245).contains(&psi) {
            return Ok(None);
        }
        let se = psi.saturating_sub(20);
        let n = 576 + 24 * se;
        soft.resize((24 + se) * BURST_SYMS, 0.0);
        if se > 0 {
            let sc = schedule(pattern, se, hc, pc);
            let base23 = sc[23].t;
            for e in 0..se {
                let mut tc = tcs[23] + (sc[24 + e].t - base23) * SPS as f64;
                let mut f = fs[0] - f64::from(pattern_carrier(pattern, 0)) * CARRIER_STEP
                    + f64::from(sc[24 + e].carrier) * CARRIER_STEP;
                if !self.have(
                    (tc - 21.0 * SPS as f64) as i64,
                    (tc + 21.0 * SPS as f64) as i64,
                ) {
                    return Err(());
                }
                let (sg, nz) = self.burst(
                    &mut tc,
                    &mut f,
                    &PILOT_EXT,
                    &mut soft[(24 + e) * BURST_SYMS..(25 + e) * BURST_SYMS],
                );
                sig_sum += sg;
                noise_sum += nz;
            }
        }
        let pl = placement(n);
        let c: Vec<f32> = (0..n)
            .map(|j| soft[pl[j].s * BURST_SYMS + pl[j].m])
            .collect();
        let l = n / 3;
        let mut u = viterbi(&c, l, true);
        u.truncate(l - 6);
        whiten(&mut u);
        if val(&u, 0, 8) as u8 != hc || val(&u, 8, 8) as u8 != pc {
            return Ok(None);
        }
        let mpdu: Vec<u8> = (0..psi).map(|i| val(&u, 24 + 8 * i, 8) as u8).collect();
        let mmode = val(&u, u.len() - 2, 2);
        let mut chk = Vec::new();
        for &b in &mpdu {
            push_bits(&mut chk, u32::from(b), 8);
        }
        push_bits(&mut chk, mmode, 2);
        if crc8(&chk) != pc {
            return Ok(None);
        }
        Ok(Some(Frame {
            pattern,
            psi,
            mmode,
            mpdu,
            freq_hz: fs[0] - f64::from(pattern_carrier(pattern, 0)) * CARRIER_STEP,
            snr_db: 10.0 * (sig_sum / noise_sum + 1e-12).log10(),
            bursts_found: found,
            at: tcs[0] as i64,
        }))
    }

    fn search(&mut self, fin: bool, out: &mut Vec<Frame>) {
        self.ev.sort_by_key(|e| e.t);
        let span = cum_max() * SPSI;
        let mut cums = [[0i64; 24]; 17];
        for p in 0..17 {
            for s in 1..24 {
                cums[p][s] = cums[p][s - 1] + pattern_time(p, s);
            }
        }
        for ai in 0..self.ev.len() {
            let a = self.ev[ai];
            if a.used {
                continue;
            }
            let (mut best_score, mut bp, mut bt0, mut bf0) = (0, 0usize, 0i64, 0f64);
            let mut incomplete = false;
            for p in 0..17 {
                let cum = &cums[p];
                for s in 0..24 {
                    let t0 = a.t - cum[s] * SPSI;
                    let f0 = a.f - f64::from(pattern_carrier(p, s)) * CARRIER_STEP;
                    if t0 < self.base + 22 * SPSI {
                        continue;
                    }
                    if t0 + cum[23] * SPSI + 24 * SPSI > self.n {
                        if !fin {
                            incomplete = true;
                        }
                        continue;
                    }
                    let mut score = 0;
                    for k in 0..24 {
                        let tk = t0 + cum[k] * SPSI;
                        let fk = f0 + f64::from(pattern_carrier(p, k)) * CARRIER_STEP;
                        let lo = self.ev.partition_point(|e| e.t < tk - 60);
                        if self.ev[lo..]
                            .iter()
                            .take_while(|e| e.t <= tk + 60)
                            .any(|e| !e.used && (e.f - fk).abs() < 200.0)
                        {
                            score += 1;
                        }
                    }
                    if score > best_score {
                        best_score = score;
                        bp = p;
                        bt0 = t0;
                        bf0 = f0;
                    }
                }
            }
            let key =
                ((bp as i64) << 40) ^ ((bt0 / 24) << 12) ^ (bf0 / 100.0 + 2048.0).round() as i64;
            if best_score >= 5 && !self.tried.contains(&key) {
                match self.decode(bp, bt0, bf0, best_score) {
                    Err(()) => continue,
                    Ok(None) => {
                        if self.tried.len() > 100_000 {
                            self.tried.clear();
                        }
                        self.tried.insert(key);
                    }
                    Ok(Some(fr)) => {
                        out.push(fr);
                        let mut cum = 0;
                        for k in 0..24 {
                            if k > 0 {
                                cum += pattern_time(bp, k);
                            }
                            let tk = bt0 + cum * SPSI;
                            let fk = bf0 + f64::from(pattern_carrier(bp, k)) * CARRIER_STEP;
                            for e in self.ev.iter_mut() {
                                if (e.t - tk).abs() <= 60 && (e.f - fk).abs() < 200.0 {
                                    e.used = true;
                                }
                            }
                        }
                        continue;
                    }
                }
            }
            if incomplete && !fin && a.t > self.n - 3 * span {
                continue;
            }
            self.ev[ai].used = true;
        }
        let (n, base) = (self.n, self.base);
        self.ev
            .retain(|e| !(e.used && e.t < n - 3 * span) && e.t >= base + 22 * SPSI);
    }

    fn rows(frames: Vec<Frame>, rows: &mut Vec<Row>) {
        for f in frames {
            let full = f.mpdu.first().is_some_and(|b| b >> 5 & 1 != 0);
            let na = if full { 9 } else { 3 };
            let addr = hex_compact(&f.mpdu[1.min(f.mpdu.len())..f.mpdu.len().min(na)]);
            rows.push(Row {
                proto: "mioty",
                id: format!("{} {addr}", if full { "EUI-64" } else { "short" }),
                kind: format!("uplink {}", pattern_name(f.pattern)),
                detail: describe_mpdu(&f.mpdu),
                hex: hex_compact(&f.mpdu[..f.mpdu.len().min(32)]),
                cfo_hz: f.freq_hz + 12.0 * CARRIER_STEP,
                snr_db: Some(f.snr_db as f32),
            });
        }
    }

    /// Complex samples at RATE.
    pub fn feed(&mut self, x: &[Complex32], rows: &mut Vec<Row>) {
        for &v in x {
            self.h.push(if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Complex32::default()
            });
            self.n += 1;
            if self.n >= self.next {
                self.detect(self.next - TMPL_LEN as i64);
                self.next += SPSI / 2;
            }
        }
        if self.n - self.last_search > (RATE / 2.0) as i64 {
            let mut fr = Vec::new();
            self.search(false, &mut fr);
            Self::rows(fr, rows);
            self.last_search = self.n;
        }
        // keep 20 s: a core frame and an extension of about 30 bytes behind it
        let keep = (20.0 * RATE) as i64;
        if self.n - self.base > keep + RATE as i64 {
            let cut = self.n - keep - self.base;
            self.h.drain(..cut as usize);
            self.base += cut;
        }
    }

    /// End of input: look at what is left.
    pub fn flush(&mut self, rows: &mut Vec<Row>) {
        for c in std::mem::take(&mut self.cand) {
            self.ev.push(c);
            self.pilots += 1;
        }
        let mut fr = Vec::new();
        self.search(true, &mut fr);
        Self::rows(fr, rows);
    }
}
