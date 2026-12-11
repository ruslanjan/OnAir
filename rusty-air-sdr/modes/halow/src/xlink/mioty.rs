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
use rusty_air_sdr_core::Complex32;
use rustfft::num_complex::Complex64;
use std::collections::HashSet;
use std::f64::consts::PI;

mod demod;
mod patterns;
mod tx;

use patterns::*;
pub use tx::*;

pub const SYM_RATE: f64 = 2380.371;
pub const CARRIER_STEP: f64 = 2380.371;
pub const SPS: usize = 48;
pub const RATE: f64 = SYM_RATE * SPS as f64;
const BURST_SYMS: usize = 36;
const TMPL_LEN: usize = 13 * SPS;
const SPSI: i64 = SPS as i64;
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
