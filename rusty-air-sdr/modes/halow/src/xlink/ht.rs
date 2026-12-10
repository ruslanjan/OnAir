// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! IEEE 802.11-2020 clause 19 (HT, "802.11n") mixed-format PHY, one spatial stream, 20 MHz, BCC: what wfb-ng and OpenHD
//! transmit. Reads L-SIG and HT-SIG and decodes MCS 0 - 7, long or short guard interval, at 20 Msps. Not decoded (counted as
//! unsupported, never guessed): two or more streams, STBC, LDPC, 40 MHz, greenfield, A-MPDU. Port of core/src/xlink/ht_phy.cpp
//! (the code, scrambler and Viterbi are the HaLow ones, the same clause 17 / 19 BCC).

use crate::halow::mac::crc32;
use crate::halow::phy::{
    conv_encode, depuncture, fft_plan, interleave_j, pilot_polarity, puncture, scrambler_from,
    scrambler_seq, viterbi,
};
use rusty_air_sdr_core::Complex32;
use rustfft::num_complex::Complex64;
use std::f64::consts::PI;

mod demod;

pub const RATE: f64 = 20e6;
const N: usize = 64;
const CP: usize = 16;
const OFF_LSIG: i64 = 128;
const OFF_HTSIG: i64 = 208;
const OFF_HTLTF: i64 = 448;
const OFF_DATA: i64 = 528;
const W: i64 = 80;
const LAG: i64 = 16;
const MIN_RUN: u32 = 24;
const SYNC_WAIT: i64 = 800;
const SEARCH: i64 = 560;
const KEEP: i64 = 1600;
const THRESH: f64 = 0.5;

const LTF: [i8; 53] = [
    1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0, 1, -1,
    -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1,
];
/// S(-26..26): the 12 non-zero carriers, sign of (1 + j)
fn stf(k: i32) -> i8 {
    match k {
        -24 | -16 | -4 | 12 | 16 | 20 | 24 => 1,
        -20 | -12 | -8 | 4 | 8 => -1,
        _ => 0,
    }
}
const PILOT_K: [i32; 4] = [-21, -7, 7, 21];
const PILOT_BASE: [i32; 4] = [1, 1, 1, -1];

fn bin(k: i32) -> usize {
    ((k + N as i32) % N as i32) as usize
}
fn is_pilot(k: i32) -> bool {
    PILOT_K.contains(&k)
}
fn ht_ltf(k: i32) -> i32 {
    match k {
        -28 | -27 => 1,
        27 | 28 => -1,
        _ => i32::from(LTF[(k + 26) as usize]),
    }
}
fn legacy_data() -> Vec<i32> {
    (-26..=26).filter(|&k| k != 0 && !is_pilot(k)).collect()
}
fn ht_data() -> Vec<i32> {
    (-28..=28).filter(|&k| k != 0 && !is_pilot(k)).collect()
}

#[derive(Clone, Copy, Debug)]
pub struct Mcs {
    pub bpsc: usize,
    pub dbps: usize,
    /// (num, den) of the code rate
    pub rate: (u32, u32),
}

/// MCS 0 - 7, table 19-27.
pub fn mcs_params(mcs: usize) -> Mcs {
    const T: [(usize, usize, (u32, u32)); 8] = [
        (1, 26, (1, 2)),
        (2, 52, (1, 2)),
        (2, 78, (3, 4)),
        (4, 104, (1, 2)),
        (4, 156, (3, 4)),
        (6, 208, (2, 3)),
        (6, 234, (3, 4)),
        (6, 260, (5, 6)),
    ];
    let t = T[mcs & 7];
    Mcs {
        bpsc: t.0,
        dbps: t.1,
        rate: t.2,
    }
}

fn il(k: usize, bpsc: usize) -> usize {
    interleave_j(13, 4 * bpsc, 52 * bpsc, bpsc, k)
}

/// HT-SIG CRC over bits 0 .. 33 (c7 as the top bit).
pub fn ht_sig_crc(bits: &[u8]) -> u8 {
    let mut c: u32 = 0xFF;
    for &b in bits.iter().take(34) {
        let fb = (c >> 7 & 1) ^ u32::from(b & 1);
        c = (c << 1) & 0xFF;
        if fb != 0 {
            c ^= 0x07;
        }
    }
    (!c & 0xFF) as u8
}

fn axis_level(bits: usize, n: usize) -> i32 {
    match n {
        1 => {
            if bits != 0 {
                1
            } else {
                -1
            }
        }
        2 => [-3, -1, 3, 1][bits],
        _ => [-7, -5, -1, -3, 7, 5, 1, 3][bits & 7],
    }
}
fn const_k(bpsc: usize) -> f32 {
    match bpsc {
        1 => 1.0,
        2 => 1.0 / 2f32.sqrt(),
        4 => 1.0 / 10f32.sqrt(),
        _ => 1.0 / 42f32.sqrt(),
    }
}
fn map_bits(b: &[u8], bpsc: usize) -> Complex32 {
    if bpsc == 1 {
        return Complex32::new(if b[0] != 0 { 1.0 } else { -1.0 }, 0.0);
    }
    let n = bpsc / 2;
    let (mut i, mut q) = (0, 0);
    for k in 0..n {
        i = i << 1 | b[k] as usize;
        q = q << 1 | b[n + k] as usize;
    }
    Complex32::new(axis_level(i, n) as f32, axis_level(q, n) as f32) * const_k(bpsc)
}
fn soft_axis(y: f32, n: usize, w: f32, out: &mut [f32]) {
    for b in 0..n {
        let (mut d0, mut d1) = (1e30f32, 1e30f32);
        for v in 0..1usize << n {
            let l = axis_level(v, n) as f32;
            let d = (y - l) * (y - l);
            if v >> (n - 1 - b) & 1 != 0 {
                d1 = d1.min(d);
            } else {
                d0 = d0.min(d);
            }
        }
        out[b] = (d0 - d1) * w;
    }
}

fn ifft_scaled(mut x: Vec<Complex32>, used: f32) -> Vec<Complex32> {
    fft_plan(N, true).process(&mut x);
    let s = 1.0 / used.sqrt();
    x.iter_mut().for_each(|v| *v *= s);
    x
}
fn put_cp(out: &mut Vec<Complex32>, t: &[Complex32], cp: usize) {
    out.extend_from_slice(&t[N - cp..]);
    out.extend_from_slice(t);
}
fn put_legacy_bpsk(out: &mut Vec<Complex32>, coded48: &[u8], pol: i32, quad: bool) {
    let mut x = vec![Complex32::default(); N];
    let dc = legacy_data();
    for k in 0..48 {
        let j = 3 * (k % 16) + k / 16;
        let v = if coded48[k] != 0 { 1.0 } else { -1.0 };
        x[bin(dc[j])] = if quad {
            Complex32::new(0.0, v)
        } else {
            Complex32::new(v, 0.0)
        };
    }
    for i in 0..4 {
        x[bin(PILOT_K[i])] = Complex32::new((PILOT_BASE[i] * pol) as f32, 0.0);
    }
    put_cp(out, &ifft_scaled(x, 52.0), CP);
}
fn ltf_symbol() -> Vec<Complex32> {
    let mut x = vec![Complex32::default(); N];
    for k in -26..=26 {
        x[bin(k)] = Complex32::new(f32::from(LTF[(k + 26) as usize]), 0.0);
    }
    ifft_scaled(x, 52.0)
}
fn stf_symbol(used: f32) -> Vec<Complex32> {
    let sc = (13.0f32 / 6.0).sqrt();
    let mut x = vec![Complex32::default(); N];
    for k in -26..=26 {
        let s = f32::from(stf(k)) * sc;
        x[bin(k)] = Complex32::new(s, s);
    }
    ifft_scaled(x, used)
}

/// A whole HT-mixed PPDU at 20 Msps (`mpdu` includes its FCS).
pub fn ht_ppdu(mpdu: &[u8], mcs: usize, sgi: bool, seed: u8) -> Vec<Complex32> {
    let m = mcs_params(mcs);
    let len = mpdu.len();
    let nsym = (8 * len + 16 + 6).div_ceil(m.dbps);
    let mut out = Vec::new();
    let st = stf_symbol(52.0);
    for i in 0..160 {
        out.push(st[i % N]);
    }
    let lt = ltf_symbol();
    out.extend_from_slice(&lt[32..]);
    out.extend_from_slice(&lt);
    out.extend_from_slice(&lt);
    let tx_us10 = 200 + 80 + 40 + 40 + nsym * if sgi { 36 } else { 40 };
    let l_len = (tx_us10 - 200).div_ceil(40) * 3 - 3;
    let mut sig = vec![1u8, 1, 0, 1, 0];
    sig.extend((0..12).map(|i| (l_len >> i & 1) as u8));
    let par = sig.iter().fold(0, |a, b| a ^ b);
    sig.push(par);
    sig.extend([0; 6]);
    put_legacy_bpsk(&mut out, &conv_encode(&sig), pilot_polarity(0), false);
    let mut h: Vec<u8> = (0..7).map(|i| (mcs >> i & 1) as u8).collect();
    h.push(0);
    h.extend((0..16).map(|i| (len >> i & 1) as u8));
    h.extend([1, 1, 1, 0, 0, 0, 0, u8::from(sgi), 0, 0]);
    let crc = ht_sig_crc(&h);
    h.extend((0..8).rev().map(|i| crc >> i & 1));
    h.extend([0; 6]);
    let hc = conv_encode(&h);
    put_legacy_bpsk(&mut out, &hc[..48], pilot_polarity(1), true);
    put_legacy_bpsk(&mut out, &hc[48..], pilot_polarity(2), true);
    put_cp(&mut out, &stf_symbol(56.0), CP);
    let mut l = vec![Complex32::default(); N];
    for k in -28..=28 {
        if k != 0 {
            l[bin(k)] = Complex32::new(ht_ltf(k) as f32, 0.0);
        }
    }
    put_cp(&mut out, &ifft_scaled(l, 56.0), CP);
    let mut d = vec![0u8; 16];
    for &b in mpdu {
        d.extend((0..8).map(|k| b >> k & 1));
    }
    let tail_at = d.len();
    d.resize(nsym * m.dbps, 0);
    let sc = scrambler_seq(if seed != 0 { seed } else { 0x5D }, d.len());
    d.iter_mut().zip(sc).for_each(|(a, b)| *a ^= b);
    d[tail_at..tail_at + 6].iter_mut().for_each(|v| *v = 0);
    let coded = puncture(&conv_encode(&d), m.rate.0, m.rate.1);
    let ncbps = 52 * m.bpsc;
    let dk = ht_data();
    let mut ilv = vec![0u8; ncbps];
    for s in 0..nsym {
        for k in 0..ncbps {
            ilv[il(k, m.bpsc)] = coded[s * ncbps + k];
        }
        let mut x = vec![Complex32::default(); N];
        for c in 0..52 {
            x[bin(dk[c])] = map_bits(&ilv[c * m.bpsc..], m.bpsc);
        }
        let pol = pilot_polarity(s + 3);
        for i in 0..4 {
            x[bin(PILOT_K[i])] = Complex32::new((PILOT_BASE[i] * pol) as f32, 0.0);
        }
        put_cp(&mut out, &ifft_scaled(x, 56.0), if sgi { 8 } else { CP });
    }
    out
}

#[derive(Clone, Debug, Default)]
pub struct HtInfo {
    pub mcs: usize,
    pub short_gi: bool,
    /// PSDU octets, FCS included
    pub length: usize,
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub rssi_db: f32,
    pub at: i64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct HtStats {
    pub triggers: u64,
    pub no_sync: u64,
    pub non_ht: u64,
    pub sig_bad: u64,
    pub unsupported: u64,
    pub frames_ok: u64,
    pub frames_bad: u64,
}

/// One frame: the MPDU without its FCS.
pub struct HtFrame {
    pub mpdu: Vec<u8>,
    pub info: HtInfo,
}

pub struct HtRx {
    pub st: HtStats,
    b: Vec<Complex32>,
    base: i64,
    n: i64,
    c: Complex64,
    p: f64,
    run: u32,
    best_m: f64,
    floor_p: f64,
    best_c: Complex64,
    trig: i64,
    skip_until: i64,
    cfo_coarse: f64,
    pending: bool,
    pd: i64,
    pend: i64,
    pcfo: f64,
    pmcs: usize,
    plen: usize,
    pnsym: usize,
    psgi: bool,
    h: Vec<Complex32>,
    havg: f32,
    ltf: Vec<Complex32>,
    since_resum: u32,
}

impl Default for HtRx {
    fn default() -> Self {
        Self::new()
    }
}

impl HtRx {
    pub fn new() -> Self {
        HtRx {
            st: HtStats::default(),
            b: Vec::new(),
            base: 0,
            n: 0,
            c: Complex64::default(),
            p: 0.0,
            run: 0,
            best_m: 0.0,
            floor_p: 1e30,
            best_c: Complex64::default(),
            trig: -1,
            skip_until: 0,
            cfo_coarse: 0.0,
            pending: false,
            pd: 0,
            pend: 0,
            pcfo: 0.0,
            pmcs: 0,
            plen: 0,
            pnsym: 0,
            psgi: false,
            h: Vec::new(),
            havg: 1.0,
            ltf: ltf_symbol(),
            since_resum: 0,
        }
    }

    pub fn reset(&mut self) {
        let st = self.st;
        *self = Self::new();
        self.st = st;
    }

    fn at(&self, i: i64) -> Complex32 {
        self.b
            .get((i - self.base) as usize)
            .copied()
            .unwrap_or_default()
    }

    fn rot(&self, i: i64, f: f64, r: i64) -> Complex32 {
        let a = -2.0 * PI * f * (i - r) as f64 / RATE;
        let v = self.at(i);
        let w = Complex64::new(f64::from(v.re), f64::from(v.im)) * Complex64::from_polar(1.0, a);
        Complex32::new(w.re as f32, w.im as f32)
    }

    fn carriers(&self, s: i64, f: f64, r: i64, edge: i32) -> Vec<Complex32> {
        let mut t: Vec<Complex32> = (0..N as i64).map(|i| self.rot(s + i, f, r)).collect();
        fft_plan(N, false).process(&mut t);
        (-edge..=edge).map(|k| t[bin(k)]).collect()
    }

    fn c64(v: Complex32) -> Complex64 {
        Complex64::new(f64::from(v.re), f64::from(v.im))
    }

    /// 20 Msps, any block size.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<HtFrame>) {
        for &v in x {
            let v = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Complex32::default()
            };
            self.feed_one(v);
            if (self.trig >= 0 && self.n >= self.trig + SYNC_WAIT)
                || (self.pending && self.n >= self.pend + 4)
            {
                self.step(out);
            }
        }
        let mut keep = self.n - KEEP;
        if self.trig >= 0 {
            keep = keep.min(self.trig - 300);
        }
        if self.pending {
            keep = keep.min(self.pd - 400);
        }
        if keep - self.base > 1 << 17 {
            self.b.drain(..(keep - self.base) as usize);
            self.base = keep;
        }
    }
}
