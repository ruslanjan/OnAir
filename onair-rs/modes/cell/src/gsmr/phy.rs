// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GSM-R (GSM downlink) physical layer of the broadcast control channel, written from 3GPP TS 45.001 / 45.002 / 45.003 /
//! 45.004: channel coding, burst formats, GMSK modulation (the test signal), FCCH search, and a maximum-likelihood
//! (max-log BCJR) equaliser. Bits are u8 0/1; soft values are LLRs, positive = bit 0 more likely. Streams are complex
//! baseband at four samples per symbol (1083.333 kHz) unless stated.

use crate::dsp::{Resampler, mix_down};
use onair_core::Complex32;
use std::f64::consts::PI;
use std::sync::LazyLock;

pub type Bits = Vec<u8>;

pub const SYMBOL_RATE: f64 = 1_625_000.0 / 6.0;
pub const SPS: usize = 4;
pub const STREAM_RATE: f64 = SYMBOL_RATE * SPS as f64;
pub const BURST_SYMS: usize = 148;
pub const FRAME_SAMPLES: usize = 5000;

pub const SYNC: [u8; 64] = [
    1, 0, 1, 1, 1, 0, 0, 1, 0, 1, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1,
    0, 0, 1, 0, 1, 1, 0, 1, 0, 1, 0, 0, 0, 1, 0, 1, 0, 1, 1, 1, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1,
];
pub const TSC: [[u8; 26]; 8] = [
    [
        0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1,
    ],
    [
        0, 0, 1, 0, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1,
    ],
    [
        0, 1, 0, 0, 0, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 0, 0, 1, 0, 0, 0, 0, 1, 1, 1, 0,
    ],
    [
        0, 1, 0, 0, 0, 1, 1, 1, 1, 0, 1, 1, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 1, 0,
    ],
    [
        0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1,
    ],
    [
        0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 1, 1, 1, 0, 1, 0,
    ],
    [
        1, 0, 1, 0, 0, 1, 1, 1, 1, 1, 0, 1, 1, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 1, 1, 1,
    ],
    [
        1, 1, 1, 0, 1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 0, 1, 1, 1, 1, 0, 0,
    ],
];
pub const DUMMY: [u8; 148] = [
    0, 0, 0, 1, 1, 1, 1, 1, 0, 1, 1, 0, 1, 1, 1, 0, 1, 1, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 0, 0, 1,
    1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0, 1, 1,
    1, 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0, 1, 0, 1, 0, 1, 1, 1, 0, 1, 0, 0, 1,
    0, 1, 0, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1, 1, 1, 0, 1, 0, 0, 1, 1, 1, 1, 1, 0,
    0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 0, 0, 0,
];

// ---------------------------------------------------------------- channel coding

fn crc_rem(d: &[u8], poly: u64, w: u32) -> u64 {
    let mask = if w == 64 { u64::MAX } else { (1u64 << w) - 1 };
    let top = 1u64 << (w - 1);
    let mut r = 0u64;
    for &b in d {
        let fb = ((r & top) != 0) != (b != 0);
        r = (r << 1) & mask;
        if fb {
            r ^= poly;
        }
    }
    r
}

const FIRE_POLY: u64 = 0x00_0482_0009; // D^40 + D^26 + D^23 + D^17 + D^3 + 1
const SCH_POLY: u64 = 0x175; // D^10 + D^8 + D^6 + D^5 + D^4 + D^2 + 1

fn parity_bits(rem: u64, w: u32) -> Bits {
    (0..w)
        .map(|i| (((rem >> (w - 1 - i)) & 1) ^ 1) as u8)
        .collect()
}

pub fn fire_parity(d184: &[u8]) -> Bits {
    parity_bits(crc_rem(&d184[..184], FIRE_POLY, 40), 40)
}
pub fn sch_parity(d25: &[u8]) -> Bits {
    parity_bits(crc_rem(&d25[..25], SCH_POLY, 10), 10)
}

#[inline]
fn conv_out(s: usize, u: usize) -> (usize, usize) {
    let a = (s >> 2) & 1;
    let b = (s >> 3) & 1;
    (u ^ a ^ b, u ^ (s & 1) ^ a ^ b)
}

/// Rate 1/2, K = 5 (G0 = 1 + D^3 + D^4, G1 = 1 + D + D^3 + D^4), from state 0.
pub fn conv_encode(u: &[u8]) -> Bits {
    let mut c = Vec::with_capacity(u.len() * 2);
    let mut s = 0usize;
    for &b in u {
        let (c0, c1) = conv_out(s, b as usize);
        c.push(c0 as u8);
        c.push(c1 as u8);
        s = ((s << 1) | b as usize) & 15;
    }
    c
}

/// Soft Viterbi; `llr` holds 2 * nu values; the encoder ends in state 0.
pub fn conv_decode(llr: &[f32], nu: usize) -> Bits {
    const NEG: f32 = -1e30;
    let mut pm = [NEG; 16];
    pm[0] = 0.0;
    let mut from = vec![0u8; nu * 16];
    for k in 0..nu {
        let mut nx = [NEG; 16];
        let (l0, l1) = (llr[2 * k], llr[2 * k + 1]);
        for s in 0..16 {
            if pm[s] <= NEG {
                continue;
            }
            for u in 0..2 {
                let (c0, c1) = conv_out(s, u);
                let m = pm[s]
                    + if c0 != 0 { -l0 } else { l0 } * 0.5
                    + if c1 != 0 { -l1 } else { l1 } * 0.5;
                let ns = ((s << 1) | u) & 15;
                if m > nx[ns] {
                    nx[ns] = m;
                    from[k * 16 + ns] = (s >> 3) as u8;
                }
            }
        }
        pm = nx;
    }
    let mut u = vec![0u8; nu];
    let mut s = 0usize;
    for k in (0..nu).rev() {
        u[k] = (s & 1) as u8;
        s = (s >> 1) | ((from[k * 16 + s] as usize) << 3);
    }
    u
}

/// A 23-octet layer 2 frame -> 456 coded bits (octets least significant bit first).
pub fn xcch_encode(msg: &[u8; 23]) -> Bits {
    let mut u: Bits = (0..184).map(|i| (msg[i >> 3] >> (i & 7)) & 1).collect();
    let p = fire_parity(&u);
    u.extend_from_slice(&p);
    u.extend_from_slice(&[0; 4]);
    conv_encode(&u)
}

/// 45.003 4.1.4: coded bit k goes to burst k mod 4, position 2 * ((49 k) mod 57) + ((k mod 8) div 4).
#[inline]
fn ileave_pos(k: usize) -> usize {
    2 * ((49 * k) % 57) + ((k % 8) / 4)
}

pub fn xcch_interleave(c: &[u8]) -> [Bits; 4] {
    let mut out = [
        vec![0u8; 114],
        vec![0u8; 114],
        vec![0u8; 114],
        vec![0u8; 114],
    ];
    for k in 0..456 {
        out[k % 4][ileave_pos(k)] = c[k];
    }
    out
}

pub fn xcch_deinterleave(b: &[[f32; 114]; 4]) -> [f32; 456] {
    let mut l = [0f32; 456];
    for (k, v) in l.iter_mut().enumerate() {
        *v = b[k % 4][ileave_pos(k)];
    }
    l
}

pub fn xcch_decode(llr: &[f32; 456]) -> Option<[u8; 23]> {
    let u = conv_decode(llr, 228);
    if u[224..228].iter().any(|&b| b != 0) {
        return None;
    }
    if fire_parity(&u) != u[184..224] {
        return None;
    }
    let mut m = [0u8; 23];
    for i in 0..184 {
        if u[i] != 0 {
            m[i >> 3] |= 1 << (i & 7);
        }
    }
    Some(m)
}

pub fn frame_from_sch(t1: u32, t2: u32, t3: u32) -> u32 {
    let d = ((t3 as i64 - t2 as i64) % 26 + 26) % 26;
    (51 * d as u32) + t3 + 51 * 26 * t1
}

pub fn sch_encode(bsic: u32, fn_: u32) -> Bits {
    let t1 = fn_ / (26 * 51);
    let t2 = fn_ % 26;
    let t3 = fn_ % 51;
    let t3p = (t3.max(1) - 1) / 10;
    let sb = [
        ((bsic << 2) | (t1 >> 9)) as u8,
        (t1 >> 1) as u8,
        (((t1 & 1) << 7) | (t2 << 2) | (t3p >> 1)) as u8,
        (t3p & 1) as u8,
    ];
    let mut d: Bits = (0..25).map(|i| (sb[i >> 3] >> (i & 7)) & 1).collect();
    let p = sch_parity(&d);
    d.extend_from_slice(&p);
    d.extend_from_slice(&[0; 4]);
    conv_encode(&d)
}

/// The SCH: (BSIC, frame number) when the check passes.
pub fn sch_decode(llr78: &[f32; 78]) -> Option<(u32, u32)> {
    let u = conv_decode(llr78, 39);
    if u[35..39].iter().any(|&b| b != 0) || sch_parity(&u) != u[25..35] {
        return None;
    }
    let mut sb = [0u32; 4];
    for i in 0..25 {
        if u[i] != 0 {
            sb[i >> 3] |= 1 << (i & 7);
        }
    }
    let t1 = ((sb[0] & 3) << 9) | (sb[1] << 1) | (sb[2] >> 7);
    let t2 = (sb[2] >> 2) & 31;
    let t3p = ((sb[2] & 3) << 1) | (sb[3] & 1);
    if t3p > 4 || t2 > 25 {
        return None;
    }
    Some((sb[0] >> 2, frame_from_sch(t1, t2, 10 * t3p + 1)))
}

// ---------------------------------------------------------------- bursts

pub fn normal_burst(d: &[u8], tsc: usize, stealing: u8) -> Bits {
    let mut b = vec![0u8; 3];
    b.extend_from_slice(&d[..57]);
    b.push(stealing);
    b.extend_from_slice(&TSC[tsc & 7]);
    b.push(stealing);
    b.extend_from_slice(&d[57..114]);
    b.extend_from_slice(&[0; 3]);
    b
}

pub fn sync_burst(c: &[u8]) -> Bits {
    let mut b = vec![0u8; 3];
    b.extend_from_slice(&c[..39]);
    b.extend_from_slice(&SYNC);
    b.extend_from_slice(&c[39..78]);
    b.extend_from_slice(&[0; 3]);
    b
}

// ---------------------------------------------------------------- modulation

const QPER: usize = 256;
const QHALF: usize = 4;

static QTAB: LazyLock<Vec<f64>> = LazyLock::new(|| {
    let sigma = 2f64.ln().sqrt() / (2.0 * PI * 0.3);
    let n = 2 * QHALF * QPER + 1;
    let phi = |x: f64| 0.5 * erfc(-x / 2f64.sqrt());
    let mut q = vec![0f64; n];
    let (mut acc, mut prev) = (0.0, 0.0);
    for (i, v) in q.iter_mut().enumerate() {
        let tt = i as f64 / QPER as f64 - QHALF as f64;
        let g = phi((tt + 0.5) / sigma) - phi((tt - 0.5) / sigma);
        if i > 0 {
            acc += 0.5 * (g + prev) / QPER as f64;
        }
        prev = g;
        *v = acc;
    }
    q.iter_mut().for_each(|v| *v /= acc);
    q
});

/// Complementary error function (Numerical Recipes erfcc, relative error < 1.2e-7).
fn erfc(x: f64) -> f64 {
    let z = x.abs();
    let t = 1.0 / (1.0 + 0.5 * z);
    let r = t
        * (-z * z - 1.265_512_23
            + t * (1.000_023_68
                + t * (0.374_091_96
                    + t * (0.096_784_18
                        + t * (-0.186_288_06
                            + t * (0.278_868_07
                                + t * (-1.135_203_98
                                    + t * (1.488_515_87
                                        + t * (-0.822_152_23 + t * 0.170_872_77)))))))))
            .exp();
    if x >= 0.0 { r } else { 2.0 - r }
}

fn q_pulse(t: f64) -> f64 {
    if t <= -(QHALF as f64) {
        return 0.0;
    }
    if t >= QHALF as f64 {
        return 1.0;
    }
    let tab = &*QTAB;
    let p = (t + QHALF as f64) * QPER as f64;
    let i = (p as usize).min(tab.len() - 2);
    let f = p - i as f64;
    tab[i] + f * (tab[i + 1] - tab[i])
}

/// GMSK, BT = 0.3, differential encoding of 45.004. Output at `sps` samples per symbol over nb + 4 symbols: the first
/// sample is 2 symbols before the burst's first symbol. Amplitude 1 with raised-cosine ramps outside the burst.
pub fn gmsk_burst(bits: &[u8], sps: usize) -> Vec<Complex32> {
    let nb = bits.len();
    let mut alpha = vec![0f64; nb];
    let mut prev = 0u8;
    for i in 0..nb {
        alpha[i] = 1.0 - 2.0 * (bits[i] ^ prev) as f64;
        prev = bits[i];
    }
    let mut cum = vec![0f64; nb + 1];
    for i in 0..nb {
        cum[i + 1] = cum[i] + alpha[i];
    }
    let total = (nb + 4) * sps;
    let ramp = 2.0 * sps as f64;
    (0..total)
        .map(|n| {
            let t = (n as f64 - 2.0 * sps as f64) / sps as f64;
            let lo = ((t - 4.5).floor() as i64).max(0) as usize;
            let hi = ((t + 3.5).ceil() as i64).min(nb as i64 - 1);
            let mut ph = cum[lo.min(nb)];
            if hi >= 0 {
                for i in lo..=hi as usize {
                    ph += alpha[i] * q_pulse(t - (i as f64 + 0.5));
                }
            }
            ph *= PI / 2.0;
            let nn = n as f64 - 2.0 * sps as f64;
            let end = nb as f64 * sps as f64;
            let mut w = 1.0;
            if nn < 0.0 {
                w = 0.5 * (1.0 - (PI * (nn + ramp) / ramp).cos());
            } else if nn >= end {
                w = 0.5 * (1.0 + (PI * (nn - end) / ramp).cos());
            }
            if nn < -ramp || nn >= end + ramp {
                w = 0.0;
            }
            Complex32::new((w * ph.cos()) as f32, (w * ph.sin()) as f32)
        })
        .collect()
}

// ---------------------------------------------------------------- reception

/// Down-converts and decimates x[start, start + count) to one 200 kHz channel at STREAM_RATE, mixed down by shift_hz.
pub fn channelize(
    x: &[Complex32],
    fs: f64,
    shift_hz: f64,
    start: usize,
    count: usize,
) -> Vec<Complex32> {
    let n = x.len();
    if start >= n || fs <= 0.0 {
        return Vec::new();
    }
    let count = count.min(n - start);
    let d1 = ((fs / 1.2e6).floor() as usize).max(1);
    let fs1 = fs / d1 as f64;
    let s1: Vec<Complex32> = if d1 == 1 {
        let mut v = x[start..start + count].to_vec();
        mix_down(&mut v, shift_hz, fs, start as f64);
        v
    } else {
        let m = 16 * d1 + 1;
        let fc = 0.5 * 0.55 / d1 as f64;
        let mut h: Vec<f32> = (0..m)
            .map(|i| {
                let t = i as f64 - (m - 1) as f64 / 2.0;
                let a = 2.0 * fc * t;
                let s = if a.abs() < 1e-9 {
                    1.0
                } else {
                    (PI * a).sin() / (PI * a)
                };
                let u = 2.0 * i as f64 / (m - 1) as f64 - 1.0;
                (s * (0.42 + 0.5 * (PI * u).cos() + 0.08 * (2.0 * PI * u).cos())) as f32
            })
            .collect();
        let sum: f32 = h.iter().sum();
        h.iter_mut().for_each(|v| *v /= sum);
        let n_out = count / d1;
        let mut s1 = vec![Complex32::new(0.0, 0.0); n_out];
        const CHUNK: usize = 1 << 16;
        let mut o0 = 0;
        while o0 < n_out {
            let no = CHUNK.min(n_out - o0);
            let i0 = start + o0 * d1;
            let len = (no * d1 + m).min(n - i0);
            let mut mix = x[i0..i0 + len].to_vec();
            mix_down(&mut mix, shift_hz, fs, i0 as f64);
            for k in 0..no {
                let p = &mix[k * d1..];
                let mm = m.min(len - k * d1);
                let mut acc = Complex32::new(0.0, 0.0);
                for i in 0..mm {
                    acc += p[i] * h[i];
                }
                s1[o0 + k] = acc;
            }
            o0 += no;
        }
        s1
    };
    let n_out2 = (s1.len() as f64 * STREAM_RATE / fs1).floor() as i64 - 8;
    if s1.len() < 64 || n_out2 <= 0 {
        return Vec::new();
    }
    let rs = Resampler::new((0.5 * 270e3 / fs1).min(0.5), 0);
    let mut out = vec![Complex32::new(0.0, 0.0); n_out2 as usize];
    rs.run(&s1, 0.0, fs1 / STREAM_RATE, &mut out);
    out
}

#[derive(Clone, Copy, Debug, Default)]
pub struct FcchHit {
    pub center: f64,
    pub freq_err_hz: f64,
    pub coherence: f32,
}

fn rem2pi(a: f64) -> f64 {
    a - 2.0 * PI * (a / (2.0 * PI)).round()
}

/// The frequency correction bursts in a stream: a tone a quarter of the symbol rate above the carrier.
pub fn find_fcch(x: &[Complex32]) -> Vec<FcchHit> {
    let n = x.len();
    const W: usize = 128 * SPS;
    let mut hits = Vec::new();
    if n < W * 3 {
        return hits;
    }
    let w0 = PI / 2.0;
    let mut d = vec![(0f64, 0f64); n];
    for i in SPS..n {
        let p = x[i] * x[i - SPS].conj();
        d[i] = (p.re as f64, p.im as f64);
    }
    let absd = |v: (f64, f64)| (v.0 * v.0 + v.1 * v.1).sqrt();
    let (mut s, mut a) = ((0.0, 0.0), 0.0);
    for i in 1..=W {
        s.0 += d[i].0;
        s.1 += d[i].1;
        a += absd(d[i]);
    }
    let (mut i0r, mut lastr, mut peak) = (-1i64, -1i64, 0f64);
    let mut coh_run: Vec<f32> = Vec::new();
    let flush = |i0r: &mut i64,
                 lastr: &mut i64,
                 peak: &mut f64,
                 coh_run: &mut Vec<f32>,
                 hits: &mut Vec<FcchHit>| {
        if *i0r >= 0 && *lastr - *i0r >= 60 && *peak > 0.6 {
            let (mut lo, mut hi) = (-1i64, -1i64);
            for (k, &c) in coh_run.iter().enumerate() {
                if c as f64 >= 0.85 * *peak {
                    if lo < 0 {
                        lo = k as i64;
                    }
                    hi = k as i64;
                }
            }
            if lo >= 0 {
                let mid = *i0r + (lo + hi) / 2;
                let center = mid as f64 + W as f64 / 2.0;
                let mut acc = (0.0, 0.0);
                for i in (center as i64 - 200)..(center as i64 + 200) {
                    if i >= SPS as i64 && (i as usize) < n {
                        acc.0 += d[i as usize].0;
                        acc.1 += d[i as usize].1;
                    }
                }
                hits.push(FcchHit {
                    center,
                    freq_err_hz: rem2pi(acc.1.atan2(acc.0) - w0) * STREAM_RATE
                        / (2.0 * PI * SPS as f64),
                    coherence: *peak as f32,
                });
            }
        }
        *i0r = -1;
        *lastr = -1;
        *peak = 0.0;
        coh_run.clear();
    };
    let mut i0 = 0usize;
    while i0 + W + 1 < n {
        if i0 > 0 {
            s.0 += d[i0 + W].0 - d[i0].0;
            s.1 += d[i0 + W].1 - d[i0].1;
            a += absd(d[i0 + W]) - absd(d[i0]);
        }
        let coh = if a > 1e-9 {
            (s.0 * s.0 + s.1 * s.1).sqrt() / a
        } else {
            0.0
        };
        let dw = rem2pi(s.1.atan2(s.0) - w0);
        if coh > 0.55 && dw.abs() < 1.5 {
            if i0r < 0 {
                i0r = i0 as i64;
            }
            lastr = i0 as i64;
            peak = peak.max(coh);
            if coh_run.len() < 1 << 16 {
                coh_run.push(coh as f32);
            }
        } else if i0r >= 0 {
            flush(&mut i0r, &mut lastr, &mut peak, &mut coh_run, &mut hits);
        }
        if i0.is_multiple_of(4096) {
            s = (0.0, 0.0);
            a = 0.0;
            for i in 1..=W {
                s.0 += d[i0 + i].0;
                s.1 += d[i0 + i].1;
                a += absd(d[i0 + i]);
            }
        }
        i0 += 1;
    }
    flush(&mut i0r, &mut lastr, &mut peak, &mut coh_run, &mut hits);
    // The lag-product estimate above is biased by the noise's own correlation at that lag (the channel filter makes
    // the noise coloured): refine each hit with a tone fit (maximum of |sum x e^-jwn|) over the middle of the burst.
    for h in hits.iter_mut() {
        h.freq_err_hz = refine_tone(x, h.center, h.freq_err_hz);
    }
    let mut m: Vec<FcchHit> = Vec::new();
    for h in hits {
        match m.last_mut() {
            Some(l) if h.center - l.center < (4 * SPS * 100) as f64 => {
                if h.coherence > l.coherence {
                    *l = h;
                }
            }
            _ => m.push(h),
        }
    }
    m
}

fn refine_tone(x: &[Complex32], center: f64, coarse_hz: f64) -> f64 {
    let a = center as i64 - 200;
    let b = center as i64 + 200;
    if a < 0 || b as usize > x.len() {
        return coarse_hz;
    }
    let seg = &x[a as usize..b as usize];
    let tone = SYMBOL_RATE / 4.0;
    let power = |df: f64| {
        let w = 2.0 * PI * (tone + coarse_hz + df) / STREAM_RATE;
        let st = Complex32::new(w.cos() as f32, -(w.sin() as f32));
        let mut r = Complex32::new(1.0, 0.0);
        let mut acc = Complex32::new(0.0, 0.0);
        for (k, &v) in seg.iter().enumerate() {
            acc += v * r;
            r *= st;
            if k % 64 == 63 {
                let ph = -w * (k + 1) as f64;
                r = Complex32::new(ph.cos() as f32, ph.sin() as f32);
            }
        }
        acc.norm_sqr() as f64
    };
    const STEP: f64 = 40.0;
    let (mut best, mut bi) = (-1.0, 0i32);
    let p: Vec<f64> = (-20..=20).map(|i| power(i as f64 * STEP)).collect();
    for (i, &v) in p.iter().enumerate() {
        if v > best {
            best = v;
            bi = i as i32;
        }
    }
    let mut df = (bi - 20) as f64 * STEP;
    if bi > 0 && (bi as usize) < p.len() - 1 {
        let (l, c, r) = (p[bi as usize - 1], p[bi as usize], p[bi as usize + 1]);
        let den = l - 2.0 * c + r;
        if den < 0.0 {
            df += 0.5 * (l - r) / den * STEP;
        }
    }
    coarse_hz + df
}

const L: usize = 5;

#[inline]
fn derot(v: Complex32, k: usize) -> Complex32 {
    match k & 3 {
        0 => v,
        1 => Complex32::new(v.im, -v.re),
        2 => -v,
        _ => Complex32::new(-v.im, v.re),
    }
}

fn invert5(m: &[[f64; L]; L]) -> Option<[[f64; L]; L]> {
    let mut a = [[0f64; 2 * L]; L];
    for i in 0..L {
        for j in 0..L {
            a[i][j] = m[i][j];
        }
        a[i][L + i] = 1.0;
    }
    for c in 0..L {
        let mut p = c;
        for r in c + 1..L {
            if a[r][c].abs() > a[p][c].abs() {
                p = r;
            }
        }
        if a[p][c].abs() < 1e-9 {
            return None;
        }
        a.swap(p, c);
        let dv = a[c][c];
        for j in 0..2 * L {
            a[c][j] /= dv;
        }
        for r in 0..L {
            if r != c {
                let f = a[r][c];
                if f != 0.0 {
                    for j in 0..2 * L {
                        a[r][j] -= f * a[c][j];
                    }
                }
            }
        }
    }
    let mut inv = [[0f64; L]; L];
    for i in 0..L {
        for j in 0..L {
            inv[i][j] = a[i][L + j];
        }
    }
    Some(inv)
}

pub struct BurstRx {
    pub ok: bool,
    pub pos: f64,
    pub snr_db: f32,
    pub llr: [f32; 148],
}

/// Finds the burst of a known training sequence near `predicted` (search_syms either side), estimates a 5-tap channel
/// on the training sequence and equalises with a max-log BCJR (soft output).
pub fn demod_burst(
    x: &[Complex32],
    predicted: f64,
    search_syms: usize,
    train: &[u8],
    train_pos: usize,
) -> BurstRx {
    let mut r = BurstRx {
        ok: false,
        pos: 0.0,
        snr_db: -99.0,
        llr: [0.0; 148],
    };
    let n = x.len() as i64;
    let tl = train.len();
    let rows = tl - (L - 1);
    let s: Vec<f32> = train
        .iter()
        .map(|&b| if b != 0 { -1.0 } else { 1.0 })
        .collect();
    let mut ata = [[0f64; L]; L];
    for m in L - 1..tl {
        for i in 0..L {
            for j in 0..L {
                ata[i][j] += (s[m - i] * s[m - j]) as f64;
            }
        }
    }
    let Some(inv) = invert5(&ata) else { return r };
    let mut pm = vec![0f32; L * rows];
    for i in 0..L {
        for m in 0..rows {
            let v: f64 = (0..L).map(|j| inv[i][j] * s[m + L - 1 - j] as f64).sum();
            pm[i * rows + m] = v as f32;
        }
    }
    if !predicted.is_finite() {
        return r;
    }
    let rr = (search_syms * SPS) as i64;
    let p0 = predicted.round() as i64;
    let last_needed = ((BURST_SYMS - 1) * SPS) as i64;
    let mut y = vec![Complex32::new(0.0, 0.0); rows];
    let (mut best_e, mut best_p) = (-1.0f64, 0i64);
    let fill = |p: i64, y: &mut Vec<Complex32>| {
        for m in 0..rows {
            let k = train_pos + (L - 1) + m;
            y[m] = derot(x[(p + (k * SPS) as i64) as usize], k);
        }
    };
    for p in p0 - rr..=p0 + rr {
        if p < 0 || p + last_needed >= n {
            continue;
        }
        fill(p, &mut y);
        let mut e = 0.0;
        for i in 0..L {
            let mut h = Complex32::new(0.0, 0.0);
            for m in 0..rows {
                h += y[m] * pm[i * rows + m];
            }
            e += h.norm_sqr() as f64;
        }
        if e > best_e {
            best_e = e;
            best_p = p;
        }
    }
    if best_e < 0.0 {
        return r;
    }
    let p = best_p;
    fill(p, &mut y);
    let mut h = [Complex32::new(0.0, 0.0); L];
    for i in 0..L {
        for m in 0..rows {
            h[i] += y[m] * pm[i * rows + m];
        }
    }
    let mut resid = 0.0f64;
    for m in 0..rows {
        let mut pr = Complex32::new(0.0, 0.0);
        for l in 0..L {
            pr += h[l] * s[m + L - 1 - l];
        }
        resid += (y[m] - pr).norm_sqr() as f64;
    }
    let hp: f64 = h.iter().map(|v| v.norm_sqr() as f64).sum();
    let nv = (resid / rows as f64).max(hp * 1e-4).max(1e-30);
    r.snr_db = (10.0 * (hp / nv).max(1e-30).log10()) as f32;
    r.pos = p as f64;
    r.ok = r.snr_db > 1.5;
    const N: usize = BURST_SYMS;
    let yy: Vec<Complex32> = (0..N)
        .map(|k| derot(x[(p + (k * SPS) as i64) as usize], k))
        .collect();
    let mut pred = [Complex32::new(0.0, 0.0); 32];
    for st in 0..16 {
        for u in 0..2 {
            let mut v = h[0] * if u != 0 { -1.0 } else { 1.0 };
            for l in 1..L {
                v += h[l] * if (st >> (l - 1)) & 1 != 0 { -1.0 } else { 1.0 };
            }
            pred[st * 2 + u] = v;
        }
    }
    const NI: f32 = -1e30;
    let mut alpha = vec![NI; (N + 1) * 16];
    let mut beta = vec![NI; (N + 1) * 16];
    let mut gam = vec![0f32; N * 32];
    let inv2 = (1.0 / nv) as f32;
    for k in 0..N {
        let forced = !(3..N - 3).contains(&k);
        for st in 0..16 {
            for u in 0..2 {
                gam[k * 32 + st * 2 + u] = if forced && u == 1 {
                    NI
                } else {
                    -(yy[k] - pred[st * 2 + u]).norm_sqr() * inv2
                };
            }
        }
    }
    alpha[0] = 0.0;
    for k in 0..N {
        for st in 0..16 {
            let a = alpha[k * 16 + st];
            if a <= NI {
                continue;
            }
            for u in 0..2 {
                let g = gam[k * 32 + st * 2 + u];
                if g <= NI {
                    continue;
                }
                let ns = ((st << 1) | u) & 15;
                let t = &mut alpha[(k + 1) * 16 + ns];
                if a + g > *t {
                    *t = a + g;
                }
            }
        }
    }
    for st in 0..16 {
        beta[N * 16 + st] = 0.0;
    }
    for k in (0..N).rev() {
        for st in 0..16 {
            let mut best = NI;
            for u in 0..2 {
                let g = gam[k * 32 + st * 2 + u];
                let b = beta[(k + 1) * 16 + (((st << 1) | u) & 15)];
                if g <= NI || b <= NI {
                    continue;
                }
                best = best.max(g + b);
            }
            beta[k * 16 + st] = best;
        }
    }
    for k in 0..N {
        let (mut m0, mut m1) = (NI, NI);
        for st in 0..16 {
            let a = alpha[k * 16 + st];
            if a <= NI {
                continue;
            }
            for u in 0..2 {
                let g = gam[k * 32 + st * 2 + u];
                let b = beta[(k + 1) * 16 + (((st << 1) | u) & 15)];
                if g <= NI || b <= NI {
                    continue;
                }
                let v = a + g + b;
                if u == 0 {
                    m0 = m0.max(v);
                } else {
                    m1 = m1.max(v);
                }
            }
        }
        let l = if m0 <= NI {
            -20.0
        } else if m1 <= NI {
            20.0
        } else {
            m0 - m1
        };
        r.llr[k] = if l.is_finite() {
            l.clamp(-20.0, 20.0)
        } else {
            0.0
        };
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coding_round_trips() {
        let mut m = [0x2Bu8; 23];
        m[0] = 0x49;
        m[1] = 0x06;
        m[2] = 0x1B;
        let c = xcch_encode(&m);
        let b = xcch_interleave(&c);
        let mut soft = [[0f32; 114]; 4];
        for k in 0..4 {
            for i in 0..114 {
                soft[k][i] = if b[k][i] != 0 { -4.0 } else { 4.0 };
            }
        }
        soft[1][7] = -soft[1][7];
        assert_eq!(xcch_decode(&xcch_deinterleave(&soft)), Some(m));
        let sc = sch_encode(13, 123_456);
        let mut l78 = [0f32; 78];
        for i in 0..78 {
            l78[i] = if sc[i] != 0 { -4.0 } else { 4.0 };
        }
        let (bsic, f) = sch_decode(&l78).unwrap();
        assert_eq!(bsic, 13);
        // the SCH only carries T3' (multiple of 10 + 1)
        assert_eq!(f % 51, 1 + 10 * ((123_456 % 51 - 1) / 10));
    }
}
