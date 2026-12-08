// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DECT NR+ (DECT-2020 NR, ETSI TS 103 636-3 / -4 V1.5.1): packets on a 1.728 MHz channel (mu = 1, beta = 1: 64-point FFT,
//! 27 kHz subcarriers, 56 occupied), one transmit stream. Finds the STF, equalises on the DRS and decodes the Physical Control
//! Channel: 98 QPSK resource elements, scrambling with 0x44454354, rate matching and the rate 1/3 turbo code (the LTE design),
//! CRC-16, blind over the 40-bit (Type 1) and 80-bit (Type 2) physical layer control field: packet length, short network id,
//! transmitter and receiver ids, MCS. The CRC masks 0x5555 and 0xAAAA are tried too. Not decoded: the data channel (MAC PDUs),
//! wider channels, mu > 1, two or more streams. Port of core/src/xlink/nrplus.cpp.

use super::rx::Row;
use crate::halow::phy::fft_plan;
use crate::util::Rng;
use onair_core::Complex32;
use rustfft::num_complex::Complex64;
use std::f64::consts::PI;

pub const RATE: f64 = 1.728e6;
const FFT: usize = 64;
const CP: usize = 8;
const SYM: i64 = 72;
const STF: i64 = 112;
const STF_SEQ: [i8; 14] = [1, -1, 1, 1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1];
const COVER: [i8; 7] = [1, -1, 1, 1, -1, -1, -1];
const DRS_SEQ: [i8; 56] = [
    1, 1, 1, 1, -1, 1, 1, -1, -1, 1, 1, 1, 1, -1, 1, -1, 1, 1, -1, 1, -1, 1, -1, 1, 1, 1, 1, 1, -1,
    1, -1, -1, 1, 1, -1, -1, -1, -1, 1, -1, -1, -1, -1, -1, 1, 1, 1, -1, 1, 1, -1, -1, 1, -1, -1,
    -1,
];
const COL_PERM: [usize; 32] = [
    0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30, 1, 17, 9, 25, 5, 21, 13, 29, 3, 19,
    11, 27, 7, 23, 15, 31,
];
const PCC_RE: usize = 98;
const PCC_BITS: usize = 196;

fn occ(i: usize) -> i32 {
    if i < 28 { i as i32 - 28 } else { i as i32 - 27 }
}
fn bin(k: i32) -> usize {
    ((k + FFT as i32) % FFT as i32) as usize
}
fn stf_carriers() -> Vec<i32> {
    (0..7)
        .map(|i| occ(4 * i))
        .chain((7..14).map(|i| occ(28 + 3 + (i - 7) * 4)))
        .collect()
}
fn is_drs_symbol(l: usize) -> bool {
    l >= 1 && (l - 1).is_multiple_of(5)
}
fn drs_carriers(l: usize) -> Vec<i32> {
    let n = (l - 1) / 5;
    (0..14).map(|i| occ(4 * i + ((n % 2) * 2) % 4)).collect()
}
fn ifft_unit(mut x: Vec<Complex32>, used: f32) -> Vec<Complex32> {
    fft_plan(FFT, true).process(&mut x);
    let s = 1.0 / used.sqrt();
    x.iter_mut().for_each(|v| *v *= s);
    x
}
fn stf_base() -> &'static [Complex32] {
    static S: std::sync::OnceLock<Vec<Complex32>> = std::sync::OnceLock::new();
    S.get_or_init(|| {
        let mut x = vec![Complex32::default(); FFT];
        let r = Complex32::from_polar(1.0, std::f32::consts::FRAC_PI_4);
        for (i, k) in stf_carriers().into_iter().enumerate() {
            x[bin(k)] = r * f32::from(STF_SEQ[i]);
        }
        ifft_unit(x, 14.0)[..16].to_vec()
    })
}
fn gold_seq(init: u32, n: usize) -> Vec<u8> {
    let len = n + 1600 + 31;
    let (mut x1, mut x2) = (vec![0u8; len], vec![0u8; len]);
    x1[0] = 1;
    for i in 0..31 {
        x2[i] = (init >> i & 1) as u8;
    }
    for i in 0..len - 31 {
        x1[i + 31] = (x1[i + 3] + x1[i]) & 1;
        x2[i + 31] = (x2[i + 3] + x2[i + 2] + x2[i + 1] + x2[i]) & 1;
    }
    (0..n).map(|i| (x1[i + 1600] + x2[i + 1600]) & 1).collect()
}
fn crc16(bits: &[u8]) -> u16 {
    let mut c: u32 = 0;
    for &b in bits {
        let fb = ((c >> 15) ^ u32::from(b)) & 1;
        c = (c << 1) & 0xFFFF;
        if fb != 0 {
            c ^= 0x1021;
        }
    }
    c as u16
}
fn qpp_index(i: usize, k: usize) -> usize {
    let (f1, f2) = if k == 56 { (19, 42) } else { (11, 24) };
    (f1 * i + f2 * i * i) % k
}
/// Sub-block interleaver: per output index, the input index (None: a dummy).
fn subblock(d: usize, third: bool) -> Vec<Option<usize>> {
    let r = d.div_ceil(32);
    let kp = r * 32;
    let nd = kp - d;
    let y: Vec<Option<usize>> = (0..kp).map(|k| k.checked_sub(nd)).collect();
    if !third {
        let mut v = Vec::with_capacity(kp);
        for c in 0..32 {
            for rr in 0..r {
                v.push(y[rr * 32 + COL_PERM[c]]);
            }
        }
        v
    } else {
        (0..kp)
            .map(|k| y[(COL_PERM[k / r] + 32 * (k % r) + 1) % kp])
            .collect()
    }
}
/// Circular buffer selection for rv 0: per output bit, (stream, index).
fn rate_match_map(k: usize, e: usize) -> Vec<(usize, usize)> {
    let d = k + 4;
    let r = d.div_ceil(32);
    let kp = r * 32;
    let kw = 3 * kp;
    let (v0, v2) = (subblock(d, false), subblock(d, true));
    let mut w = vec![(0usize, None); kw];
    for i in 0..kp {
        w[i] = (0, v0[i]);
        w[kp + 2 * i] = (1, v0[i]);
        w[kp + 2 * i + 1] = (2, v2[i]);
    }
    let mut o = Vec::with_capacity(e);
    let k0 = r * 2;
    let mut j = 0;
    while o.len() < e && j < 10 * kw {
        if let (s, Some(i)) = w[(k0 + j) % kw] {
            o.push((s, i));
        }
        j += 1;
    }
    o
}
fn rsc(s: usize, inp: usize) -> (usize, usize) {
    let (r1, r2, r3) = (s & 1, s >> 1 & 1, s >> 2 & 1);
    let a = inp ^ r2 ^ r3;
    (a | r1 << 1 | r2 << 2, a ^ r1 ^ r3)
}
fn bcjr(sys: &[f32], par: &[f32], apr: &[f32], ts: &[f32; 3], tp: &[f32; 3], k: usize) -> Vec<f32> {
    let t_len = k + 3;
    const NEG: f32 = -1e30;
    let mut a = vec![NEG; (t_len + 1) * 8];
    let mut b = vec![NEG; (t_len + 1) * 8];
    a[0] = 0.0;
    let gamma = |t: usize, inp: usize, p: usize| {
        let ls = if t < k { sys[t] + apr[t] } else { ts[t - k] };
        let lp = if t < k { par[t] } else { tp[t - k] };
        0.5 * (if inp == 1 { ls } else { -ls } + if p == 1 { lp } else { -lp })
    };
    let inputs = |t: usize, s: usize| -> Vec<usize> {
        if t >= k {
            vec![((s >> 1) & 1) ^ ((s >> 2) & 1)]
        } else {
            vec![0, 1]
        }
    };
    for t in 0..t_len {
        for s in 0..8 {
            let av = a[t * 8 + s];
            if av <= NEG {
                continue;
            }
            for inp in inputs(t, s) {
                let (ns, p) = rsc(s, inp);
                let d = &mut a[(t + 1) * 8 + ns];
                *d = d.max(av + gamma(t, inp, p));
            }
        }
    }
    b[t_len * 8] = 0.0;
    for t in (0..t_len).rev() {
        for s in 0..8 {
            let mut best = NEG;
            for inp in inputs(t, s) {
                let (ns, p) = rsc(s, inp);
                let bv = b[(t + 1) * 8 + ns];
                if bv > NEG {
                    best = best.max(bv + gamma(t, inp, p));
                }
            }
            b[t * 8 + s] = best;
        }
    }
    (0..k)
        .map(|t| {
            let (mut m1, mut m0) = (NEG, NEG);
            for s in 0..8 {
                let av = a[t * 8 + s];
                if av <= NEG {
                    continue;
                }
                for inp in 0..2 {
                    let (ns, p) = rsc(s, inp);
                    let v = av + gamma(t, inp, p) + b[(t + 1) * 8 + ns];
                    if inp == 1 {
                        m1 = m1.max(v);
                    } else {
                        m0 = m0.max(v);
                    }
                }
            }
            m1 - m0
        })
        .collect()
}
fn turbo_decode(d0: &[f32], d1: &[f32], d2: &[f32], k: usize) -> Vec<u8> {
    let xs = &d0[..k];
    let (z1, z2) = (&d1[..k], &d2[..k]);
    let xs_i: Vec<f32> = (0..k).map(|i| xs[qpp_index(i, k)]).collect();
    let ts1 = [d0[k], d2[k], d1[k + 1]];
    let tp1 = [d1[k], d0[k + 1], d2[k + 1]];
    let ts2 = [d0[k + 2], d2[k + 2], d1[k + 3]];
    let tp2 = [d1[k + 2], d0[k + 3], d2[k + 3]];
    let (mut la, mut la2, mut le1) = (vec![0f32; k], vec![0f32; k], vec![0f32; k]);
    for _ in 0..8 {
        let l1 = bcjr(xs, z1, &la, &ts1, &tp1, k);
        for i in 0..k {
            le1[i] = l1[i] - xs[i] - la[i];
        }
        for i in 0..k {
            la2[i] = le1[qpp_index(i, k)];
        }
        let l2 = bcjr(&xs_i, z2, &la2, &ts2, &tp2, k);
        for i in 0..k {
            la[qpp_index(i, k)] = l2[i] - xs_i[i] - la2[i];
        }
    }
    (0..k)
        .map(|i| u8::from(xs[i] + la[i] + le1[i] > 0.0))
        .collect()
}
fn push_bits(v: &mut Vec<u8>, x: u32, n: u32) {
    for i in (0..n).rev() {
        v.push((x >> i & 1) as u8);
    }
}
fn take_bits(v: &[u8], at: &mut usize, n: usize) -> u32 {
    let x = v[*at..*at + n]
        .iter()
        .fold(0u32, |a, &b| a << 1 | u32::from(b));
    *at += n;
    x
}

pub fn turbo_encode(c: &[u8]) -> Vec<u8> {
    let k = c.len();
    let enc = |order: &dyn Fn(usize) -> usize| {
        let mut s = 0;
        let mut z = Vec::with_capacity(k);
        for i in 0..k {
            let (ns, p) = rsc(s, usize::from(c[order(i)]));
            z.push(p as u8);
            s = ns;
        }
        let (mut xt, mut zt) = ([0u8; 3], [0u8; 3]);
        for t in 0..3 {
            let inp = ((s >> 1) & 1) ^ ((s >> 2) & 1);
            let (ns, p) = rsc(s, inp);
            xt[t] = inp as u8;
            zt[t] = p as u8;
            s = ns;
        }
        (z, xt, zt)
    };
    let (z, xt, zt) = enc(&|i| i);
    let (zi, xit, zit) = enc(&|i| qpp_index(i, k));
    let mut d0 = c.to_vec();
    d0.extend([xt[0], zt[1], xit[0], zit[1]]);
    let mut d1 = z;
    d1.extend([zt[0], xt[2], zit[0], xit[2]]);
    let mut d2 = zi;
    d2.extend([xt[1], zt[2], xit[1], zit[2]]);
    [d0, d1, d2].concat()
}

pub fn pcc_encode(bits: &[u8], mask: u16) -> Vec<u8> {
    let mut b = bits.to_vec();
    let c = crc16(&b) ^ mask;
    push_bits(&mut b, u32::from(c), 16);
    let k = b.len();
    let d = turbo_encode(&b);
    rate_match_map(k, PCC_BITS)
        .iter()
        .map(|&(s, i)| d[s * (k + 4) + i])
        .collect()
}

/// soft > 0 a one; the control field bits and the CRC mask.
pub fn pcc_decode(soft: &[f32]) -> Option<(Vec<u8>, u16)> {
    for a in [40, 80] {
        let k = a + 16;
        let m = rate_match_map(k, PCC_BITS);
        let mut d = vec![vec![0f32; k + 4]; 3];
        for (i, &(s, j)) in m.iter().enumerate() {
            d[s][j] += soft
                .get(i)
                .copied()
                .filter(|v| v.is_finite())
                .unwrap_or(0.0)
                .clamp(-1e6, 1e6);
        }
        let c = turbo_decode(&d[0], &d[1], &d[2], k);
        let calc = crc16(&c[..a]);
        let mut at = a;
        let got = take_bits(&c, &mut at, 16) as u16;
        for mk in [0u16, 0x5555, 0xAAAA] {
            if calc ^ mk == got {
                return Some((c[..a].to_vec(), mk));
            }
        }
    }
    None
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Header {
    /// 1: 40 bits, 2: 80 bits
    pub kind: u8,
    pub format: u32,
    pub length_type: u32,
    pub length: u32,
    pub network_id: u32,
    pub tx_id: u32,
    pub power: u32,
    pub mcs: u32,
    pub rx_id: u32,
    pub streams: u32,
    pub rv: u32,
    pub ndi: u32,
    pub harq: u32,
    pub fb_format: u32,
    pub fb_info: u32,
    pub crc_mask: u16,
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub at: i64,
}

pub fn header_bits(h: &Header) -> Vec<u8> {
    let mut b = Vec::new();
    push_bits(&mut b, h.format, 3);
    push_bits(&mut b, h.length_type, 1);
    push_bits(&mut b, h.length, 4);
    push_bits(&mut b, h.network_id, 8);
    push_bits(&mut b, h.tx_id, 16);
    push_bits(&mut b, h.power, 4);
    if h.kind != 2 {
        push_bits(&mut b, 0, 1);
        push_bits(&mut b, h.mcs, 3);
        return b;
    }
    for (v, n) in [
        (h.mcs, 4),
        (h.rx_id, 16),
        (h.streams, 2),
        (h.rv, 2),
        (h.ndi, 1),
        (h.harq, 3),
        (h.fb_format, 4),
        (h.fb_info, 12),
    ] {
        push_bits(&mut b, v, n);
    }
    b
}

fn parse_header(b: &[u8]) -> Header {
    let mut at = 0;
    let mut t = |n| take_bits(b, &mut at, n);
    let mut h = Header {
        kind: if b.len() == 80 { 2 } else { 1 },
        format: t(3),
        length_type: t(1),
        length: t(4),
        network_id: t(8),
        tx_id: t(16),
        power: t(4),
        ..Header::default()
    };
    if h.kind == 1 {
        t(1);
        h.mcs = t(3);
        return h;
    }
    h.mcs = t(4);
    h.rx_id = t(16);
    h.streams = t(2);
    h.rv = t(2);
    h.ndi = t(1);
    h.harq = t(3);
    h.fb_format = t(4);
    h.fb_info = t(12);
    h
}

pub fn describe(h: &Header) -> String {
    let len = h.length + 1;
    let unit = if h.length_type != 0 {
        "slots"
    } else {
        "subslots"
    };
    let mut r = if h.kind == 1 {
        format!(
            "Type 1, length {len} {unit}, MCS {}, power code {}",
            h.mcs, h.power
        )
    } else {
        format!(
            "Type 2 format {}, to {:04X}, length {len} {unit}, MCS {}, HARQ {} rv {}, feedback format {}",
            h.format, h.rx_id, h.mcs, h.harq, h.rv, h.fb_format
        )
    };
    if h.crc_mask == 0x5555 {
        r += ", closed-loop MIMO";
    }
    if h.crc_mask == 0xAAAA {
        r += ", beamformed";
    }
    r
}

/// Test signal: one packet at RATE: STF, DRS on symbols 1, 6, 11 ..., the PCC carrying `pcc_bits`, random QPSK elsewhere.
pub fn tx_packet(pcc_bits: &[u8], symbols: usize, seed: u64, mask: u16) -> Vec<Complex32> {
    let mut g = Rng::new(seed);
    let mut out = Vec::new();
    let s = stf_base();
    for c in COVER {
        out.extend(s.iter().map(|v| v * f32::from(c)));
    }
    let coded = pcc_encode(pcc_bits, mask);
    let sc = gold_seq(0x4445_4354, PCC_BITS);
    let r2 = std::f32::consts::FRAC_1_SQRT_2;
    let q: Vec<Complex32> = (0..PCC_RE)
        .map(|i| {
            let b0 = coded[2 * i] ^ sc[2 * i];
            let b1 = coded[2 * i + 1] ^ sc[2 * i + 1];
            Complex32::new(
                (1.0 - 2.0 * f32::from(b0)) * r2,
                (1.0 - 2.0 * f32::from(b1)) * r2,
            )
        })
        .collect();
    let mut qi = 0;
    for l in 1..=symbols {
        let mut x = vec![Complex32::default(); FFT];
        let mut used = [false; FFT];
        if is_drs_symbol(l) {
            for (i, k) in drs_carriers(l).into_iter().enumerate() {
                x[bin(k)] = Complex32::new(f32::from(DRS_SEQ[4 * i]), 0.0);
                used[bin(k)] = true;
            }
        }
        for i in 0..56 {
            let k = occ(i);
            if used[bin(k)] {
                continue;
            }
            x[bin(k)] = if l <= 2 && qi < q.len() {
                qi += 1;
                q[qi - 1]
            } else {
                let a = if g.next_u32() & 1 == 1 { r2 } else { -r2 };
                let b = if g.next_u32() & 1 == 1 { r2 } else { -r2 };
                Complex32::new(a, b)
            };
        }
        let t = ifft_unit(x, 56.0);
        out.extend_from_slice(&t[FFT - CP..]);
        out.extend_from_slice(&t);
    }
    out
}

fn c64(v: Complex32) -> Complex64 {
    Complex64::new(f64::from(v.re), f64::from(v.im))
}

pub struct NrRx {
    h: Vec<Complex32>,
    y: Vec<Complex32>,
    base: i64,
    n: i64,
    hold: i64,
    es_s: f64,
    pub syncs: u64,
    cand: Option<(i64, f64)>,
    gold: Vec<u8>,
}

impl Default for NrRx {
    fn default() -> Self {
        NrRx {
            h: Vec::new(),
            y: Vec::new(),
            base: 0,
            n: 0,
            hold: 0,
            es_s: stf_base().iter().map(|v| f64::from(v.norm_sqr())).sum(),
            syncs: 0,
            cand: None,
            gold: gold_seq(0x4445_4354, PCC_BITS),
        }
    }
}

impl NrRx {
    fn at(&self, i: i64) -> Complex32 {
        self.h
            .get((i - self.base) as usize)
            .copied()
            .unwrap_or_default()
    }
    fn yat(&self, i: i64) -> Complex32 {
        self.y
            .get((i - self.base) as usize)
            .copied()
            .unwrap_or_default()
    }

    /// (metric, D, rho) of an STF starting at w.
    fn metric(&self, w: i64) -> (f64, Complex64, f64) {
        let mut r = [Complex64::default(); 7];
        let mut e = 0.0;
        for k in 0..7 {
            r[k] = c64(self.yat(w + 16 * k as i64)) * f64::from(COVER[k]);
            e += r[k].norm_sqr();
        }
        let p: f64 = (0..STF).map(|i| f64::from(self.at(w + i).norm_sqr())).sum();
        let d: Complex64 = (1..7).map(|k| r[k] * r[k - 1].conj()).sum();
        let rho = if p > 0.0 { e / (p * self.es_s) } else { 0.0 };
        (
            if e > 0.0 {
                d.norm() / (e * 6.0 / 7.0)
            } else {
                0.0
            },
            d,
            rho,
        )
    }

    fn process(&mut self, w: i64) -> Option<Header> {
        let (_, d, _) = self.metric(w);
        let mut cfo = d.arg() * RATE / (2.0 * PI * 16.0);
        let mut cp = Complex64::default();
        for l in 1..=4i64 {
            let s = w + STF + (l - 1) * SYM;
            for i in 0..CP as i64 {
                let ph = -2.0 * PI * cfo * (s + i - w) as f64 / RATE;
                let ph2 = -2.0 * PI * cfo * (s + i + FFT as i64 - w) as f64 / RATE;
                cp += c64(self.at(s + i))
                    * Complex64::from_polar(1.0, ph)
                    * (c64(self.at(s + i + FFT as i64)) * Complex64::from_polar(1.0, ph2)).conj();
            }
        }
        cfo += -cp.arg() * RATE / (2.0 * PI * FFT as f64);
        let fft_sym = |l: i64| -> Vec<Complex32> {
            let s = w + STF + (l - 1) * SYM + CP as i64 - 2;
            let mut t: Vec<Complex32> = (0..FFT as i64)
                .map(|i| {
                    let ph = -2.0 * PI * cfo * (s + i - w) as f64 / RATE;
                    self.at(s + i) * Complex32::new(ph.cos() as f32, ph.sin() as f32)
                })
                .collect();
            fft_plan(FFT, false).process(&mut t);
            t
        };
        let (y1, y2) = (fft_sym(1), fft_sym(2));
        let dk = drs_carriers(1);
        let hp: Vec<Complex64> = (0..14)
            .map(|i| c64(y1[bin(dk[i])]) / f64::from(DRS_SEQ[4 * i]))
            .collect();
        let hf = |k: i32| -> Complex64 {
            if k <= dk[0] {
                return hp[0];
            }
            if k >= dk[13] {
                return hp[13];
            }
            for i in 0..13 {
                if k >= dk[i] && k <= dk[i + 1] {
                    let a = f64::from(k - dk[i]) / f64::from(dk[i + 1] - dk[i]);
                    return hp[i] * (1.0 - a) + hp[i + 1] * a;
                }
            }
            hp[0]
        };
        let mut nz = 0.0;
        for k in [-32, -31, -30, -29, 0, 29, 30, 31] {
            nz += f64::from(y1[bin(k)].norm_sqr() + y2[bin(k)].norm_sqr());
        }
        nz = nz / 16.0 + 1e-12;
        let hpw = hp.iter().map(|v| v.norm_sqr()).sum::<f64>() / 14.0;
        let mut is_d = [false; FFT];
        for &k in &dk {
            is_d[bin(k)] = true;
        }
        let mut soft = Vec::with_capacity(PCC_BITS + 2);
        let sc2 = 2f64.sqrt() * 2.0 / nz;
        let add = |soft: &mut Vec<f32>, y: Complex32, k: i32| {
            let e = c64(y) * hf(k).conj();
            soft.push((-e.re * sc2) as f32);
            soft.push((-e.im * sc2) as f32);
        };
        for i in 0..56 {
            let k = occ(i);
            if !is_d[bin(k)] {
                add(&mut soft, y1[bin(k)], k);
            }
        }
        for i in 0..56 {
            if soft.len() >= PCC_BITS {
                break;
            }
            let k = occ(i);
            add(&mut soft, y2[bin(k)], k);
        }
        for i in 0..PCC_BITS {
            if self.gold[i] != 0 {
                soft[i] = -soft[i];
            }
        }
        let (bits, mask) = pcc_decode(&soft)?;
        let mut hd = parse_header(&bits);
        hd.crc_mask = mask;
        hd.cfo_hz = cfo;
        hd.snr_db = (10.0 * (hpw / nz + 1e-12).log10()) as f32;
        hd.at = w;
        self.hold = w + STF + 2 * SYM;
        Some(hd)
    }

    fn feed_one(&mut self, x: Complex32, out: &mut Vec<Header>) {
        self.h.push(x);
        self.y.push(Complex32::default());
        let m = self.n;
        self.n += 1;
        if m >= 15 {
            let i = m - 15;
            let s = stf_base();
            let a: Complex64 = (0..16)
                .map(|j| c64(self.at(i + j as i64)) * c64(s[j]).conj())
                .sum();
            let ix = (i - self.base) as usize;
            if let Some(v) = self.y.get_mut(ix) {
                *v = Complex32::new(a.re as f32, a.im as f32);
            }
        }
        let w = m - 15 - 6 * 16;
        if w < self.base || w < self.hold {
            return;
        }
        let (mm, _, rho) = self.metric(w);
        if mm > 0.7 && rho > 0.45 {
            match self.cand {
                None => {
                    self.syncs += 1;
                    self.cand = Some((w, mm));
                }
                Some((_, cm)) if mm > cm => self.cand = Some((w, mm)),
                _ => {}
            }
        }
        if let Some((c, _)) = self.cand
            && w > c + 12
            && self.n >= c + STF + 4 * SYM + 4
        {
            self.cand = None;
            if c >= self.hold
                && let Some(h) = self.process(c)
            {
                out.push(h);
            }
        }
    }

    pub fn feed_headers(&mut self, x: &[Complex32], out: &mut Vec<Header>) {
        for &v in x {
            self.feed_one(
                if v.re.is_finite() && v.im.is_finite() {
                    v
                } else {
                    Complex32::default()
                },
                out,
            );
        }
        let keep = 4096;
        if self.n - self.base > 4 * keep {
            let mut cut = self.n - keep - self.base;
            if let Some((c, _)) = self.cand {
                cut = cut.min(c - self.base - 16);
            }
            if cut > 0 {
                self.h.drain(..cut as usize);
                self.y.drain(..cut as usize);
                self.base += cut;
            }
        }
    }

    pub fn feed(&mut self, x: &[Complex32], rows: &mut Vec<Row>) {
        let mut hs = Vec::new();
        self.feed_headers(x, &mut hs);
        for h in hs {
            rows.push(Row {
                proto: "DECT NR+",
                id: format!("network {:02X}, RD {:04X}", h.network_id, h.tx_id),
                kind: format!("control field type {}", h.kind),
                detail: describe(&h),
                cfo_hz: h.cfo_hz,
                snr_db: Some(h.snr_db),
                ..Row::default()
            });
        }
    }
}
