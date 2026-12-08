// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi HaLow (IEEE 802.11ah, S1G) physical layer: the OFDM layouts of the 1, 2, 4, 8 and 16 MHz channels, the training fields, the
//! MCS table, CRC-4, scrambler, BCC (rate 1/2 with 2/3, 3/4, 5/6 puncturing) and its Viterbi decoder, the interleaver, BPSK to 256-QAM
//! and the SIG fields of the S1G_1M, S1G_SHORT and S1G_LONG preambles. IEEE 802.11-2020 clause 23 (the 802.11ac VHT PHY clocked down
//! by 10: 31.25 kHz tones, 40 us symbols). Port of core/src/halow/halow_phy.cpp, halow_code.cpp and halow_sig.cpp.
//!
//! One tone grid for every width: tone k is FFT bin k whatever the sample rate, so 1 / 2 / 4 MHz are handled on a 128-point grid at
//! 4 Msps, 8 MHz on 256 points at 8 Msps, 16 MHz on 512 points at 16 Msps (two 8 MHz halves around +-128 tones).
//!
//! As in the C++ (see its README): written from public descriptions without the standard at hand; the 4 / 8 / 16 MHz LTF sequences,
//! the SIG bit positions of the short / long preambles, the pilot values and the 2-encoder parsing are unverified against real radios.

use onair_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::{Arc, OnceLock};

pub const W1: usize = 0;
pub const W2: usize = 1;
pub const W4: usize = 2;
pub const W8: usize = 3;
pub const W16: usize = 4;
pub const NUM_WIDTHS: usize = 5;

pub const PRE_SHORT: u8 = 0;
pub const PRE_LONG: u8 = 1;
pub const PRE_1M: u8 = 2;

pub fn width_mhz(w: usize) -> u32 {
    1 << w
}
/// FFT size of the grid the width is handled on.
pub fn nfft(w: usize) -> usize {
    if w <= W4 {
        128
    } else if w == W8 {
        256
    } else {
        512
    }
}
pub fn grid_rate(w: usize) -> f64 {
    nfft(w) as f64 * 31_250.0
}
/// Smallest radio rate that holds the channel.
pub fn min_rate_hz(w: usize) -> f64 {
    [2e6, 2e6, 4e6, 8e6, 16e6][w.min(4)]
}
pub fn preamble_name(p: u8) -> &'static str {
    match p {
        PRE_SHORT => "short",
        PRE_LONG => "long",
        _ => "1M",
    }
}
pub fn bin(k: i32, n: usize) -> usize {
    (k + n as i32).rem_euclid(n as i32) as usize
}

/// Tones of a channel width (tone index k; 0 = a tone that does not exist in this copy).
#[derive(Clone, Debug, Default)]
pub struct Layout {
    pub data_k: Vec<i32>,
    pub pilot_k: Vec<i32>,
}

#[derive(Clone, Debug, Default)]
pub struct WidthInfo {
    pub w: usize,
    pub n: usize,
    pub used_hi: i32,
    pub n_used: usize,
    pub nsd: usize,
    pub ncol: usize,
    pub nrow: usize,
    pub sig_ncbps: usize,
    pub sig_ncol: usize,
    pub sig_nrow: usize,
    pub data: Layout,
    pub sig: Vec<Layout>,
    pub sig_syms: usize,
    pub sig_info_bits: usize,
    pub stf_samples: usize,
    pub ltf_syms: usize,
}

const LTF_NEG: [i32; 26] = [
    1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1,
];
const LTF_POS: [i32; 26] = [
    1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1,
];

fn ltf2(k: i32) -> i32 {
    if k == 0 || !(-28..=28).contains(&k) {
        return 0;
    }
    if k == -28 || k == -27 {
        return 1;
    }
    if k == 27 || k == 28 {
        return -1;
    }
    if k < 0 {
        LTF_NEG[(k + 26) as usize]
    } else {
        LTF_POS[(k - 1) as usize]
    }
}

fn ltf4(k: i32) -> i32 {
    if !(-58..=58).contains(&k) || (-1..=1).contains(&k) {
        return 0;
    }
    if k <= -33 {
        return LTF_NEG[(k + 58) as usize];
    }
    if k == -32 {
        return 1;
    }
    if k <= -6 {
        return LTF_POS[(k + 31) as usize];
    }
    if k <= -2 {
        return [-1, -1, -1, 1][(k + 5) as usize];
    }
    if k <= 5 {
        return [-1, 1, 1, -1][(k - 2) as usize];
    }
    if k <= 31 {
        return LTF_NEG[(k - 6) as usize];
    }
    if k == 32 {
        return 1;
    }
    LTF_POS[(k - 33) as usize]
}

/// Unverified (as in the C++): the 4 MHz sequence inside +-58, the legacy halves repeated beyond.
fn ltf8(k: i32) -> i32 {
    let a = k.abs();
    if !(2..=122).contains(&a) {
        return 0;
    }
    if a <= 58 {
        return ltf4(k);
    }
    let s = ((a - 59) % 26) as usize;
    if k > 0 { LTF_POS[s] } else { LTF_NEG[25 - s] }
}

fn ltf16(k: i32) -> i32 {
    let c = if k < 0 { -128 } else { 128 };
    ltf8(k - c)
}

fn stf2(k: i32) -> i32 {
    match k {
        -24 => 1,
        -20 => -1,
        -16 => 1,
        -12 => -1,
        -8 => -1,
        -4 => 1,
        4 => -1,
        8 => -1,
        12 => 1,
        16 => 1,
        20 => 1,
        24 => 1,
        _ => 0,
    }
}

fn used_tone(wi: &WidthInfo, k: i32) -> bool {
    if k == 0 || k.abs() > wi.used_hi {
        return false;
    }
    match wi.w {
        W16 => {
            let t = (k.abs() - 128).abs();
            (2..=122).contains(&t)
        }
        W1 => (1..=13).contains(&k.abs()),
        W2 => (1..=28).contains(&k.abs()),
        _ => k.abs() >= 2,
    }
}

fn build_layout(hi: i32, lo: i32, pil: &[i32], lay: &mut Layout, shift: i32) {
    lay.pilot_k.extend(pil.iter().map(|p| p + shift));
    for k in -hi..=hi {
        if k.abs() < lo || pil.contains(&k) {
            continue;
        }
        lay.data_k.push(k + shift);
    }
}

const P8: [i32; 8] = [-103, -75, -39, -11, 11, 39, 75, 103];

fn make_info(w: usize) -> WidthInfo {
    let mut wi = WidthInfo {
        w,
        n: nfft(w),
        ..WidthInfo::default()
    };
    match w {
        W1 => {
            wi.used_hi = 13;
            build_layout(13, 1, &[-7, 7], &mut wi.data, 0);
            (wi.ncol, wi.nrow) = (6, 4);
            (wi.sig_syms, wi.sig_info_bits, wi.stf_samples, wi.ltf_syms) = (6, 36, 640, 4);
        }
        W2 => {
            wi.used_hi = 28;
            build_layout(28, 1, &[-21, -7, 7, 21], &mut wi.data, 0);
            (wi.ncol, wi.nrow) = (13, 4);
            (wi.sig_syms, wi.sig_info_bits, wi.stf_samples, wi.ltf_syms) = (2, 52, 320, 2);
        }
        W4 => {
            wi.used_hi = 58;
            build_layout(58, 2, &[-53, -25, -11, 11, 25, 53], &mut wi.data, 0);
            (wi.ncol, wi.nrow) = (18, 6);
            (wi.sig_syms, wi.sig_info_bits, wi.stf_samples, wi.ltf_syms) = (2, 52, 320, 2);
        }
        W8 => {
            wi.used_hi = 122;
            build_layout(122, 2, &P8, &mut wi.data, 0);
            (wi.ncol, wi.nrow) = (26, 9);
            (wi.sig_syms, wi.sig_info_bits, wi.stf_samples, wi.ltf_syms) = (2, 52, 640, 2);
        }
        _ => {
            wi.used_hi = 250;
            let (mut lo8, mut hi8) = (Layout::default(), Layout::default());
            build_layout(122, 2, &P8, &mut lo8, -128);
            build_layout(122, 2, &P8, &mut hi8, 128);
            wi.data.data_k = lo8.data_k;
            wi.data.data_k.extend(hi8.data_k);
            wi.data.pilot_k = lo8.pilot_k;
            wi.data.pilot_k.extend(hi8.pilot_k);
            (wi.ncol, wi.nrow) = (26, 18);
            (wi.sig_syms, wi.sig_info_bits, wi.stf_samples, wi.ltf_syms) = (2, 52, 1280, 2);
        }
    }
    wi.data.pilot_k.sort_unstable();
    wi.nsd = wi.data.data_k.len();
    wi.n_used = wi.nsd + wi.data.pilot_k.len();
    if w == W1 {
        wi.sig.push(wi.data.clone());
        (wi.sig_ncbps, wi.sig_ncol, wi.sig_nrow) = (24, 6, 4);
    } else {
        let mut base = Layout::default();
        build_layout(28, 1, &[-21, -7, 7, 21], &mut base, 0);
        let shifts: &[i32] = match w {
            W2 => &[0],
            W4 => &[-32, 32],
            W8 => &[-96, -32, 32, 96],
            _ => &[-224, -160, -96, -32, 32, 96, 160, 224],
        };
        for &s in shifts {
            let l = Layout {
                data_k: base
                    .data_k
                    .iter()
                    .map(|&k| if used_tone(&wi, k + s) { k + s } else { 0 })
                    .collect(),
                pilot_k: base
                    .pilot_k
                    .iter()
                    .filter(|&&k| used_tone(&wi, k + s))
                    .map(|&k| k + s)
                    .collect(),
            };
            wi.sig.push(l);
        }
        (wi.sig_ncbps, wi.sig_ncol, wi.sig_nrow) = (52, 13, 4);
    }
    wi
}

/// The tables of a width (clamped to 1 - 16 MHz).
pub fn info(w: usize) -> &'static WidthInfo {
    static T: OnceLock<Vec<WidthInfo>> = OnceLock::new();
    &T.get_or_init(|| (0..NUM_WIDTHS).map(make_info).collect())[w.min(4)]
}

/// Cached FFT plans.
pub fn fft_plan(n: usize, inverse: bool) -> Arc<dyn Fft<f32>> {
    use std::sync::Mutex;
    static P: OnceLock<Mutex<FftPlanner<f32>>> = OnceLock::new();
    let m = P.get_or_init(|| Mutex::new(FftPlanner::new()));
    let mut p = match m.lock() {
        Ok(g) => g,
        Err(e) => e.into_inner(),
    };
    if inverse {
        p.plan_fft_inverse(n)
    } else {
        p.plan_fft_forward(n)
    }
}

/// Short training field spectrum: the 2 MHz sequence in every 2 MHz of the channel (the 11ac phase rotations are not applied).
pub fn stf_spectrum(w: usize, x: &mut [Complex32]) {
    let n = nfft(w);
    x[..n].iter_mut().for_each(|v| *v = Complex32::default());
    let mut put = |k: i32, v: i32| {
        if v != 0 {
            x[bin(k, n)] = Complex32::new(v as f32, v as f32);
        }
    };
    match w {
        W1 => {
            for k in [-12, -8, -4, 4, 8, 12] {
                put(k, stf2(k));
            }
        }
        W2 => {
            for k in (-24..=24).step_by(4) {
                put(k, stf2(k));
            }
        }
        _ => {
            let centres: &[i32] = match w {
                W4 => &[-32, 32],
                W8 => &[-96, -32, 32, 96],
                _ => &[-224, -160, -96, -32, 32, 96, 160, 224],
            };
            for &c in centres {
                for p in (-24..=24).step_by(4) {
                    if p != 0 {
                        put(c + p, stf2(p));
                    }
                }
            }
        }
    }
}

/// Long training field: +-1 on every used tone of the width.
pub fn ltf_spectrum(w: usize) -> Vec<f32> {
    let n = nfft(w);
    let mut l = vec![0.0f32; n];
    let hi = info(w).used_hi;
    for k in -hi..=hi {
        let v = match w {
            W1 => {
                if k.abs() <= 13 {
                    ltf2(k)
                } else {
                    0
                }
            }
            W2 => ltf2(k),
            W4 => ltf4(k),
            W8 => ltf8(k),
            _ => ltf16(k),
        };
        if v != 0 {
            l[bin(k, n)] = v as f32;
        }
    }
    l
}

pub fn stf_scale(w: usize) -> f32 {
    let mut x = vec![Complex32::default(); nfft(w)];
    stf_spectrum(w, &mut x);
    let e: f64 = x.iter().map(|v| v.norm_sqr() as f64).sum();
    (1.0 / e.sqrt()) as f32
}

pub fn sym_scale(w: usize) -> f32 {
    (1.0 / (info(w).n_used as f64).sqrt()) as f32
}

/// One long training symbol in time (N samples).
pub fn ltf_time(w: usize) -> Vec<Complex32> {
    let mut x: Vec<Complex32> = ltf_spectrum(w)
        .iter()
        .map(|&v| Complex32::new(v, 0.0))
        .collect();
    fft_plan(x.len(), true).process(&mut x);
    let g = sym_scale(w);
    x.iter_mut().for_each(|v| *v *= g);
    x
}

/// The short training field in time (N samples, four 8 us periods).
pub fn stf_time(w: usize) -> Vec<Complex32> {
    let mut x = vec![Complex32::default(); nfft(w)];
    stf_spectrum(w, &mut x);
    fft_plan(x.len(), true).process(&mut x);
    let g = stf_scale(w);
    x.iter_mut().for_each(|v| *v *= g);
    x
}

// ---------------------------------------------------------------- coding

/// SIG CRC: x^4 + x + 1, preset to ones, sent inverted, MSB first.
pub fn crc4(bits: &[u8]) -> u8 {
    let mut c = 0xFu8;
    for &b in bits {
        let fb = ((c >> 3) & 1) ^ (b & 1);
        c = (c << 1) & 0xF;
        if fb != 0 {
            c ^= 0x3;
        }
    }
    !c & 0xF
}

/// The data scrambler x^7 + x^4 + 1 from a 7 bit state.
pub fn scrambler_seq(seed: u8, n: usize) -> Vec<u8> {
    let mut h = [0u8; 7];
    for (i, v) in h.iter_mut().enumerate() {
        *v = seed >> i & 1;
    }
    (0..n)
        .map(|_| {
            let b = h[3] ^ h[6];
            h.copy_within(0..6, 1);
            h[0] = b;
            b
        })
        .collect()
}

/// The same sequence recovered from its own first 7 bits.
pub fn scrambler_from(first7: &[u8], n: usize) -> Vec<u8> {
    let mut h = [0u8; 7];
    for i in 0..7 {
        h[i] = first7[6 - i] & 1;
    }
    (0..n)
        .map(|i| {
            if i < 7 {
                return first7[i] & 1;
            }
            let b = h[3] ^ h[6];
            h.copy_within(0..6, 1);
            h[0] = b;
            b
        })
        .collect()
}

/// Pilot polarity p_n: +1 / -1, period 127.
pub fn pilot_polarity(n: usize) -> i32 {
    static S: OnceLock<Vec<u8>> = OnceLock::new();
    let s = S.get_or_init(|| scrambler_seq(0x7F, 127));
    if s[n % 127] != 0 { -1 } else { 1 }
}

fn parity(v: u32) -> u8 {
    (v.count_ones() & 1) as u8
}

/// BCC K = 7, 133 / 171 octal, A then B per input bit.
pub fn conv_encode(bits: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(bits.len() * 2);
    let mut reg = 0u32;
    for &b in bits {
        reg = (reg >> 1) | u32::from(b & 1) << 6;
        out.push(parity(reg & 0x5B));
        out.push(parity(reg & 0x79));
    }
    out
}

/// Soft Viterbi decoder (llr > 0: bit 1, 0 = erased); llr.len() / 2 bits out, the trellis ends in state 0.
pub fn viterbi(llr: &[f32]) -> Vec<u8> {
    static TAB: OnceLock<[[[u8; 64]; 2]; 2]> = OnceLock::new();
    let tab = TAB.get_or_init(|| {
        let mut t = [[[0u8; 64]; 2]; 2];
        for b in 0..2 {
            for s in 0..64 {
                let r = (b << 6 | s) as u32;
                t[0][b][s] = parity(r & 0x5B);
                t[1][b][s] = parity(r & 0x79);
            }
        }
        t
    });
    let n = llr.len() / 2;
    let mut dec = vec![0u8; n * 64];
    let mut pm = [-1e9f32; 64];
    pm[0] = 0.0;
    let mut nm = [0f32; 64];
    for i in 0..n {
        let (l0, l1) = (llr[2 * i], llr[2 * i + 1]);
        let (l0, l1) = (
            if l0.is_finite() { l0 } else { 0.0 },
            if l1.is_finite() { l1 } else { 0.0 },
        );
        for ns in 0..64 {
            let b = ns >> 5;
            let mut best = -1e30f32;
            let mut bd = 0u8;
            for d in 0..2 {
                let s = (ns & 0x1F) << 1 | d;
                let m = pm[s]
                    + if tab[0][b][s] != 0 { l0 } else { -l0 }
                    + if tab[1][b][s] != 0 { l1 } else { -l1 };
                if m > best {
                    best = m;
                    bd = d as u8;
                }
            }
            nm[ns] = best;
            dec[i * 64 + ns] = bd;
        }
        let mx = nm.iter().copied().fold(f32::MIN, f32::max);
        for s in 0..64 {
            pm[s] = nm[s] - mx;
        }
    }
    let mut out = vec![0u8; n];
    let mut s = 0usize;
    for i in (0..n).rev() {
        out[i] = (s >> 5) as u8;
        s = (s & 0x1F) << 1 | dec[i * 64 + s] as usize;
    }
    out
}

/// First interleaver permutation: coded bit k of a symbol -> its position.
pub fn interleave(ncol: usize, nrow: usize, k: usize) -> usize {
    nrow * (k % ncol) + k / ncol
}

/// Both permutations for one spatial stream.
pub fn interleave_j(ncol: usize, nrow: usize, ncbps: usize, nbpscs: usize, k: usize) -> usize {
    let i = nrow * (k % ncol) + k / ncol;
    let s = (nbpscs / 2).max(1);
    s * (i / s) + (i + ncbps - ncol * i / ncbps) % s
}

fn punct_pattern(num: u32, den: u32) -> &'static [u8] {
    match (num, den) {
        (2, 3) => &[1, 1, 1, 0],
        (3, 4) => &[1, 1, 1, 0, 0, 1],
        (5, 6) => &[1, 1, 1, 0, 0, 1, 1, 0, 0, 1],
        _ => &[1, 1],
    }
}

pub fn puncture(coded: &[u8], num: u32, den: u32) -> Vec<u8> {
    let p = punct_pattern(num, den);
    coded
        .iter()
        .enumerate()
        .filter(|(i, _)| p[i % p.len()] != 0)
        .map(|(_, &b)| b)
        .collect()
}

pub fn depuncture(llr: &[f32], num: u32, den: u32, half_rate_len: usize) -> Vec<f32> {
    let p = punct_pattern(num, den);
    let mut o = vec![0f32; half_rate_len];
    let mut at = 0;
    for (i, v) in o.iter_mut().enumerate() {
        if at >= llr.len() {
            break;
        }
        if p[i % p.len()] != 0 {
            *v = llr[at];
            at += 1;
        }
    }
    o
}

fn gray(m: u32) -> u32 {
    m ^ (m >> 1)
}
fn gray_inverse(mut g: u32) -> u32 {
    let mut m = g;
    while g > 0 {
        g >>= 1;
        m ^= g;
    }
    m
}
fn qam_norm(nb: usize) -> f32 {
    match nb {
        1 => 1.0,
        2 => 1.0 / 2f32.sqrt(),
        4 => 1.0 / 10f32.sqrt(),
        6 => 1.0 / 42f32.sqrt(),
        _ => 1.0 / 170f32.sqrt(),
    }
}

/// Gray mapped square QAM, 802.11 normalisation: the first nb/2 bits give I, the rest Q (BPSK: one bit on I).
pub fn map_qam(b: &[u8], nb: usize) -> Complex32 {
    if nb <= 1 {
        return Complex32::new(if b[0] != 0 { 1.0 } else { -1.0 }, 0.0);
    }
    let na = nb / 2;
    let (mut gi, mut gq) = (0u32, 0u32);
    for i in 0..na {
        gi = gi << 1 | u32::from(b[i] & 1);
        gq = gq << 1 | u32::from(b[na + i] & 1);
    }
    let l = (1i32 << na) - 1;
    let lev = |g: u32| (2 * gray_inverse(g) as i32 - l) as f32;
    let a = qam_norm(nb);
    Complex32::new(lev(gi) * a, lev(gq) * a)
}

/// Max-log soft bits of one tone (llr > 0: bit 1).
pub fn demap_qam(z: Complex32, nvar: f32, nb: usize, llr: &mut [f32]) {
    let a = qam_norm(nb);
    let nv = (nvar / (a * a)).max(1e-9);
    let na = if nb <= 1 { 1 } else { nb / 2 };
    let l = 1usize << na;
    let axes = if nb <= 1 { 1 } else { 2 };
    for axis in 0..axes {
        let v = if axis == 0 { z.re } else { z.im } / a;
        let mut d0 = [1e30f32; 4];
        let mut d1 = [1e30f32; 4];
        for m in 0..l {
            let g = gray(m as u32);
            let lev = (2 * m as i32 - (l as i32 - 1)) as f32;
            let d = (v - lev) * (v - lev);
            for i in 0..na {
                if g >> (na - 1 - i) & 1 != 0 {
                    d1[i] = d1[i].min(d);
                } else {
                    d0[i] = d0[i].min(d);
                }
            }
        }
        for i in 0..na {
            llr[axis * na + i] = (d0[i] - d1[i]) / (2.0 * nv);
        }
    }
}

// ---------------------------------------------------------------- MCS

#[derive(Clone, Copy, Debug)]
pub struct Mcs {
    pub nbpscs: usize,
    pub num: u32,
    pub den: u32,
    pub rep: bool,
    pub name: &'static str,
}

pub fn mcs_info(mcs: u32) -> Mcs {
    const T: [Mcs; 11] = [
        Mcs {
            nbpscs: 1,
            num: 1,
            den: 2,
            rep: false,
            name: "BPSK 1/2",
        },
        Mcs {
            nbpscs: 2,
            num: 1,
            den: 2,
            rep: false,
            name: "QPSK 1/2",
        },
        Mcs {
            nbpscs: 2,
            num: 3,
            den: 4,
            rep: false,
            name: "QPSK 3/4",
        },
        Mcs {
            nbpscs: 4,
            num: 1,
            den: 2,
            rep: false,
            name: "16-QAM 1/2",
        },
        Mcs {
            nbpscs: 4,
            num: 3,
            den: 4,
            rep: false,
            name: "16-QAM 3/4",
        },
        Mcs {
            nbpscs: 6,
            num: 2,
            den: 3,
            rep: false,
            name: "64-QAM 2/3",
        },
        Mcs {
            nbpscs: 6,
            num: 3,
            den: 4,
            rep: false,
            name: "64-QAM 3/4",
        },
        Mcs {
            nbpscs: 6,
            num: 5,
            den: 6,
            rep: false,
            name: "64-QAM 5/6",
        },
        Mcs {
            nbpscs: 8,
            num: 3,
            den: 4,
            rep: false,
            name: "256-QAM 3/4",
        },
        Mcs {
            nbpscs: 8,
            num: 5,
            den: 6,
            rep: false,
            name: "256-QAM 5/6",
        },
        Mcs {
            nbpscs: 1,
            num: 1,
            den: 2,
            rep: true,
            name: "BPSK 1/2 x2",
        },
    ];
    T[mcs.min(10) as usize]
}

/// The combinations the standard allows (whole data bits per symbol, the 11ac exceptions).
pub fn mcs_valid(w: usize, mcs: u32, nss: usize) -> bool {
    if mcs > 10 || !(1..=4).contains(&nss) || w >= NUM_WIDTHS {
        return false;
    }
    if mcs == 10 {
        return w == W1;
    }
    let m = mcs_info(mcs);
    let n = info(w).nsd * m.nbpscs * nss;
    if !(n * m.num as usize).is_multiple_of(m.den as usize) {
        return false;
    }
    !((w == W8 && mcs == 6 && nss == 3) || (w == W16 && mcs == 9 && nss == 3))
}

pub fn data_bits_per_sym(w: usize, mcs: u32, nss: usize) -> usize {
    if !mcs_valid(w, mcs, nss) {
        return 0;
    }
    let m = mcs_info(mcs);
    let mut n = info(w).nsd * m.nbpscs * nss;
    if m.rep {
        n /= 2;
    }
    n * m.num as usize / m.den as usize
}

/// BCC encoders: one per 2400 data bits per symbol (unverified for S1G).
pub fn encoders(w: usize, mcs: u32, nss: usize) -> usize {
    let nd = data_bits_per_sym(w, mcs, nss);
    if nd == 0 { 1 } else { nd.div_ceil(2400) }
}

pub fn data_symbols(w: usize, mcs: u32, len: usize, nss: usize, stbc: bool) -> usize {
    let nd = data_bits_per_sym(w, mcs, nss);
    if nd == 0 {
        return 0;
    }
    let bits = 8 + 8 * len + 6 * encoders(w, mcs, nss);
    let mut n = bits.div_ceil(nd);
    if stbc && n & 1 == 1 {
        n += 1;
    }
    n
}

pub fn data_rate_mbps(w: usize, mcs: u32, nss: usize, sgi: bool) -> f64 {
    let nd = data_bits_per_sym(w, mcs, nss);
    nd as f64 / if sgi { 36.0 } else { 40.0 }
}

pub fn sym_len(w: usize, sgi: bool) -> usize {
    let n = nfft(w);
    if sgi { n + n / 8 } else { n + n / 4 }
}

// ---------------------------------------------------------------- SIG

#[derive(Clone, Debug, PartialEq)]
pub struct Sig {
    pub w: usize,
    pub pre: u8,
    pub mcs: u32,
    pub len: usize,
    pub agg: bool,
    pub nsts: usize,
    pub sgi: bool,
    pub id: u32,
    pub ul: bool,
    pub stbc: bool,
    pub ldpc: bool,
    pub ldpc_extra: bool,
    pub smoothing: bool,
    pub travel_pilots: bool,
    pub ndp: bool,
    pub beamformed: bool,
    pub resp: u32,
}

impl Default for Sig {
    fn default() -> Self {
        Sig {
            w: 0,
            pre: PRE_SHORT,
            mcs: 0,
            len: 0,
            agg: false,
            nsts: 0,
            sgi: false,
            id: 0,
            ul: false,
            stbc: false,
            ldpc: false,
            ldpc_extra: false,
            smoothing: true,
            travel_pilots: false,
            ndp: false,
            beamformed: false,
            resp: 0,
        }
    }
}

impl Sig {
    pub fn nss(&self) -> usize {
        if self.stbc {
            self.nsts.div_ceil(2)
        } else {
            self.nsts + 1
        }
    }
}

fn put_bits(v: &mut [u8], at: usize, x: u32, n: usize) {
    for i in 0..n {
        v[at + i] = (x >> i & 1) as u8;
    }
}
fn get_bits(v: &[u8], at: usize, n: usize) -> u32 {
    (0..n).fold(0, |a, i| a | u32::from(v[at + i] & 1) << i)
}

/// Long training fields for Nsts space-time streams: 1, 2, 4, 4.
pub fn ltf_count(nsts: usize) -> usize {
    match nsts {
        0 => 1,
        1 => 2,
        _ => 4,
    }
}

/// Full-GI symbols between the SIG field and the data.
pub fn extra_syms(pre: u8, nsts: usize) -> usize {
    if pre == PRE_LONG {
        2 + ltf_count(nsts)
    } else {
        ltf_count(nsts) - 1
    }
}

/// SIG bits with CRC-4 and tail.
pub fn sig_bits(s: &Sig) -> Vec<u8> {
    let wi = info(s.w);
    let mut b = vec![0u8; wi.sig_info_bits];
    let f = |x: bool| u32::from(x);
    if s.w == W1 {
        put_bits(&mut b, 0, s.nsts as u32, 2);
        put_bits(&mut b, 2, f(s.sgi), 1);
        put_bits(&mut b, 3, f(s.ldpc), 1);
        put_bits(&mut b, 4, f(s.ldpc_extra), 1);
        put_bits(&mut b, 5, f(s.stbc), 1);
        put_bits(&mut b, 6, 1, 1);
        put_bits(&mut b, 7, s.mcs, 4);
        put_bits(&mut b, 11, f(s.agg), 1);
        put_bits(&mut b, 12, s.len as u32, 9);
        put_bits(&mut b, 21, s.resp, 2);
        put_bits(&mut b, 23, f(s.smoothing), 1);
        put_bits(&mut b, 24, f(s.travel_pilots), 1);
        put_bits(&mut b, 25, f(s.ndp), 1);
    } else {
        put_bits(&mut b, 0, f(s.pre != PRE_LONG), 1);
        put_bits(&mut b, 1, f(s.stbc), 1);
        put_bits(&mut b, 2, f(s.ul), 1);
        put_bits(&mut b, 3, (s.w - 1) as u32, 2);
        put_bits(&mut b, 5, s.nsts as u32, 2);
        put_bits(&mut b, 7, s.id, 9);
        put_bits(&mut b, 16, f(s.sgi), 1);
        put_bits(&mut b, 17, f(s.ldpc), 1);
        put_bits(&mut b, 18, f(s.ldpc_extra), 1);
        put_bits(&mut b, 19, s.mcs, 4);
        put_bits(&mut b, 23, f(s.smoothing), 1);
        put_bits(&mut b, 24, f(s.agg), 1);
        put_bits(&mut b, 25, s.len as u32, 9);
        put_bits(&mut b, 34, s.resp, 2);
        put_bits(&mut b, 36, f(s.travel_pilots), 1);
        put_bits(&mut b, 37, f(s.ndp), 1);
        put_bits(&mut b, 38, f(s.beamformed), 1);
        put_bits(&mut b, 39, 7, 3);
    }
    let info_len = if s.w == W1 { 26 } else { 42 };
    let c = crc4(&b[..info_len]);
    for i in 0..4 {
        b[info_len + i] = c >> (3 - i) & 1;
    }
    b
}

/// Reads a decoded SIG field; None when the CRC, tail, bandwidth field or MCS / stream check fails.
pub fn parse_sig(bits: &[u8], w: usize, pre: u8) -> Option<Sig> {
    let wi = info(w);
    if bits.len() < wi.sig_info_bits {
        return None;
    }
    let info_len = if w == W1 { 26 } else { 42 };
    let c = crc4(&bits[..info_len]);
    let r = (0..4).fold(0u8, |a, i| a << 1 | (bits[info_len + i] & 1));
    if r != c
        || bits[info_len + 4..wi.sig_info_bits]
            .iter()
            .any(|b| b & 1 != 0)
    {
        return None;
    }
    let mut s = Sig {
        w,
        ..Sig::default()
    };
    let g = |a, n| get_bits(bits, a, n);
    if w == W1 {
        s.pre = PRE_1M;
        s.nsts = g(0, 2) as usize;
        s.sgi = g(2, 1) != 0;
        s.ldpc = g(3, 1) != 0;
        s.ldpc_extra = g(4, 1) != 0;
        s.stbc = g(5, 1) != 0;
        s.mcs = g(7, 4);
        s.agg = g(11, 1) != 0;
        s.len = g(12, 9) as usize;
        s.resp = g(21, 2);
        s.smoothing = g(23, 1) != 0;
        s.travel_pilots = g(24, 1) != 0;
        s.ndp = g(25, 1) != 0;
        if g(6, 1) == 0 {
            return None;
        }
    } else {
        s.pre = if pre == PRE_LONG { PRE_LONG } else { PRE_SHORT };
        s.stbc = g(1, 1) != 0;
        s.ul = g(2, 1) != 0;
        if g(3, 2) as usize != w - 1 {
            return None;
        }
        s.nsts = g(5, 2) as usize;
        s.id = g(7, 9);
        s.sgi = g(16, 1) != 0;
        s.ldpc = g(17, 1) != 0;
        s.ldpc_extra = g(18, 1) != 0;
        s.mcs = g(19, 4);
        s.smoothing = g(23, 1) != 0;
        s.agg = g(24, 1) != 0;
        s.len = g(25, 9) as usize;
        s.resp = g(34, 2);
        s.travel_pilots = g(36, 1) != 0;
        s.ndp = g(37, 1) != 0;
        s.beamformed = g(38, 1) != 0;
        if g(39, 3) != 7 || (s.pre == PRE_LONG && g(0, 1) != 0) {
            return None;
        }
    }
    if s.stbc && s.nsts & 1 == 0 {
        return None;
    }
    if s.mcs > 10 || (!s.ndp && !mcs_valid(w, s.mcs, s.nss())) {
        return None;
    }
    Some(s)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_and_coding() {
        let n: Vec<usize> = (0..5).map(|w| info(w).nsd).collect();
        assert_eq!(n, [24, 52, 108, 234, 468]);
        // published S1G rates (one stream, 8 us GI): 1 MHz MCS 0 0.3 Mbit/s, 2 MHz MCS 8 7.8, 16 MHz MCS 9 78
        assert!((data_rate_mbps(W1, 0, 1, false) - 0.3).abs() < 1e-9);
        assert!((data_rate_mbps(W2, 8, 1, false) - 7.8).abs() < 1e-9);
        assert!((data_rate_mbps(W16, 9, 1, false) - 78.0).abs() < 1e-9);
        assert!(!mcs_valid(W2, 9, 1) && mcs_valid(W2, 9, 3));
        let bits: Vec<u8> = scrambler_seq(0x33, 200);
        let llr: Vec<f32> = conv_encode(&[bits.clone(), vec![0; 6]].concat())
            .iter()
            .map(|&b| if b != 0 { 1.0 } else { -1.0 })
            .collect();
        assert_eq!(&viterbi(&llr)[..200], &bits[..]);
        let s = scrambler_seq(0x5D, 100);
        assert_eq!(scrambler_from(&s[..7], 100), s);
        for nb in [1, 2, 4, 6, 8] {
            for v in 0..(1u32 << nb) {
                let b: Vec<u8> = (0..nb).map(|i| (v >> i & 1) as u8).collect();
                let mut l = [0f32; 8];
                demap_qam(map_qam(&b, nb), 0.01, nb, &mut l);
                for i in 0..nb {
                    assert_eq!(l[i] > 0.0, b[i] != 0);
                }
            }
        }
        for w in 0..5 {
            let s = Sig {
                w,
                pre: if w == 0 { PRE_1M } else { PRE_SHORT },
                mcs: if w == 0 { 10 } else { 2 },
                len: 77,
                id: 33 * w as u32,
                ..Sig::default()
            };
            assert_eq!(parse_sig(&sig_bits(&s), w, s.pre), Some(s.clone()));
        }
    }
}
