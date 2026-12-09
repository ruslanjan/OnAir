// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow (IEEE 802.11ah, S1G) physical layer: the OFDM layouts of the 1, 2, 4, 8 and 16 MHz channels, the training fields, the
// MCS table, CRC-4, scrambler, BCC (rate 1/2 with 2/3, 3/4, 5/6 puncturing) and its Viterbi decoder, the interleaver, BPSK to 256-QAM
// and the SIG fields of the S1G_1M, S1G_SHORT and S1G_LONG preambles. IEEE 802.11-2020 clause 23 (the 802.11ac VHT PHY clocked down
// by 10: 31.25 kHz tones, 40 us symbols). Port of core/src/halow/halow_phy.cpp, halow_code.cpp and halow_sig.cpp.
//
// One tone grid for every width: tone k is FFT bin k whatever the sample rate, so 1 / 2 / 4 MHz are handled on a 128-point grid at
// 4 Msps, 8 MHz on 256 points at 8 Msps, 16 MHz on 512 points at 16 Msps (two 8 MHz halves around +-128 tones).
//
// As in the C++ (see its README): written from public descriptions without the standard at hand; the 4 / 8 / 16 MHz LTF sequences,
// the SIG bit positions of the short / long preambles, the pilot values and the 2-encoder parsing are unverified against real radios.

use super::*;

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

pub(super) fn parity(v: u32) -> u8 {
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

pub(super) fn punct_pattern(num: u32, den: u32) -> &'static [u8] {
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

pub(super) fn gray(m: u32) -> u32 {
    m ^ (m >> 1)
}

pub(super) fn gray_inverse(mut g: u32) -> u32 {
    let mut m = g;
    while g > 0 {
        g >>= 1;
        m ^= g;
    }
    m
}

pub(super) fn qam_norm(nb: usize) -> f32 {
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
