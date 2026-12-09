// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Stage 1 (every sample): sliding lag-16 autocorrelation of the short training; a plateau of |C|^2 / P^2 above 0.5 triggers.
// Stage 2 (a few hundred samples later): coarse carrier offset from the plateau, cross-correlation with the long training
// symbol to find its start, fine offset from the two long symbols, channel estimate, SIGNAL decode. Stage 3 (when the whole
// frame is in the buffer): DATA symbols, soft Viterbi, descramble, FCS (CRC-32).

use super::*;

pub(super) fn bin(k: i32) -> usize {
    ((k + FFT as i32) % FFT as i32) as usize
}

pub(super) fn is_pilot(k: i32) -> bool {
    PILOT_K.contains(&k)
}

/// p_n, +1 or -1 (n mod 127), Equation 17-25.
pub fn pilot_polarity(n: i64) -> i32 {
    static P: LazyLock<Vec<i8>> = LazyLock::new(|| {
        let mut st = 0x7Fu32;
        (0..127)
            .map(|_| {
                let fb = ((st >> 6) & 1) ^ ((st >> 3) & 1);
                st = ((st << 1) | fb) & 0x7F;
                if fb != 0 { -1 } else { 1 }
            })
            .collect()
    });
    P[n.rem_euclid(127) as usize] as i32
}

pub(super) fn to_time(x: &[Complex32; FFT]) -> [Complex32; FFT] {
    let mut t = *x;
    FFTS.1.process(&mut t);
    let s = 1.0 / 52f32.sqrt();
    t.iter_mut().for_each(|v| *v *= s);
    t
}

/// The 64 time samples of one long training symbol.
pub fn ltf_symbol() -> &'static [Complex32; FFT] {
    static V: LazyLock<[Complex32; FFT]> = LazyLock::new(|| {
        let mut x = [Complex32::default(); FFT];
        for k in -26..=26 {
            x[bin(k)] = Complex32::new(LTF[(k + 26) as usize] as f32, 0.0);
        }
        to_time(&x)
    });
    &V
}

pub(super) fn parity(v: u32) -> u8 {
    (v.count_ones() & 1) as u8
}

/// Rate 1/2: bit A (g0 = 133) then bit B (g1 = 171) for every input bit, from state 0.
pub fn conv_encode(bits: &[u8]) -> Vec<u8> {
    let mut o = Vec::with_capacity(bits.len() * 2);
    let mut s = 0u32;
    for &b in bits {
        let reg = (b as u32 & 1) | (s << 1);
        o.push(parity(reg & 0x6D));
        o.push(parity(reg & 0x4F));
        s = reg & 0x3F;
    }
    o
}

/// Soft Viterbi (> 0: a one), start and end in state 0: `n` bits into `out`.
pub fn viterbi(soft: &[f32], n: usize, out: &mut [u8]) {
    const NEG: f32 = -1e30;
    let n = n.min(soft.len() / 2).min(out.len());
    let mut dec = vec![0u64; n];
    let mut m = [NEG; 64];
    let mut nm = [0f32; 64];
    m[0] = 0.0;
    let mut oa = [[0u8; 2]; 64];
    let mut ob = [[0u8; 2]; 64];
    for s in 0..64u32 {
        for b in 0..2u32 {
            let reg = b | (s << 1);
            oa[s as usize][b as usize] = parity(reg & 0x6D);
            ob[s as usize][b as usize] = parity(reg & 0x4F);
        }
    }
    let clean = |v: f32| {
        if v.is_finite() {
            v.clamp(-1e9, 1e9)
        } else {
            0.0
        }
    };
    for i in 0..n {
        let a = clean(soft[2 * i]);
        let bb = clean(soft[2 * i + 1]);
        let mut d = 0u64;
        for ns in 0..64usize {
            let b = ns & 1;
            let mut best = NEG;
            let mut bt = 0;
            for t in 0..2 {
                let ps = (ns >> 1) | (t << 5);
                if m[ps] <= NEG {
                    continue;
                }
                let v = m[ps]
                    + if oa[ps][b] != 0 { a } else { -a }
                    + if ob[ps][b] != 0 { bb } else { -bb };
                if v > best {
                    best = v;
                    bt = t;
                }
            }
            nm[ns] = best;
            d |= (bt as u64) << ns;
        }
        dec[i] = d;
        // keep the metrics small
        let mx = nm.iter().copied().fold(NEG, f32::max);
        for s in 0..64 {
            m[s] = if nm[s] <= NEG { NEG } else { nm[s] - mx };
        }
    }
    let mut s = 0usize;
    for i in (0..n).rev() {
        out[i] = (s & 1) as u8;
        s = (s >> 1) | ((((dec[i] >> s) & 1) as usize) << 5);
    }
}

/// x^7 + x^4 + 1 (clause 17.3.5.5); the same call descrambles.
pub fn scramble(bits: &mut [u8], state: u8) {
    let mut st = state as u32 & 0x7F;
    for b in bits.iter_mut() {
        let fb = ((st >> 6) & 1) ^ ((st >> 3) & 1);
        st = ((st << 1) | fb) & 0x7F;
        *b ^= fb as u8;
    }
}

/// CRC-32 of IEEE 802.3.
pub fn crc32(p: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in p {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

pub(super) fn put_symbol(out: &mut Vec<Complex32>, coded: &[u8], qpsk: bool, pol: i32) {
    let mut x = [Complex32::default(); FFT];
    if qpsk {
        let mut il = [0u8; 96];
        for k in 0..96 {
            il[6 * (k % 16) + k / 16] = coded[k];
        }
        let a = std::f32::consts::FRAC_1_SQRT_2;
        for j in 0..48 {
            x[bin(DATA_K[j])] = Complex32::new(
                if il[2 * j] != 0 { a } else { -a },
                if il[2 * j + 1] != 0 { a } else { -a },
            );
        }
    } else {
        for k in 0..48 {
            let j = 3 * (k % 16) + k / 16;
            x[bin(DATA_K[j])] = Complex32::new(if coded[k] != 0 { 1.0 } else { -1.0 }, 0.0);
        }
    }
    for i in 0..4 {
        x[bin(PILOT_K[i])] = Complex32::new((PILOT_BASE[i] * pol) as f32, 0.0);
    }
    let t = to_time(&x);
    out.extend_from_slice(&t[FFT - CP..]);
    out.extend_from_slice(&t);
}

/// The whole PPDU (preamble, SIGNAL, DATA) for `mpdu` (FCS included). BPSK 1/2 or, with `qpsk`, QPSK 1/2.
pub fn tx_ppdu(mpdu: &[u8], seed: u8, qpsk: bool) -> Vec<Complex32> {
    let mut out = Vec::new();
    const STF: [(i8, i8); 53] = {
        let mut t = [(0i8, 0i8); 53];
        let pos: [(usize, i8); 12] = [
            (2, 1),
            (6, -1),
            (10, 1),
            (14, -1),
            (18, -1),
            (22, 1),
            (30, -1),
            (34, -1),
            (38, 1),
            (42, 1),
            (46, 1),
            (50, 1),
        ];
        let mut i = 0;
        while i < 12 {
            t[pos[i].0] = (pos[i].1, pos[i].1);
            i += 1;
        }
        t
    };
    let mut s = [Complex32::default(); FFT];
    let sc = (13.0f32 / 6.0).sqrt();
    for k in -26..=26i32 {
        let (a, b) = STF[(k + 26) as usize];
        s[bin(k)] = Complex32::new(a as f32 * sc, b as f32 * sc);
    }
    let st = to_time(&s);
    for i in 0..160 {
        out.push(st[i % FFT]);
    }
    let lt = ltf_symbol();
    out.extend_from_slice(&lt[32..]);
    out.extend_from_slice(lt);
    out.extend_from_slice(lt);
    let len = mpdu.len();
    let mut sig: Vec<u8> = if qpsk {
        vec![0, 1, 0, 1, 0]
    } else {
        vec![1, 1, 0, 1, 0]
    };
    for i in 0..12 {
        sig.push(((len >> i) & 1) as u8);
    }
    let par = sig.iter().fold(0, |a, &b| a ^ b);
    sig.push(par);
    sig.extend([0; 6]);
    put_symbol(&mut out, &conv_encode(&sig), false, pilot_polarity(0));
    let mut d = vec![0u8; 16];
    for &b in mpdu {
        for k in 0..8 {
            d.push((b >> k) & 1);
        }
    }
    let tail_at = d.len();
    let dbps = if qpsk { 48 } else { 24 };
    d.resize((tail_at + 6).div_ceil(dbps) * dbps, 0);
    scramble(&mut d, if seed != 0 { seed } else { 0x5D });
    d[tail_at..tail_at + 6].fill(0);
    let coded = conv_encode(&d);
    let cb = if qpsk { 96 } else { 48 };
    for (s, c) in coded.chunks_exact(cb).enumerate() {
        put_symbol(&mut out, c, qpsk, pilot_polarity(s as i64 + 1));
    }
    out
}
