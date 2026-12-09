// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from the OnAir C++ `core/src/echolink/gsm610.cpp`, which is written from the algorithm description of ETSI EN 300 961
// (GSM 06.10): the 16-bit fixed-point arithmetic of its section 5, preprocessing, LPC analysis, short-term analysis and synthesis
// filters, long-term predictor, RPE grid selection and APCM quantisation. See THIRD_PARTY.md.

use super::*;

fn sat(x: i32) -> Word {
    x.clamp(MIN_WORD, MAX_WORD) as Word
}

pub(super) fn add(a: i32, b: i32) -> Word {
    sat(a + b)
}

pub(super) fn sub(a: i32, b: i32) -> Word {
    sat(a - b)
}

pub(super) fn mult(a: Word, b: Word) -> Word {
    if a == i16::MIN && b == i16::MIN {
        i16::MAX
    } else {
        ((a as i32 * b as i32) >> 15) as Word
    }
}

pub(super) fn mult_r(a: Word, b: Word) -> Word {
    if a == i16::MIN && b == i16::MIN {
        i16::MAX
    } else {
        ((a as i32 * b as i32 + 16384) >> 15) as Word
    }
}

pub(super) fn gabs(a: Word) -> Word {
    if a < 0 {
        if a == i16::MIN { i16::MAX } else { -a }
    } else {
        a
    }
}

pub(super) fn l_add(a: i32, b: i32) -> i32 {
    a.saturating_add(b)
}

/// The number of left shifts that normalise `a` (0 for 0).
fn norm(mut a: i32) -> i32 {
    if a == 0 {
        return 0;
    }
    if a < 0 {
        if a <= -1073741824 {
            return 0;
        }
        a = !a;
    }
    let mut n = 0;
    while a < 0x4000_0000 {
        a <<= 1;
        n += 1;
    }
    n
}

pub(super) fn asr(a: Word, n: i32) -> Word {
    if n >= 16 {
        -((a < 0) as Word)
    } else if n <= -16 {
        0
    } else if n < 0 {
        ((a as i32) << -n) as Word
    } else {
        a >> n
    }
}

pub(super) fn asl(a: Word, n: i32) -> Word {
    if n >= 16 {
        0
    } else if n <= -16 {
        -((a < 0) as Word)
    } else if n < 0 {
        asr(a, -n)
    } else {
        ((a as i32) << n) as Word
    }
}

/// 0 <= num <= denum, 15-bit quotient.
fn gdiv(num: Word, denum: Word) -> Word {
    if num == 0 {
        return 0;
    }
    let (mut l_num, l_denum) = (num as i32, denum as i32);
    let mut d: i32 = 0;
    for _ in 0..15 {
        d <<= 1;
        l_num <<= 1;
        if l_num >= l_denum {
            l_num -= l_denum;
            d += 1;
        }
    }
    d as Word
}

/// `(word)((int32)((uint32)x << n) >> 16)`
fn hi16_shifted(x: i32, n: i32) -> Word {
    ((((x as u32) << n) as i32) >> 16) as Word
}

pub(super) fn autocorrelation(s: &mut [Word; 160], l_acf: &mut [i32; 9]) {
    let smax = s.iter().map(|&x| gabs(x)).max().unwrap_or(0);
    let scalauto = if smax != 0 {
        4 - norm((smax as i32) << 16)
    } else {
        0
    };
    if scalauto > 0 {
        let f = (16384 >> (scalauto - 1)) as Word;
        for x in s.iter_mut() {
            *x = mult_r(*x, f);
        }
    }
    for (k, acf) in l_acf.iter_mut().enumerate() {
        let mut l: i32 = 0;
        for i in k..160 {
            l = l.wrapping_add(s[i] as i32 * s[i - k] as i32);
        }
        *acf = l.wrapping_shl(1);
    }
    if scalauto > 0 {
        for x in s.iter_mut() {
            *x = ((*x as i32) << scalauto) as Word;
        }
    }
}

pub(super) fn reflection_coefficients(l_acf: &[i32; 9], r: &mut [Word; 8]) {
    if l_acf[0] == 0 {
        *r = [0; 8];
        return;
    }
    let temp0 = norm(l_acf[0]);
    let mut acf = [0 as Word; 9];
    for i in 0..9 {
        acf[i] = hi16_shifted(l_acf[i], temp0);
    }
    let mut k = [0 as Word; 9];
    k[1..8].copy_from_slice(&acf[1..8]);
    let mut p = acf;
    for n in 1..=8usize {
        let t = gabs(p[1]);
        if p[0] < t {
            for x in r.iter_mut().skip(n - 1) {
                *x = 0;
            }
            return;
        }
        let mut rv = gdiv(t, p[0]);
        if p[1] > 0 {
            rv = -rv;
        }
        r[n - 1] = rv;
        if n == 8 {
            return;
        }
        p[0] = add(p[0] as i32, mult_r(p[1], rv) as i32);
        for m in 1..=8 - n {
            p[m] = add(p[m + 1] as i32, mult_r(k[m], rv) as i32);
            k[m] = add(k[m] as i32, mult_r(p[m + 1], rv) as i32);
        }
    }
}

pub(super) fn transform_to_lar(r: &mut [Word; 8]) {
    for x in r.iter_mut() {
        let mut t = gabs(*x) as i32;
        t = if t < 22118 {
            t >> 1
        } else if t < 31130 {
            t - 11059
        } else {
            (t - 26112) << 2
        };
        let t = t as Word;
        *x = if *x < 0 { t.wrapping_neg() } else { t };
    }
}

pub(super) fn quantize_lar(lar: &[Word; 8], larc: &mut [i16; 8]) {
    for i in 0..8 {
        let mut t = mult(A[i], lar[i]);
        t = add(t as i32, B[i] as i32);
        t = add(t as i32, 256);
        t >>= 9;
        larc[i] = if t > MAC[i] {
            MAC[i] - MIC[i]
        } else if t < MIC[i] {
            0
        } else {
            t - MIC[i]
        };
    }
}

pub(super) fn decode_lar(larc: &[i16; 8], larpp: &mut [Word; 8]) {
    for i in 0..8 {
        let mut t = ((add(larc[i] as i32, MIC[i] as i32) as i32) << 10) as Word;
        t = sub(t as i32, B[i] as i32 * 2);
        t = mult_r(INVA[i], t);
        larpp[i] = add(t as i32, t as i32);
    }
}

pub(super) fn coeff0_12(j1: &[Word; 8], j: &[Word; 8]) -> [Word; 8] {
    std::array::from_fn(|i| {
        add(
            add((j1[i] >> 2) as i32, (j[i] >> 2) as i32) as i32,
            (j1[i] >> 1) as i32,
        )
    })
}

pub(super) fn coeff13_26(j1: &[Word; 8], j: &[Word; 8]) -> [Word; 8] {
    std::array::from_fn(|i| add((j1[i] >> 1) as i32, (j[i] >> 1) as i32))
}

pub(super) fn coeff27_39(j1: &[Word; 8], j: &[Word; 8]) -> [Word; 8] {
    std::array::from_fn(|i| {
        add(
            add((j1[i] >> 2) as i32, (j[i] >> 2) as i32) as i32,
            (j[i] >> 1) as i32,
        )
    })
}

pub(super) fn larp_to_rp(larp: &mut [Word; 8]) {
    let f = |t: Word| -> Word {
        if t < 11059 {
            ((t as i32) << 1) as Word
        } else if t < 20070 {
            (t as i32 + 11059) as Word
        } else {
            add((t >> 2) as i32, 26112)
        }
    };
    for x in larp.iter_mut() {
        if *x < 0 {
            let t = if *x == i16::MIN { i16::MAX } else { -*x };
            *x = f(t).wrapping_neg();
        } else {
            *x = f(*x);
        }
    }
}

pub(super) fn st_analysis(u: &mut [Word; 8], rp: &[Word; 8], s: &mut [Word]) {
    for x in s.iter_mut() {
        let mut di = *x;
        let mut sav = *x;
        for i in 0..8 {
            let ui = u[i];
            let rpi = rp[i];
            u[i] = sav;
            sav = add(ui as i32, mult_r(rpi, di) as i32);
            di = add(di as i32, mult_r(rpi, ui) as i32);
        }
        *x = di;
    }
}

pub(super) fn st_synthesis(v: &mut [Word; 9], rrp: &[Word; 8], wt: &[Word], sr: &mut [Word]) {
    for (o, &w) in sr.iter_mut().zip(wt) {
        let mut sri = w;
        for i in (0..8).rev() {
            sri = sub(sri as i32, mult_r(rrp[i], v[i]) as i32);
            v[i + 1] = add(v[i] as i32, mult_r(rrp[i], sri) as i32);
        }
        v[0] = sri;
        *o = sri;
    }
}

/// `dp` is the whole history buffer; `base` is the index of dp[0].
pub(super) fn ltp_parameters(d: &[Word], dp: &[Word], base: usize) -> (i16, i16) {
    let dmax = d.iter().take(40).map(|&x| gabs(x)).max().unwrap_or(0);
    let temp = if dmax != 0 {
        norm((dmax as i32) << 16)
    } else {
        0
    };
    let scal = if temp > 6 { 0 } else { 6 - temp };
    let wt: [Word; 40] = std::array::from_fn(|k| d[k] >> scal);
    let mut l_max: i32 = 0;
    let mut nc = 40usize;
    for lambda in 40..=120usize {
        let mut l: i32 = 0;
        for k in 0..40 {
            l = l.wrapping_add(wt[k] as i32 * dp[base + k - lambda] as i32);
        }
        if l > l_max {
            nc = lambda;
            l_max = l;
        }
    }
    l_max = l_max.wrapping_shl(1);
    l_max >>= 6 - scal;
    let mut l_power: i32 = 0;
    for k in 0..40 {
        let t = (dp[base + k - nc] >> 3) as i32;
        l_power = l_power.wrapping_add(t * t);
    }
    l_power = l_power.wrapping_shl(1);
    if l_max <= 0 {
        return (0, nc as i16);
    }
    if l_max >= l_power {
        return (3, nc as i16);
    }
    let t2 = norm(l_power);
    let r = hi16_shifted(l_max, t2);
    let s = hi16_shifted(l_power, t2);
    let mut bc = 0;
    while bc <= 2 {
        if r <= mult(s, DLB[bc]) {
            break;
        }
        bc += 1;
    }
    (bc as i16, nc as i16)
}

pub(super) fn weighting_filter(e: &[Word; 50], x: &mut [Word; 40]) {
    // e[0..50] holds e[-5..44]
    for k in 0..40 {
        let mut l: i32 = 4096;
        for i in 0..11 {
            l = l.wrapping_add(e[k + i] as i32 * H[i] as i32);
        }
        x[k] = sat(l >> 13);
    }
}
