// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GSM 06.10 full-rate speech codec (RPE-LTP, 13 kbit/s), the codec EchoLink carries in its RTP packets (payload type 3).
//!
//! Ported from the OnAir C++ `core/src/echolink/gsm610.cpp`, which is written from the algorithm description of ETSI EN 300 961
//! (GSM 06.10): the 16-bit fixed-point arithmetic of its section 5, preprocessing, LPC analysis, short-term analysis and synthesis
//! filters, long-term predictor, RPE grid selection and APCM quantisation. See THIRD_PARTY.md.
//!
//! Frame: 160 samples of 16-bit PCM at 8 kHz (20 ms) <-> 33 bytes: a 4-bit 0xD signature and the 260 coded bits, most significant bit
//! first (the libgsm "gsm_frame" layout, RTP payload type 3, RFC 3551 section 4.5.8).

// The loops keep the index form of the standard, so that they are easy to compare with it.
#![allow(clippy::needless_range_loop)]

pub const FRAME_SAMPLES: usize = 160;
pub const FRAME_BYTES: usize = 33;

type Word = i16;

const MIN_WORD: i32 = -32768;
const MAX_WORD: i32 = 32767;

fn sat(x: i32) -> Word {
    x.clamp(MIN_WORD, MAX_WORD) as Word
}
fn add(a: i32, b: i32) -> Word {
    sat(a + b)
}
fn sub(a: i32, b: i32) -> Word {
    sat(a - b)
}
fn mult(a: Word, b: Word) -> Word {
    if a == i16::MIN && b == i16::MIN {
        i16::MAX
    } else {
        ((a as i32 * b as i32) >> 15) as Word
    }
}
fn mult_r(a: Word, b: Word) -> Word {
    if a == i16::MIN && b == i16::MIN {
        i16::MAX
    } else {
        ((a as i32 * b as i32 + 16384) >> 15) as Word
    }
}
fn gabs(a: Word) -> Word {
    if a < 0 {
        if a == i16::MIN { i16::MAX } else { -a }
    } else {
        a
    }
}
fn l_add(a: i32, b: i32) -> i32 {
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
fn asr(a: Word, n: i32) -> Word {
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
fn asl(a: Word, n: i32) -> Word {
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

const DLB: [Word; 4] = [6554, 16384, 26214, 32767];
const QLB: [Word; 4] = [3277, 11469, 21299, 32767];
const H: [Word; 11] = [-134, -374, 0, 2054, 5741, 8192, 5741, 2054, 0, -374, -134];
const NRFAC: [Word; 8] = [29128, 26215, 23832, 21846, 20165, 18725, 17476, 16384];
const FAC: [Word; 8] = [18431, 20479, 22527, 24575, 26623, 28671, 30719, 32767];
const A: [Word; 8] = [20480, 20480, 20480, 20480, 13964, 15360, 8534, 9036];
const B: [Word; 8] = [0, 0, 2048, -2560, 94, -1792, -341, -1144];
const MIC: [Word; 8] = [-32, -32, -16, -16, -8, -8, -4, -4];
const MAC: [Word; 8] = [31, 31, 15, 15, 7, 7, 3, 3];
const INVA: [Word; 8] = [13107, 13107, 13107, 13107, 19223, 17476, 31454, 29708];
const LAR_BITS: [u32; 8] = [6, 6, 5, 5, 4, 4, 3, 3];

fn autocorrelation(s: &mut [Word; 160], l_acf: &mut [i32; 9]) {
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

fn reflection_coefficients(l_acf: &[i32; 9], r: &mut [Word; 8]) {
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

fn transform_to_lar(r: &mut [Word; 8]) {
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

fn quantize_lar(lar: &[Word; 8], larc: &mut [i16; 8]) {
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

fn decode_lar(larc: &[i16; 8], larpp: &mut [Word; 8]) {
    for i in 0..8 {
        let mut t = ((add(larc[i] as i32, MIC[i] as i32) as i32) << 10) as Word;
        t = sub(t as i32, B[i] as i32 * 2);
        t = mult_r(INVA[i], t);
        larpp[i] = add(t as i32, t as i32);
    }
}

fn coeff0_12(j1: &[Word; 8], j: &[Word; 8]) -> [Word; 8] {
    std::array::from_fn(|i| {
        add(
            add((j1[i] >> 2) as i32, (j[i] >> 2) as i32) as i32,
            (j1[i] >> 1) as i32,
        )
    })
}
fn coeff13_26(j1: &[Word; 8], j: &[Word; 8]) -> [Word; 8] {
    std::array::from_fn(|i| add((j1[i] >> 1) as i32, (j[i] >> 1) as i32))
}
fn coeff27_39(j1: &[Word; 8], j: &[Word; 8]) -> [Word; 8] {
    std::array::from_fn(|i| {
        add(
            add((j1[i] >> 2) as i32, (j[i] >> 2) as i32) as i32,
            (j[i] >> 1) as i32,
        )
    })
}

fn larp_to_rp(larp: &mut [Word; 8]) {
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

fn st_analysis(u: &mut [Word; 8], rp: &[Word; 8], s: &mut [Word]) {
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

fn st_synthesis(v: &mut [Word; 9], rrp: &[Word; 8], wt: &[Word], sr: &mut [Word]) {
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
fn ltp_parameters(d: &[Word], dp: &[Word], base: usize) -> (i16, i16) {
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

fn weighting_filter(e: &[Word; 50], x: &mut [Word; 40]) {
    // e[0..50] holds e[-5..44]
    for k in 0..40 {
        let mut l: i32 = 4096;
        for i in 0..11 {
            l = l.wrapping_add(e[k + i] as i32 * H[i] as i32);
        }
        x[k] = sat(l >> 13);
    }
}

fn grid_selection(x: &[Word; 40], xm: &mut [Word; 13]) -> i16 {
    let mut em: i32 = 0;
    let mut mc = 0;
    for m in 0..4 {
        let mut l: i32 = 0;
        for i in 0..13 {
            let t = (x[m + 3 * i] >> 2) as i32;
            l = l.wrapping_add(t * t);
        }
        l = l.wrapping_shl(1);
        if m == 0 || l > em {
            em = l;
            mc = m;
        }
    }
    for i in 0..13 {
        xm[i] = x[mc + 3 * i];
    }
    mc as i16
}

fn xmaxc_to_exp_mant(xmaxc: Word) -> (Word, Word) {
    let mut exp: Word = 0;
    if xmaxc > 15 {
        exp = (xmaxc >> 3) - 1;
    }
    let mut mant = xmaxc.wrapping_sub(exp << 3);
    if mant == 0 {
        exp = -4;
        mant = 7;
    } else {
        while mant <= 7 {
            mant = (mant << 1) | 1;
            exp -= 1;
        }
        mant -= 8;
    }
    (exp, mant)
}

fn apcm_quantize(xm: &[Word; 13], xmc: &mut [i16; 13]) -> (Word, Word, i16) {
    let xmax = xm.iter().map(|&x| gabs(x)).max().unwrap_or(0);
    let mut exp: Word = 0;
    let mut temp = xmax >> 9;
    let mut itest = false;
    for _ in 0..=5 {
        itest |= temp <= 0;
        temp >>= 1;
        if !itest {
            exp += 1;
        }
    }
    let xmaxc = add((xmax >> (exp + 5)) as i32, (exp as i32) << 3);
    let (exp, mant) = xmaxc_to_exp_mant(xmaxc);
    let t1 = 6 - exp as i32;
    let t2 = NRFAC[mant as usize];
    for i in 0..13 {
        let mut t = ((xm[i] as i32) << t1) as Word;
        t = mult(t, t2);
        t >>= 12;
        xmc[i] = t + 4;
    }
    (mant, exp, xmaxc)
}

fn apcm_inverse(xmc: &[i16; 13], mant: Word, exp: Word) -> [Word; 13] {
    let t1 = FAC[mant as usize];
    let t2 = sub(6, exp as i32);
    let t3 = asl(1, sub(t2 as i32, 1) as i32);
    std::array::from_fn(|i| {
        let mut t = ((xmc[i] as i32) * 2 - 7) as Word;
        t = ((t as i32) << 12) as Word;
        t = mult_r(t1, t);
        t = add(t as i32, t3 as i32);
        asr(t, t2 as i32)
    })
}

fn grid_positioning(mc: usize, xmp: &[Word; 13], ep: &mut [Word]) {
    ep[..40].fill(0);
    for i in 0..13 {
        ep[mc + 3 * i] = xmp[i];
    }
}

/// The 76 coded parameters of one frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GsmParams {
    pub larc: [i16; 8],
    pub nc: [i16; 4],
    pub bc: [i16; 4],
    pub mc: [i16; 4],
    pub xmaxc: [i16; 4],
    pub xmc: [[i16; 13]; 4],
}

struct BitW<'a> {
    p: &'a mut [u8; FRAME_BYTES],
    bit: usize,
}
impl BitW<'_> {
    fn put(&mut self, v: i16, n: u32) {
        for i in (0..n).rev() {
            if self.bit & 7 == 0 {
                self.p[self.bit >> 3] = 0;
            }
            if (v as u16 >> i) & 1 != 0 {
                self.p[self.bit >> 3] |= 0x80 >> (self.bit & 7);
            }
            self.bit += 1;
        }
    }
}
struct BitR<'a> {
    p: &'a [u8; FRAME_BYTES],
    bit: usize,
}
impl BitR<'_> {
    fn get(&mut self, n: u32) -> i16 {
        let mut v = 0u16;
        for _ in 0..n {
            v = (v << 1) | ((self.p[self.bit >> 3] >> (7 - (self.bit & 7))) & 1) as u16;
            self.bit += 1;
        }
        v as i16
    }
}

/// Packs the parameters into a 33-byte frame.
pub fn pack(p: &GsmParams) -> [u8; FRAME_BYTES] {
    let mut out = [0u8; FRAME_BYTES];
    let mut w = BitW {
        p: &mut out,
        bit: 0,
    };
    w.put(0xD, 4);
    for i in 0..8 {
        w.put(p.larc[i], LAR_BITS[i]);
    }
    for s in 0..4 {
        w.put(p.nc[s], 7);
        w.put(p.bc[s], 2);
        w.put(p.mc[s], 2);
        w.put(p.xmaxc[s], 6);
        for i in 0..13 {
            w.put(p.xmc[s][i], 3);
        }
    }
    out
}

/// Unpacks a frame. The bool is false when the 0xD signature is missing (the parameters are still unpacked).
pub fn unpack(b: &[u8; FRAME_BYTES]) -> (GsmParams, bool) {
    let mut r = BitR { p: b, bit: 0 };
    let ok = r.get(4) == 0xD;
    let mut p = GsmParams::default();
    for i in 0..8 {
        p.larc[i] = r.get(LAR_BITS[i]);
    }
    for s in 0..4 {
        p.nc[s] = r.get(7);
        p.bc[s] = r.get(2);
        p.mc[s] = r.get(2);
        p.xmaxc[s] = r.get(6);
        for i in 0..13 {
            p.xmc[s][i] = r.get(3);
        }
    }
    (p, ok)
}

/// The encoder.
#[derive(Clone)]
pub struct GsmEncoder {
    dp0: [Word; 280],
    z1: Word,
    l_z2: i32,
    mp: Word,
    u: [Word; 8],
    larpp: [[Word; 8]; 2],
    j: usize,
}

impl Default for GsmEncoder {
    fn default() -> Self {
        GsmEncoder {
            dp0: [0; 280],
            z1: 0,
            l_z2: 0,
            mp: 0,
            u: [0; 8],
            larpp: [[0; 8]; 2],
            j: 0,
        }
    }
}

impl GsmEncoder {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Encodes 160 samples into parameters.
    pub fn encode_params(&mut self, pcm: &[i16; FRAME_SAMPLES]) -> GsmParams {
        let mut p = GsmParams::default();
        let mut so = [0 as Word; 160];
        // 4.2.1 - 4.2.3 preprocessing: downscaling, offset compensation, pre-emphasis
        for k in 0..160 {
            let so_k = (pcm[k] >> 3) << 2;
            let s1 = so_k.wrapping_sub(self.z1);
            self.z1 = so_k;
            let mut l_s2 = (s1 as i32) << 15;
            let msp = (self.l_z2 >> 15) as Word;
            let lsp = (self.l_z2 - ((msp as i32) << 15)) as Word;
            l_s2 = l_s2.wrapping_add(mult_r(lsp, 32735) as i32);
            let l_temp = msp as i32 * 32735;
            self.l_z2 = l_add(l_temp, l_s2);
            let l_t2 = l_add(self.l_z2, 16384);
            let msp2 = mult_r(self.mp, -28180);
            self.mp = (l_t2 >> 15) as Word;
            so[k] = add(self.mp as i32, msp2 as i32);
        }
        // LPC analysis
        let mut l_acf = [0i32; 9];
        let mut lar = [0 as Word; 8];
        autocorrelation(&mut so, &mut l_acf);
        reflection_coefficients(&l_acf, &mut lar);
        transform_to_lar(&mut lar);
        quantize_lar(&lar, &mut p.larc);
        // short-term analysis filter
        let j = self.j;
        self.j ^= 1;
        let j1 = self.j;
        let mut cur = [0 as Word; 8];
        decode_lar(&p.larc, &mut cur);
        self.larpp[j] = cur;
        let prev = self.larpp[j1];
        let mut larp = coeff0_12(&prev, &cur);
        larp_to_rp(&mut larp);
        st_analysis(&mut self.u, &larp, &mut so[0..13]);
        let mut larp = coeff13_26(&prev, &cur);
        larp_to_rp(&mut larp);
        st_analysis(&mut self.u, &larp, &mut so[13..27]);
        let mut larp = coeff27_39(&prev, &cur);
        larp_to_rp(&mut larp);
        st_analysis(&mut self.u, &larp, &mut so[27..40]);
        let mut larp = cur;
        larp_to_rp(&mut larp);
        st_analysis(&mut self.u, &larp, &mut so[40..160]);
        // subframes
        let mut e = [0 as Word; 50];
        for k in 0..4 {
            let base = 120 + 40 * k;
            let d = &so[k * 40..k * 40 + 40];
            let (bc, nc) = ltp_parameters(d, &self.dp0, base);
            p.bc[k] = bc;
            p.nc[k] = nc;
            let bp = QLB[bc as usize];
            let mut dpp = [0 as Word; 40];
            for i in 0..40 {
                dpp[i] = mult_r(bp, self.dp0[base + i - nc as usize]);
                e[5 + i] = sub(d[i] as i32, dpp[i] as i32);
            }
            let mut x = [0 as Word; 40];
            let mut xm = [0 as Word; 13];
            weighting_filter(&e, &mut x);
            p.mc[k] = grid_selection(&x, &mut xm);
            let (mant, exp, xmaxc) = apcm_quantize(&xm, &mut p.xmc[k]);
            p.xmaxc[k] = xmaxc;
            let xmp = apcm_inverse(&p.xmc[k], mant, exp);
            grid_positioning(p.mc[k] as usize, &xmp, &mut e[5..45]);
            for i in 0..40 {
                self.dp0[base + i] = add(e[5 + i] as i32, dpp[i] as i32);
            }
        }
        self.dp0.copy_within(160..280, 0);
        p
    }

    /// Encodes 160 samples into a 33-byte frame.
    pub fn encode(&mut self, pcm: &[i16; FRAME_SAMPLES]) -> [u8; FRAME_BYTES] {
        let p = self.encode_params(pcm);
        pack(&p)
    }
}

/// The decoder.
#[derive(Clone)]
pub struct GsmDecoder {
    dp0: [Word; 280],
    nrp: Word,
    v: [Word; 9],
    larpp: [[Word; 8]; 2],
    j: usize,
    msr: Word,
}

impl Default for GsmDecoder {
    fn default() -> Self {
        GsmDecoder {
            dp0: [0; 280],
            nrp: 40,
            v: [0; 9],
            larpp: [[0; 8]; 2],
            j: 0,
            msr: 0,
        }
    }
}

impl GsmDecoder {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn decode_params(&mut self, p: &GsmParams) -> [i16; FRAME_SAMPLES] {
        let mut wt = [0 as Word; 160];
        let drp = 120usize;
        for j in 0..4 {
            let (exp, mant) = xmaxc_to_exp_mant(p.xmaxc[j]);
            let xmp = apcm_inverse(&p.xmc[j], mant, exp);
            let mut erp = [0 as Word; 40];
            grid_positioning((p.mc[j] & 3) as usize, &xmp, &mut erp);
            // 4.3.2 long-term synthesis
            let nr = if p.nc[j] < 40 || p.nc[j] > 120 {
                self.nrp
            } else {
                p.nc[j]
            };
            self.nrp = nr;
            let brp = QLB[(p.bc[j] & 3) as usize];
            for k in 0..40 {
                self.dp0[drp + k] = add(
                    erp[k] as i32,
                    mult_r(brp, self.dp0[drp + k - nr as usize]) as i32,
                );
            }
            self.dp0.copy_within(drp - 80..drp + 40, drp - 120);
            wt[j * 40..j * 40 + 40].copy_from_slice(&self.dp0[drp..drp + 40]);
        }
        // 4.3.3 short-term synthesis
        let jj = self.j;
        self.j ^= 1;
        let j1 = self.j;
        let mut cur = [0 as Word; 8];
        decode_lar(&p.larc, &mut cur);
        self.larpp[jj] = cur;
        let prev = self.larpp[j1];
        let mut s = [0 as Word; 160];
        let mut larp = coeff0_12(&prev, &cur);
        larp_to_rp(&mut larp);
        st_synthesis(&mut self.v, &larp, &wt[0..13], &mut s[0..13]);
        let mut larp = coeff13_26(&prev, &cur);
        larp_to_rp(&mut larp);
        st_synthesis(&mut self.v, &larp, &wt[13..27], &mut s[13..27]);
        let mut larp = coeff27_39(&prev, &cur);
        larp_to_rp(&mut larp);
        st_synthesis(&mut self.v, &larp, &wt[27..40], &mut s[27..40]);
        let mut larp = cur;
        larp_to_rp(&mut larp);
        st_synthesis(&mut self.v, &larp, &wt[40..160], &mut s[40..160]);
        // 4.3.5 - 4.3.7 de-emphasis, upscaling, truncation
        for x in s.iter_mut() {
            self.msr = add(*x as i32, mult_r(self.msr, 28180) as i32);
            *x = add(self.msr as i32, self.msr as i32) & (0xFFF8u16 as i16);
        }
        s
    }

    /// Decodes a 33-byte frame. None (the caller plays silence) when the frame has no 0xD signature.
    pub fn decode(&mut self, b: &[u8; FRAME_BYTES]) -> Option<[i16; FRAME_SAMPLES]> {
        let (p, ok) = unpack(b);
        ok.then(|| self.decode_params(&p))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::echolink::gsm_vectors::*;
    use std::f64::consts::PI;

    fn fnv(s: &[i16]) -> u64 {
        let mut h: u64 = 0xcbf29ce484222325;
        for &x in s {
            let v = x as u16;
            h = (h ^ (v & 0xFF) as u64).wrapping_mul(0x100000001b3);
            h = (h ^ (v >> 8) as u64).wrapping_mul(0x100000001b3);
        }
        h
    }

    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u32 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 16) as u32
        }
        fn gauss(&mut self) -> f64 {
            let u1 = (self.next() as f64 + 1.0) / 4294967297.0;
            let u2 = self.next() as f64 / 4294967296.0;
            (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()
        }
    }

    /// A voiced, speech-like test signal: harmonics of a gliding pitch shaped by two formants, a syllable envelope and some noise.
    fn speech_like(n: usize, level: f64, dc: f64, noise: f64, seed: u64) -> Vec<i16> {
        let mut rng = Rng(seed);
        let mut ph = 0.0;
        (0..n)
            .map(|i| {
                let t = i as f64 / 8000.0;
                let f0 = 120.0 + 30.0 * (2.0 * PI * 0.9 * t).sin();
                ph += 2.0 * PI * f0 / 8000.0;
                let mut v = 0.0;
                let mut h = 1.0;
                while h * f0 < 3500.0 {
                    let fh = h * f0;
                    v += ((-((fh - 650.0) / 250.0).powi(2)).exp()
                        + 0.6 * (-((fh - 1700.0) / 350.0).powi(2)).exp()
                        + 0.04)
                        * (h * ph).sin();
                    h += 1.0;
                }
                v *= 0.55 + 0.45 * (2.0 * PI * 2.1 * t).sin();
                (v * level + dc + rng.gauss() * noise)
                    .round()
                    .clamp(-32768.0, 32767.0) as i16
            })
            .collect()
    }

    fn snr_db(a: &[i16], b: &[i16], from: usize) -> f64 {
        let (mut s, mut e) = (0.0, 0.0);
        for i in from..a.len().min(b.len()) {
            s += (a[i] as f64).powi(2);
            e += (a[i] as f64 - b[i] as f64).powi(2);
        }
        if e > 0.0 {
            10.0 * (s / e).log10()
        } else {
            99.0
        }
    }

    fn run(e: &mut GsmEncoder, d: &mut GsmDecoder, x: &[i16]) -> Vec<i16> {
        let mut y = Vec::new();
        for f in x.chunks_exact(FRAME_SAMPLES) {
            let b = e.encode(f.try_into().unwrap());
            y.extend_from_slice(&d.decode(&b).expect("signature"));
        }
        y
    }

    #[test]
    fn decoder_matches_ffmpeg_vectors() {
        let vs: [(&[u8], u64, &[i16; 8], usize); 2] = [
            (&VEC_SPEECH, VEC_SPEECH_HASH, &VEC_SPEECH_AT_3200, 3200),
            (&VEC_RANDOM, VEC_RANDOM_HASH, &VEC_RANDOM_FIRST, 0),
        ];
        for (n, (d, hash, probe, at)) in vs.iter().enumerate() {
            let mut dec = GsmDecoder::new();
            let mut pcm = Vec::new();
            for f in d.chunks_exact(FRAME_BYTES) {
                pcm.extend_from_slice(&dec.decode(f.try_into().unwrap()).expect("signature"));
            }
            assert_eq!(&pcm[*at..at + 8], &probe[..], "vector {n}");
            assert_eq!(fnv(&pcm), *hash, "vector {n} hash");
        }
    }

    #[test]
    fn packing_round_trip() {
        let mut rng = Rng(5);
        let mut dec = GsmDecoder::new();
        for _ in 0..2000 {
            let mut p = GsmParams::default();
            for i in 0..8 {
                p.larc[i] = (rng.next() % (1 << LAR_BITS[i])) as i16;
            }
            for s in 0..4 {
                p.nc[s] = (rng.next() % 128) as i16;
                p.bc[s] = (rng.next() % 4) as i16;
                p.mc[s] = (rng.next() % 4) as i16;
                p.xmaxc[s] = (rng.next() % 64) as i16;
                for i in 0..13 {
                    p.xmc[s][i] = (rng.next() % 8) as i16;
                }
            }
            let b = pack(&p);
            assert_eq!(b[0] >> 4, 0xD);
            // random parameters from the network must not panic
            let _ = dec.decode(&b);
            assert_eq!(unpack(&b), (p, true));
        }
        let mut bad = [0u8; FRAME_BYTES];
        bad[0] = 0x10;
        assert!(GsmDecoder::new().decode(&bad).is_none());
    }

    #[test]
    fn quality() {
        let cases = [
            (300.0, 0.0, 0.0, 6.0),
            (1500.0, 0.0, 0.0, 7.0),
            (5000.0, 0.0, 0.0, 7.0),
            (12000.0, 0.0, 0.0, 7.0),
            (5000.0, 1500.0, 0.0, 6.5),
            (5000.0, -2500.0, 0.0, 6.0),
            (5000.0, 0.0, 300.0, 5.0),
            (5000.0, 0.0, 1200.0, 2.5),
        ];
        for (level, dc, noise, min_snr) in cases {
            let x = speech_like(8000 * 3, level, dc, noise, 11);
            let r = speech_like(8000 * 3, level, 0.0, noise, 11);
            let y = run(&mut GsmEncoder::new(), &mut GsmDecoder::new(), &x);
            let snr = snr_db(&r, &y, 4000);
            assert!(
                snr >= min_snr,
                "level {level} dc {dc} noise {noise}: SNR {snr:.1} dB < {min_snr}"
            );
        }
        // overload: a full-scale square wave must not wrap around
        let sq: Vec<i16> = (0..8000)
            .map(|i| if (i / 20) & 1 == 1 { 32767 } else { -32768 })
            .collect();
        let y = run(&mut GsmEncoder::new(), &mut GsmDecoder::new(), &sq);
        assert!(y.iter().map(|&s| (s as i32).abs()).max().unwrap() > 16000);
        // silence in, silence out
        let y = run(&mut GsmEncoder::new(), &mut GsmDecoder::new(), &[0; 1600]);
        assert!(y.iter().all(|&s| (s as i32).abs() <= 64));
    }
}
