// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The non-HT OFDM PHY of IEEE 802.11-2020 clause 17 ("802.11a"), as 802.11p uses it on a 10 MHz channel (every time doubled):
//! 64-point FFT, 16-sample guard, 52 used carriers (48 data, 4 pilots at -21, -7, 7, 21); short training, long training,
//! SIGNAL (BPSK 1/2), DATA (scrambled, K = 7 convolutional code 133 / 171 octal, interleaved). The receiver reads BPSK 1/2 and
//! QPSK 1/2 (3 and 6 Mbit/s at 10 MHz). Port of the C++ `wifi_ofdm.cpp` / `wifi_ofdm_rx.cpp`.
//!
//! Stage 1 (every sample): sliding lag-16 autocorrelation of the short training; a plateau of |C|^2 / P^2 above 0.5 triggers.
//! Stage 2 (a few hundred samples later): coarse carrier offset from the plateau, cross-correlation with the long training
//! symbol to find its start, fine offset from the two long symbols, channel estimate, SIGNAL decode. Stage 3 (when the whole
//! frame is in the buffer): DATA symbols, soft Viterbi, descramble, FCS (CRC-32).

use onair_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::{Arc, LazyLock};

type C64 = num_complex::Complex<f64>;

pub const FFT: usize = 64;
pub const CP: usize = 16;
pub const SYM: usize = 80;
const RATE6: u32 = 0xB;
const RATE12: u32 = 0xA;
const LTF: [i8; 53] = [
    1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0, 1, -1,
    -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1,
];
const PILOT_K: [i32; 4] = [-21, -7, 7, 21];
const PILOT_BASE: [i32; 4] = [1, 1, 1, -1];

fn bin(k: i32) -> usize {
    ((k + FFT as i32) % FFT as i32) as usize
}
fn is_pilot(k: i32) -> bool {
    PILOT_K.contains(&k)
}
static DATA_K: LazyLock<Vec<i32>> =
    LazyLock::new(|| (-26..=26).filter(|&k| k != 0 && !is_pilot(k)).collect());
type FftPair = (Arc<dyn Fft<f32>>, Arc<dyn Fft<f32>>);
static FFTS: LazyLock<FftPair> = LazyLock::new(|| {
    let mut p = FftPlanner::new();
    (p.plan_fft_forward(FFT), p.plan_fft_inverse(FFT))
});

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

fn to_time(x: &[Complex32; FFT]) -> [Complex32; FFT] {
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

fn parity(v: u32) -> u8 {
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

fn put_symbol(out: &mut Vec<Complex32>, coded: &[u8], qpsk: bool, pol: i32) {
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

/// What the receiver measured on a frame.
#[derive(Clone, Copy, Debug, Default)]
pub struct Info {
    /// Carrier offset, Hz at the receiver's sample rate.
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub rssi_db: f32,
    pub length: usize,
    pub rate_code: u32,
}

/// Counters.
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub triggers: u64,
    pub no_sync: u64,
    pub signal_ok: u64,
    pub signal_bad: u64,
    pub other_rate: u64,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub narrow: u64,
}

const W: i64 = 80;
const LAG: i64 = 16;
const THRESH: f64 = 0.5;
const MIN_RUN: i32 = 24;
const SYNC_WAIT: i64 = 400;
const SEARCH: i64 = 560;
const KEEP: i64 = 1200;
const MAX_BUF: usize = 1 << 21;

/// The receiver: samples at `rate` (20 Msps for Wi-Fi, 10 Msps for 802.11p).
pub struct OfdmRx {
    rate: f64,
    pub allow_qpsk: bool,
    pub st: Stats,
    b: Vec<Complex32>,
    base: i64,
    n: i64,
    c: C64,
    p: f64,
    run: i32,
    best_m: f64,
    best_c: C64,
    trig: i64,
    skip_until: i64,
    cfo_coarse: f64,
    pending: bool,
    pd: i64,
    pend: i64,
    pcfo: f64,
    plen: usize,
    pnsym: usize,
    pqpsk: bool,
    h: [Complex32; 53],
    havg: f32,
    n_err: u32,
    frames: Vec<(Vec<u8>, Info)>,
}

impl OfdmRx {
    pub fn new(rate: f64) -> OfdmRx {
        OfdmRx {
            rate,
            allow_qpsk: false,
            st: Stats::default(),
            b: Vec::new(),
            base: 0,
            n: 0,
            c: C64::new(0.0, 0.0),
            p: 0.0,
            run: 0,
            best_m: 0.0,
            best_c: C64::new(0.0, 0.0),
            trig: -1,
            skip_until: 0,
            cfo_coarse: 0.0,
            pending: false,
            pd: 0,
            pend: 0,
            pcfo: 0.0,
            plen: 0,
            pnsym: 0,
            pqpsk: false,
            h: [Complex32::default(); 53],
            havg: 1.0,
            n_err: 0,
            frames: Vec::new(),
        }
    }
    /// Forget the buffer; the counters stay.
    pub fn reset(&mut self) {
        let (st, q) = (self.st, self.allow_qpsk);
        *self = OfdmRx::new(self.rate);
        self.st = st;
        self.allow_qpsk = q;
    }
    fn at(&self, i: i64) -> Complex32 {
        let j = i - self.base;
        if j >= 0 && (j as usize) < self.b.len() {
            self.b[j as usize]
        } else {
            Complex32::default()
        }
    }
    fn rot(&self, i: i64, f: f64, r: i64) -> Complex32 {
        let a = -2.0 * PI * f * (i - r) as f64 / self.rate;
        let v = self.at(i);
        let z = C64::new(v.re as f64, v.im as f64) * C64::from_polar(1.0, a);
        Complex32::new(z.re as f32, z.im as f32)
    }
    fn carriers(&self, s: i64, f: f64, r: i64, out: &mut [Complex32; 53]) {
        let mut t = [Complex32::default(); FFT];
        for (i, v) in t.iter_mut().enumerate() {
            *v = self.rot(s + i as i64, f, r);
        }
        FFTS.0.process(&mut t);
        for k in -26..=26 {
            out[(k + 26) as usize] = t[bin(k)];
        }
    }

    /// Feed samples; frames with a good FCS come back (MPDU without the FCS, and what was measured).
    pub fn feed(&mut self, x: &[Complex32]) -> Vec<(Vec<u8>, Info)> {
        for &v in x {
            let v = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Complex32::default()
            };
            self.b.push(v);
            self.sample();
        }
        self.trim();
        std::mem::take(&mut self.frames)
    }

    fn sample(&mut self) {
        let m = self.n;
        let x = self.at(m);
        let mut dc = Complex32::default();
        let mut dp = x.norm_sqr();
        if m >= LAG {
            dc = self.at(m - LAG) * x.conj();
        }
        if m >= W {
            let v = self.at(m - W);
            dp -= v.norm_sqr();
            if m >= W + LAG {
                dc -= self.at(m - W - LAG) * v.conj();
            }
        }
        self.c += C64::new(dc.re as f64, dc.im as f64);
        self.p += dp as f64;
        if m % 4096 == 0 && m >= W + LAG {
            self.resum(m);
        }
        self.n += 1;
        let nc = self.c.norm_sqr();
        let pp = self.p;
        if m < W + LAG + 2 || m < self.skip_until || self.pending || self.trig >= 0 {
            if self.trig < 0 {
                self.run = 0;
            }
        } else if pp > 1e-12 && nc > THRESH * pp * pp {
            let met = nc / (pp * pp);
            if met > self.best_m {
                self.best_m = met;
                self.best_c = self.c;
            }
            self.run += 1;
            if self.run >= MIN_RUN {
                // a narrowband signal repeats after 16 samples as well, but also after 8: the short training does not
                let mut c8 = C64::new(0.0, 0.0);
                for i in m - W + 9..=m {
                    let a = self.at(i - 8);
                    let b = self.at(i);
                    c8 += C64::new(a.re as f64, a.im as f64) * C64::new(b.re as f64, -b.im as f64);
                }
                if c8.norm() > 0.5 * nc.sqrt() {
                    self.run = 0;
                    self.best_m = 0.0;
                    self.st.narrow += 1;
                } else {
                    self.trig = m;
                    self.st.triggers += 1;
                    self.cfo_coarse = -self.best_c.arg() * self.rate / (2.0 * PI * LAG as f64);
                }
            }
        } else if self.run > 0 {
            self.run = 0;
            self.best_m = 0.0;
        }
        if (self.trig >= 0 && self.n >= self.trig + SYNC_WAIT)
            || (self.pending && self.n >= self.pend + 4)
        {
            self.step();
        }
    }

    /// Recompute the running sums exactly (they drift with rounding).
    fn resum(&mut self, m: i64) {
        let mut c = C64::new(0.0, 0.0);
        let mut p = 0.0;
        for i in m - W + 1..=m {
            let x = self.at(i);
            let a = self.at(i - LAG);
            let z = a * x.conj();
            c += C64::new(z.re as f64, z.im as f64);
            p += x.norm_sqr() as f64;
        }
        self.c = c;
        self.p = p;
    }

    fn step(&mut self) {
        loop {
            if self.pending {
                if self.n < self.pend + 4 {
                    return;
                }
                self.decode_data();
                self.pending = false;
                self.skip_until = self.pend;
                self.trig = -1;
                self.run = 0;
                self.best_m = 0.0;
                continue;
            }
            if self.trig >= 0 && self.n >= self.trig + SYNC_WAIT {
                if self.sync() {
                    self.pending = true;
                }
                self.trig = -1;
                self.run = 0;
                self.best_m = 0.0;
                if self.pending {
                    continue;
                }
            }
            return;
        }
    }

    fn sync(&mut self) -> bool {
        let l = ltf_symbol();
        let r0 = self.base.max(self.trig - 260);
        let r_end = (self.n - (FFT as i64 * 2 + 4)).min(r0 + SEARCH);
        if r_end <= r0 {
            self.st.no_sync += 1;
            return false;
        }
        let cnt = (r_end - r0) as usize + 2 * FFT + 4;
        let y: Vec<Complex32> = (0..cnt)
            .map(|i| self.rot(r0 + i as i64, self.cfo_coarse, r0))
            .collect();
        let nm = (r_end - r0) as usize;
        let mut mm = vec![0f32; nm];
        let mut mean = 0.0f64;
        for d in 0..nm {
            let mut a = Complex32::default();
            for i in 0..FFT {
                a += y[d + i] * l[i].conj();
            }
            mm[d] = a.norm();
            mean += mm[d] as f64;
        }
        mean /= nm as f64;
        let (mut bd, mut bv) = (0usize, 0f32);
        for d in 0..nm.saturating_sub(FFT) {
            let v = mm[d] + mm[d + FFT];
            if v > bv {
                bv = v;
                bd = d;
            }
        }
        if (bv as f64) < 6.0 * mean {
            self.st.no_sync += 1;
            return false;
        }
        let mut cc = C64::new(0.0, 0.0);
        for i in 0..FFT {
            let a = y[bd + i];
            let b = y[bd + FFT + i];
            cc += C64::new(a.re as f64, a.im as f64) * C64::new(b.re as f64, -b.im as f64);
        }
        let f = self.cfo_coarse - cc.arg() * self.rate / (2.0 * PI * FFT as f64);
        let d0 = r0 + bd as i64;
        if d0 < self.base || d0 + 128 + SYM as i64 + 4 > self.n {
            self.st.no_sync += 1;
            return false;
        }
        self.pcfo = f;
        self.pd = d0;
        let mut a = [Complex32::default(); 53];
        let mut b = [Complex32::default(); 53];
        self.carriers(d0, f, d0, &mut a);
        self.carriers(d0 + FFT as i64, f, d0, &mut b);
        let mut hp = 0.0f64;
        self.h = [Complex32::default(); 53];
        for k in 0..53 {
            if k == 26 {
                continue;
            }
            self.h[k] = (a[k] + b[k]) * 0.5 * LTF[k] as f32;
            hp += self.h[k].norm_sqr() as f64;
        }
        self.havg = (hp / 52.0) as f32;
        if self.havg.is_nan() || self.havg < 1e-12 {
            self.st.no_sync += 1;
            return false;
        }
        let mut soft = [0f32; 96];
        let mut err = 0.0;
        self.pqpsk = false;
        self.symbol(d0 + 128, 0, &mut soft, &mut err);
        let mut de = [0f32; 48];
        for k in 0..48 {
            de[k] = soft[3 * (k % 16) + k / 16];
        }
        let mut bits = [0u8; 24];
        viterbi(&de, 24, &mut bits);
        let par = bits[..18].iter().fold(0, |a, &b| a ^ b);
        let len = (0..12).fold(0usize, |v, i| v | ((bits[5 + i] as usize) << i));
        let tail = bits[18..].iter().any(|&b| b != 0);
        if par != 0 || bits[4] != 0 || tail {
            self.st.signal_bad += 1;
            return false;
        }
        let rate = (0..4).fold(0u32, |v, i| v | ((bits[i] as u32) << i));
        self.pqpsk = self.allow_qpsk && rate == RATE12;
        if rate != RATE6 && !self.pqpsk {
            self.st.other_rate += 1;
            self.st.signal_ok += 1;
            self.skip_until = d0 + 208 + 80;
            return false;
        }
        if !(14..=4095).contains(&len) {
            self.st.signal_bad += 1;
            return false;
        }
        self.st.signal_ok += 1;
        self.plen = len;
        let dbps = if self.pqpsk { 48 } else { 24 };
        self.pnsym = (16 + 8 * len + 6).div_ceil(dbps);
        self.pend = d0 + 208 + (SYM * self.pnsym) as i64;
        if (self.pend - self.base) as usize > MAX_BUF {
            return false;
        }
        true
    }

    fn symbol(&mut self, s: i64, index: i64, soft: &mut [f32; 96], err: &mut f32) {
        let mut y = [Complex32::default(); 53];
        self.carriers(s + CP as i64, self.pcfo, self.pd, &mut y);
        let pol = pilot_polarity(index);
        let mut e = [Complex32::default(); 53];
        for k in 0..53 {
            if k != 26 && self.h[k].norm_sqr() > 0.0 {
                e[k] = y[k] / self.h[k];
            }
        }
        let mut acc = C64::new(0.0, 0.0);
        for i in 0..4 {
            let v = e[(PILOT_K[i] + 26) as usize];
            acc += C64::new(v.re as f64, v.im as f64) * (PILOT_BASE[i] * pol) as f64;
        }
        let a = acc.arg();
        let (mut num, mut den) = (0.0, 0.0);
        for i in 0..4 {
            let v = e[(PILOT_K[i] + 26) as usize];
            let z = C64::new(v.re as f64, v.im as f64)
                * (PILOT_BASE[i] * pol) as f64
                * C64::from_polar(1.0, -a);
            num += PILOT_K[i] as f64 * z.arg();
            den += (PILOT_K[i] * PILOT_K[i]) as f64;
        }
        let slope = if den > 0.0 { num / den } else { 0.0 };
        for (j, &k) in DATA_K.iter().enumerate() {
            let v = e[(k + 26) as usize];
            let z =
                C64::new(v.re as f64, v.im as f64) * C64::from_polar(1.0, -(a + slope * k as f64));
            let w = self.h[(k + 26) as usize].norm_sqr() / self.havg;
            if self.pqpsk && index > 0 {
                soft[2 * j] = z.re as f32 * w;
                soft[2 * j + 1] = z.im as f32 * w;
                let dr = z.re.abs() * 2f64.sqrt() - 1.0;
                let di = z.im.abs() * 2f64.sqrt() - 1.0;
                *err += (dr * dr + di * di) as f32;
            } else {
                soft[j] = z.re as f32 * w;
                let dr = z.re.abs() - 1.0;
                *err += (dr * dr + z.im * z.im) as f32;
            }
            self.n_err += 1;
        }
    }

    fn decode_data(&mut self) {
        let cbps = if self.pqpsk { 96 } else { 48 };
        let mut coded = vec![0f32; self.pnsym * cbps];
        let mut err = 0.0f32;
        self.n_err = 0;
        for s in 0..self.pnsym {
            let mut soft = [0f32; 96];
            self.symbol(
                self.pd + 208 + (SYM * s) as i64,
                s as i64 + 1,
                &mut soft,
                &mut err,
            );
            for k in 0..cbps {
                coded[s * cbps + k] = soft[cbps / 16 * (k % 16) + k / 16];
            }
        }
        let nb = 16 + 8 * self.plen + 6;
        let mut bits = vec![0u8; nb];
        viterbi(&coded, nb, &mut bits);
        // the first seven SERVICE bits are zero before scrambling: the first seven decoded bits are the scrambler's state
        let stt = (0..7).fold(0u8, |v, i| v | (bits[i] << (6 - i)));
        let mut rest = bits[7..].to_vec();
        scramble(&mut rest, stt);
        let mut f = vec![0u8; self.plen];
        for (i, v) in f.iter_mut().enumerate() {
            for k in 0..8 {
                *v |= rest[9 + 8 * i + k] << k;
            }
        }
        let nn = f.len() - 4;
        let got = u32::from_le_bytes([f[nn], f[nn + 1], f[nn + 2], f[nn + 3]]);
        if crc32(&f[..nn]) != got {
            self.st.frames_bad += 1;
            return;
        }
        self.st.frames_ok += 1;
        let a = self.base.max(self.pd - 320);
        let z = self.n.min(self.pend);
        let pw: f64 = (a..z).map(|i| self.at(i).norm_sqr() as f64).sum();
        let info = Info {
            cfo_hz: self.pcfo,
            snr_db: if self.n_err > 0 {
                -10.0 * (err / self.n_err as f32 + 1e-9).log10()
            } else {
                0.0
            },
            rssi_db: (10.0 * (pw / (z - a).max(1) as f64 + 1e-20).log10()) as f32,
            length: self.plen,
            rate_code: if self.pqpsk { RATE12 } else { RATE6 },
        };
        f.truncate(nn);
        if self.frames.len() < 256 {
            self.frames.push((f, info));
        }
    }

    fn trim(&mut self) {
        let mut keep = self.n - KEEP;
        if self.trig >= 0 {
            keep = keep.min(self.trig - 300);
        }
        if self.pending {
            keep = keep.min(self.pd - 400);
        }
        if keep - self.base > (1 << 17) {
            self.b.drain(..(keep - self.base) as usize);
            self.base = keep;
        }
        if self.b.len() > MAX_BUF {
            // a pending frame longer than the buffer allows: drop it
            self.pending = false;
            self.trig = -1;
            let cut = self.b.len() - KEEP as usize;
            self.b.drain(..cut);
            self.base += cut as i64;
        }
    }
}
