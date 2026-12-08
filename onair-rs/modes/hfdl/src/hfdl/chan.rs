// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One HFDL channel (C++ `hfdl_rx.cpp`): mixed to 0 Hz, a third-order CIC to 28.8 kHz, a 3.4 kHz low-pass to
//! 7200 Hz (4 samples a symbol), the root raised cosine matched filter (roll-off 0.35). Then the preamble search over
//! A1 + A2 with nine trial frequency offsets in 8-symbol chunks, the fine frequency (+-250 Hz) and timing, the rate from
//! M1, and the burst decoded three ways until the PDU's check sequences come out right: a decision feedback equaliser
//! (12 + 12 feed-forward taps half a symbol apart, 6 feedback taps, normalised LMS), a gain and phase tracker alone, and
//! known symbols only (gain from the probes, interpolated, with a timing drift fit) for weak signals.

use super::layers::*;
use num_complex::{Complex32 as C, Complex64};
use onair_dsp::fir::lowpass_taps;
use onair_hfdl::phy;
use std::f64::consts::PI;
use std::sync::LazyLock;

/// Input rate of a channel: 32 samples a symbol.
pub const IN_RATE: f64 = 230_400.0;
const FS: f64 = 7200.0;
const SPS: usize = 4;
const CIC_D: usize = 8;
const FIR_DEC: usize = 4;
const SEARCH_SYMS: usize = 2 * A_LEN;
const CHUNK: usize = 8;
const MAX_CFO: f64 = 250.0;
const COARSE_HYP: i32 = 4;
const COARSE_STEP: f64 = 100.0;
const COARSE_THR: f64 = 0.50;
const COARSE_THR_NEAR_DC: f64 = 0.52;
const NEAR_DC_HZ: f64 = 2500.0;
const KL: usize = 12;
const NB: usize = 6;
const KEEP: i64 = 40_000;

/// What a channel found in one burst.
pub struct Burst {
    pub m1: usize,
    /// The decoded octets (the rate's payload), and whether the PDU's checks came out right.
    pub pdu: Vec<u8>,
    pub ok: bool,
    /// Signal seconds of the first prekey symbol.
    pub t_start: f64,
    pub snr_db: f32,
    pub level_db: f32,
    pub cfo_hz: f64,
}

/// Counters a channel keeps.
#[derive(Clone, Debug, Default)]
pub struct ChanInfo {
    pub bursts: u64,
    pub good: u64,
    pub bad: u64,
    pub level_db: f32,
    pub snr_db: f32,
    pub cfo_hz: f32,
    pub noise_db: f32,
    pub last_heard: f64,
    pub last_bps: i32,
}

static MF: LazyLock<Vec<f32>> = LazyLock::new(|| {
    let n = 6 * SPS as i32;
    let mut v: Vec<f32> = (-n..=n)
        .map(|i| rrc(i as f64 / SPS as f64, RRC_ALPHA) as f32)
        .collect();
    let s: f32 = v.iter().sum();
    v.iter_mut().for_each(|x| *x /= s);
    v
});
static LP: LazyLock<Vec<f32>> = LazyLock::new(|| {
    let r = IN_RATE / CIC_D as f64;
    lowpass_taps((4400.0 / r) as f32, (2000.0 / r) as f32)
});
static COARSE: LazyLock<Vec<[C; SEARCH_SYMS]>> = LazyLock::new(|| {
    let pre = preamble(0);
    (-COARSE_HYP..=COARSE_HYP)
        .map(|h| {
            let mut v = [C::default(); SEARCH_SYMS];
            for q in 0..SEARCH_SYMS {
                let a = -2.0 * PI * h as f64 * COARSE_STEP * q as f64 / BAUD;
                v[q] = C::from_polar(pre[q] as f32, a as f32);
            }
            v
        })
        .collect()
});

/// Root raised cosine at t symbols.
pub fn rrc(t: f64, a: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if (t.abs() - 1.0 / (4.0 * a)).abs() < 1e-9 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    let num = (PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos();
    num / (PI * t * (1.0 - (4.0 * a * t).powi(2)))
}

/// Catmull-Rom cubic through x at a fractional index (0 outside).
pub fn cubic_at(x: &[C], pos: f64) -> C {
    let i = pos.floor() as i64;
    let f = (pos - i as f64) as f32;
    let at = |k: i64| {
        if k >= 0 && (k as usize) < x.len() {
            x[k as usize]
        } else {
            C::default()
        }
    };
    let (a, b, c, d) = (at(i - 1), at(i), at(i + 1), at(i + 2));
    let c1 = (c - a) * 0.5;
    let c2 = a - b * 2.5 + c * 2.0 - d * 0.5;
    let c3 = (d - a) * 0.5 + (b - c) * 1.5;
    ((c3 * f + c2) * f + c1) * f + b
}

fn corr_at(y: &[C], f: f64, k0: usize, k1: usize) -> C {
    let r = C::from_polar(1.0, (-2.0 * PI * f / BAUD) as f32);
    let mut ph = C::from_polar(1.0, (-2.0 * PI * f * k0 as f64 / BAUD) as f32);
    let mut acc = C::default();
    for v in &y[k0..k1] {
        acc += v * ph;
        ph *= r;
    }
    acc
}

pub struct Chan {
    pub dial: f64,
    pub off_hz: f64,
    pub gs_id: i32,
    ph: Complex64,
    rot: Complex64,
    ph_n: u32,
    i: [Complex64; 3],
    c: [Complex64; 3],
    dcnt: usize,
    fh: Vec<C>,
    fpos: usize,
    mcnt: usize,
    mh: Vec<C>,
    mpos: usize,
    x: Vec<C>,
    xa: Vec<f32>,
    x_base: i64,
    search_at: i64,
    wait_until: i64,
    noise_pow: f64,
    blk_pow: f64,
    blk_n: usize,
    pub info: ChanInfo,
}

impl Chan {
    /// A channel at `dial` Hz; `off_hz` is where its carrier (dial + 1440 Hz) lies in the input.
    pub fn new(dial: f64, off_hz: f64, gs_id: i32) -> Chan {
        Chan {
            dial,
            off_hz,
            gs_id,
            ph: Complex64::new(1.0, 0.0),
            rot: Complex64::from_polar(1.0, -2.0 * PI * off_hz / IN_RATE),
            ph_n: 0,
            i: [Complex64::default(); 3],
            c: [Complex64::default(); 3],
            dcnt: 0,
            fh: vec![C::default(); LP.len()],
            fpos: 0,
            mcnt: 0,
            mh: vec![C::default(); MF.len()],
            mpos: 0,
            x: Vec::new(),
            xa: Vec::new(),
            x_base: 0,
            search_at: 0,
            wait_until: 0,
            noise_pow: 0.0,
            blk_pow: 0.0,
            blk_n: 0,
            info: ChanInfo::default(),
        }
    }

    /// Samples at `IN_RATE`; returns the bursts found.
    pub fn feed(&mut self, xs: &[C], t_base: f64, out: &mut Vec<Burst>) {
        for &v in xs {
            self.push(v);
        }
        self.process(t_base, out);
    }

    fn push(&mut self, v: C) {
        let y = Complex64::new(v.re as f64, v.im as f64) * self.ph;
        self.ph *= self.rot;
        self.ph_n += 1;
        if self.ph_n >= 4096 {
            self.ph /= self.ph.norm();
            self.ph_n = 0;
        }
        self.i[0] += y;
        self.i[1] += self.i[0];
        self.i[2] += self.i[1];
        self.dcnt += 1;
        if self.dcnt < CIC_D {
            return;
        }
        self.dcnt = 0;
        let d1 = self.i[2] - self.c[0];
        self.c[0] = self.i[2];
        let d2 = d1 - self.c[1];
        self.c[1] = d1;
        let d3 = d2 - self.c[2];
        self.c[2] = d2;
        let z = d3 / (CIC_D * CIC_D * CIC_D) as f64;
        self.fh[self.fpos] = C::new(z.re as f32, z.im as f32);
        self.fpos = (self.fpos + 1) % self.fh.len();
        self.mcnt += 1;
        if self.mcnt < FIR_DEC {
            return;
        }
        self.mcnt = 0;
        let t = self.fh.len();
        let p0 = self.fpos;
        let mut acc = C::default();
        for i in 0..t {
            acc += self.fh[(p0 + i) % t] * LP[i];
        }
        self.sym_sample(acc);
    }

    fn sym_sample(&mut self, v: C) {
        self.mh[self.mpos] = v;
        self.mpos = (self.mpos + 1) % self.mh.len();
        let t = self.mh.len();
        let mut acc = C::default();
        for i in 0..t {
            acc += self.mh[(self.mpos + i) % t] * MF[i];
        }
        self.x.push(acc);
        self.xa.push(acc.norm());
        self.blk_pow += acc.norm_sqr() as f64;
        self.blk_n += 1;
        if self.blk_n >= 1800 {
            let p = self.blk_pow / self.blk_n as f64;
            if self.noise_pow <= 0.0 {
                self.noise_pow = p;
            } else if p < self.noise_pow * 2.0 {
                self.noise_pow += 0.1 * (p - self.noise_pow);
            } else {
                self.noise_pow *= 1.01;
            }
            self.blk_pow = 0.0;
            self.blk_n = 0;
            self.info.noise_db = (10.0 * (self.noise_pow + 1e-20).log10()) as f32;
        }
    }

    /// Signal seconds of the newest matched-filter sample.
    pub fn time_sec(&self) -> f64 {
        (self.x_base + self.x.len() as i64) as f64 / FS
    }

    fn coarse(&self, s: i64) -> f64 {
        let i0 = s - self.x_base;
        if i0 < 0 || i0 as usize + (SEARCH_SYMS - 1) * SPS >= self.x.len() {
            return 0.0;
        }
        let p = &self.x[i0 as usize..];
        let pa = &self.xa[i0 as usize..];
        let sum_a: f64 = (0..SEARCH_SYMS).map(|q| pa[q * SPS] as f64).sum();
        if sum_a <= 1e-6 * SEARCH_SYMS as f64 {
            return 0.0;
        }
        let mut best = 0f64;
        for r in COARSE.iter() {
            let mut sum = 0f64;
            let mut k0 = 0;
            while k0 < SEARCH_SYMS {
                let k1 = (k0 + CHUNK).min(SEARCH_SYMS);
                let mut a = C::default();
                for q in k0..k1 {
                    a += p[q * SPS] * r[q];
                }
                sum += a.norm() as f64;
                k0 = k1;
            }
            best = best.max(sum);
        }
        best / sum_a
    }

    fn ref_products(&self, t0: f64, n: usize, y: &mut Vec<C>) {
        let pre = preamble(0);
        y.clear();
        for q in 0..n {
            let pos = t0 + (q * SPS) as f64 - self.x_base as f64;
            y.push(cubic_at(&self.x, pos) * pre[q] as f32);
        }
    }

    fn process(&mut self, t_base: f64, out: &mut Vec<Burst>) {
        let end = self.x_base + self.x.len() as i64;
        let span = (SEARCH_SYMS * SPS + 16) as i64;
        let thr = if self.off_hz.abs() < NEAR_DC_HZ {
            COARSE_THR_NEAR_DC
        } else {
            COARSE_THR
        };
        if self.search_at < self.x_base {
            self.search_at = self.x_base;
        }
        if end >= self.wait_until {
            while self.search_at + span + ((PRE_LEN + 8) * SPS) as i64 + 12 < end {
                let s = self.search_at;
                let m = self.coarse(s);
                if m < thr {
                    self.search_at += 2;
                    continue;
                }
                let mut best = s;
                let mut bm = m;
                for q in s - 2..=s + 10 {
                    if q < self.x_base {
                        continue;
                    }
                    let v = self.coarse(q);
                    if v > bm {
                        bm = v;
                        best = q;
                    }
                }
                match self.burst(best, end, t_base) {
                    None => break,
                    Some(b) => {
                        if let Some(b) = b {
                            out.push(b);
                        }
                    }
                }
                if self.search_at <= s {
                    self.search_at = s + (SPS * 4) as i64;
                }
            }
        }
        // keep what the search and a burst still need
        let keep = self.search_at - 64;
        if keep - self.x_base > KEEP {
            let d = (keep - self.x_base) as usize;
            self.x.drain(..d);
            self.xa.drain(..d);
            self.x_base = keep;
        }
        // a burst never longer than ~1800 symbols x 4: bound the buffer if the search fell behind (it does not; a guard)
        let cap = 400_000;
        if self.x.len() > cap {
            let d = self.x.len() - cap;
            self.x.drain(..d);
            self.xa.drain(..d);
            self.x_base += d as i64;
            self.search_at = self.search_at.max(self.x_base);
        }
    }

    /// `None`: more samples needed. `Some(None)`: no burst here, the search moved on. `Some(Some(b))`: a burst.
    fn burst(&mut self, s0: i64, end: i64, t_base: f64) -> Option<Option<Burst>> {
        let mut y = Vec::with_capacity(SEARCH_SYMS);
        self.ref_products(s0 as f64, SEARCH_SYMS, &mut y);
        // coherent frequency search on A1 + A2
        let steps = (2.0 * MAX_CFO / 1.5).round() as usize + 1;
        let mut mags = Vec::with_capacity(steps);
        let (mut bf, mut bv) = (0.0, -1.0);
        for i in 0..steps {
            let f = -MAX_CFO + 1.5 * i as f64;
            let v = corr_at(&y, f, 0, SEARCH_SYMS).norm() as f64;
            mags.push(v);
            if v > bv {
                bv = v;
                bf = f;
            }
        }
        let i = ((bf + MAX_CFO) / 1.5).round() as usize;
        if i > 0 && i + 1 < mags.len() {
            let (a, b, c) = (mags[i - 1], mags[i], mags[i + 1]);
            let den = a - 2.0 * b + c;
            if den < 0.0 {
                bf += 1.5 * 0.5 * (a - c) / den;
            }
        }
        // timing
        let mut tv = [0f64; 5];
        for d in 0..5 {
            self.ref_products((s0 + d as i64 - 2) as f64, SEARCH_SYMS, &mut y);
            tv[d] = corr_at(&y, bf, 0, SEARCH_SYMS).norm() as f64;
        }
        let mut bd = 2;
        for d in 0..5 {
            if tv[d] > tv[bd] {
                bd = d;
            }
        }
        let mut tau = bd as f64 - 2.0;
        if bd > 0 && bd < 4 {
            let den = tv[bd - 1] - 2.0 * tv[bd] + tv[bd + 1];
            if den < 0.0 {
                tau += 0.5 * (tv[bd - 1] - tv[bd + 1]) / den;
            }
        }
        let t0 = s0 as f64 + tau;
        self.ref_products(t0, SEARCH_SYMS, &mut y);
        let c1 = corr_at(&y, bf, 0, A_LEN);
        let c2 = corr_at(&y, bf, A_LEN, SEARCH_SYMS);
        let df = (c2 * c1.conj()).arg() as f64 * BAUD / (2.0 * PI * A_LEN as f64);
        if df.abs() < 6.0 {
            bf += df;
        }
        let call = corr_at(&y, bf, 0, SEARCH_SYMS);
        let h = call / SEARCH_SYMS as f32;
        let se: f64 = y.iter().map(|v| v.norm_sqr() as f64).sum();
        if (call.norm_sqr() as f64) < 0.3 * SEARCH_SYMS as f64 * se || h.norm_sqr() < 1e-12 {
            self.search_at = self.search_at.max(s0) + 2;
            return Some(None);
        }
        // M1
        let sym = |i: usize, x: &[C], xb: i64| {
            cubic_at(x, t0 + (i * SPS) as f64 - xb as f64)
                * C::from_polar(1.0, (-2.0 * PI * bf * i as f64 / BAUD) as f32)
        };
        let ms: Vec<C> = (0..M1_LEN)
            .map(|j| sym(SEARCH_SYMS + j, &self.x, self.x_base) * h.conj())
            .collect();
        let (mut m1, mut bs) = (0usize, -1e30f64);
        for sc in 0..8 {
            let sum: f64 = (0..M1_LEN)
                .map(|j| {
                    let s = if phy::m_bit(sc as i32, j as i32) != 0 {
                        -1.0
                    } else {
                        1.0
                    };
                    s * ms[j].re as f64
                })
                .sum();
            if sum > bs {
                bs = sum;
                m1 = sc;
            }
        }
        let me: f64 = ms.iter().map(|v| v.norm_sqr() as f64).sum();
        let score = bs / (M1_LEN as f64 * me + 1e-30).sqrt();
        if score < 0.3 {
            self.search_at = (self.search_at + 2).max(s0 + (SEARCH_SYMS * SPS) as i64);
            return Some(None);
        }
        let nsym = phy::burst_syms(m1 as i32) as usize;
        let need = t0.ceil() as i64 + ((nsym + KL + 8) * SPS) as i64;
        if need >= end {
            self.wait_until = need + 1;
            return None;
        }
        self.info.bursts += 1;
        // half-symbol samples, derotated
        let nu = 2 * nsym + 4 * KL + 4;
        let uoff = 2 * KL + 2;
        let take = |si: f64, x: &[C], xb: i64| {
            cubic_at(x, t0 + si * SPS as f64 - xb as f64)
                * C::from_polar(1.0, (-2.0 * PI * bf * si / BAUD) as f32)
        };
        let mut u: Vec<C> = (0..nu)
            .map(|m| take((m as f64 - uoff as f64) / 2.0, &self.x, self.x_base))
            .collect();
        let pw: f64 = (0..PRE_LEN)
            .map(|i| u[uoff + 2 * i].norm_sqr() as f64)
            .sum::<f64>()
            / PRE_LEN as f64;
        let r = phy::rate(m1 as i32);
        let bps = r.bits_per_sym as usize;
        let blocks = r.blocks as usize;
        let pre = preamble(m1);
        let scr = scrambler(blocks * DATA_LEN);
        let ncoded = phy::coded_bits(m1 as i32) as usize;
        let mut ok = false;
        let mut pdu = Vec::new();
        let mut sig2 = 1.0f64;
        for mode in 0..3 {
            let mut data = vec![C::default(); blocks * DATA_LEN];
            let mut probe_err = vec![1.0f64; blocks + 1];
            if mode == 2 {
                sig2 = known_only(
                    &mut u,
                    uoff,
                    t0,
                    bf,
                    &self.x,
                    self.x_base,
                    m1,
                    &mut data,
                    &mut probe_err,
                    &scr,
                );
            } else {
                sig2 = equalise(
                    &u,
                    uoff,
                    h,
                    mode == 0,
                    bps,
                    blocks,
                    pre,
                    &scr,
                    &mut data,
                    &mut probe_err,
                );
            }
            let mut soft = vec![0f32; ncoded];
            for s in 0..data.len() {
                let blk = s / DATA_LEN;
                let e = (0.5 * (probe_err[blk] + probe_err[blk + 1])).max(1e-4);
                soft_bits(
                    bps,
                    data[s],
                    (1.0 / e) as f32,
                    &mut soft[s * bps..s * bps + bps],
                );
            }
            pdu = decode_soft(m1, &soft);
            let mut msgs = vec![onair_hfdl::parse::Msg::default(); 2];
            if onair_hfdl::parse::parse_pdu(&pdu, &mut msgs).is_some() {
                ok = true;
                break;
            }
        }
        let t_start = t_base + t0 / FS - PREKEY as f64 / BAUD;
        let snr = (-10.0 * sig2.log10()) as f32;
        let lvl = (10.0 * (pw + 1e-20).log10()) as f32;
        self.info.level_db = lvl;
        self.info.snr_db = snr;
        self.info.cfo_hz = bf as f32;
        if ok {
            self.search_at = t0 as i64 + ((nsym - 40) * SPS) as i64;
            self.info.good += 1;
            self.info.last_bps = r.bps;
        } else {
            self.info.bad += 1;
            self.search_at = s0 + (SEARCH_SYMS * SPS) as i64;
        }
        Some(Some(Burst {
            m1,
            pdu,
            ok,
            t_start,
            snr_db: snr,
            level_db: lvl,
            cfo_hz: bf,
        }))
    }
}

/// Modes 0 and 1: decision feedback equaliser (or without its taps adapting: the gain and phase tracker alone).
/// Fills the derotated data symbols and the error on each probe; returns the mean error on the known symbols.
fn equalise(
    u: &[C],
    uoff: usize,
    h: C,
    eq_on: bool,
    bps: usize,
    blocks: usize,
    pre: &[i8; PRE_LEN],
    scr: &[i8],
    data: &mut [C],
    probe_err: &mut [f64],
) -> f64 {
    let nf = 2 * KL + 1;
    let mut w = vec![C::default(); nf];
    let mut b = [C::default(); NB];
    let mut dp = [C::default(); NB];
    w[KL] = h.conj() / (h.norm_sqr() + 1e-30);
    let mut theta = 0f32;
    let mut err_known = 0f64;
    let mut n_known = 0usize;
    let run = |i: usize,
               known: Option<C>,
               mu: f32,
               di: usize,
               w: &mut Vec<C>,
               b: &mut [C; NB],
               dp: &mut [C; NB],
               theta: &mut f32,
               ek: &mut f64,
               nk: &mut usize|
     -> C {
        let v = &u[uoff + 2 * i - KL..uoff + 2 * i - KL + nf];
        let mut yv = C::default();
        let mut nrm = 1e-9f32;
        for q in 0..nf {
            yv += w[q] * v[q];
            nrm += v[q].norm_sqr();
        }
        for q in 0..NB {
            yv += b[q] * dp[q];
            nrm += dp[q].norm_sqr();
        }
        let rr = C::from_polar(1.0, -*theta);
        let z = yv * rr;
        let d = match known {
            Some(r) => r,
            None => {
                let sg = scr[di] as f32;
                psk(bps, decide(bps, z * sg)) * sg
            }
        };
        let e = d - z;
        if known.is_some() {
            *ek += e.norm_sqr() as f64;
            *nk += 1;
        }
        let ee = e * rr.conj();
        let g = mu / nrm;
        if eq_on {
            for q in 0..nf {
                w[q] += ee * v[q].conj() * g;
            }
            for q in 0..NB {
                b[q] += ee * dp[q].conj() * g;
            }
        }
        *theta += 0.03 * (z * d.conj()).im / (d.norm_sqr() + 1e-9);
        for q in (1..NB).rev() {
            dp[q] = dp[q - 1];
        }
        dp[0] = d;
        z
    };
    for pass in 0..2 {
        dp = [C::default(); NB];
        theta = 0.0;
        err_known = 0.0;
        n_known = 0;
        for i in 0..PRE_LEN {
            run(
                i,
                Some(C::new(pre[i] as f32, 0.0)),
                if pass == 0 { 0.25 } else { 0.1 },
                0,
                &mut w,
                &mut b,
                &mut dp,
                &mut theta,
                &mut err_known,
                &mut n_known,
            );
        }
    }
    let pre_err = err_known / n_known.max(1) as f64;
    err_known = 0.0;
    n_known = 0;
    probe_err[0] = pre_err;
    let mut i = PRE_LEN;
    let mut di = 0;
    for blk in 0..blocks {
        for _ in 0..DATA_LEN {
            data[di] = run(
                i,
                None,
                0.15,
                di,
                &mut w,
                &mut b,
                &mut dp,
                &mut theta,
                &mut err_known,
                &mut n_known,
            ) * scr[di] as f32;
            i += 1;
            di += 1;
        }
        let (e0, n0) = (err_known, n_known);
        for q in 0..T_LEN {
            run(
                i,
                Some(C::new(phy::T[q] as f32, 0.0)),
                0.5,
                0,
                &mut w,
                &mut b,
                &mut dp,
                &mut theta,
                &mut err_known,
                &mut n_known,
            );
            i += 1;
        }
        probe_err[blk + 1] = (err_known - e0) / (n_known - n0).max(1) as f64;
    }
    (err_known / n_known.max(1) as f64).max(1e-4)
}

/// Mode 2: known symbols only. The gain from the last training blocks and every probe, interpolated across the data;
/// before that the symbol timing over the burst from the probes (offset and drift), the symbols taken again.
fn known_only(
    u: &mut [C],
    uoff: usize,
    t0: f64,
    bf: f64,
    x: &[C],
    x_base: i64,
    m1: usize,
    data: &mut [C],
    probe_err: &mut [f64],
    scr: &[i8],
) -> f64 {
    let r = phy::rate(m1 as i32);
    let nb = r.blocks as usize;
    let pre = preamble(m1);
    let (mut sw, mut sx, mut sy, mut sxx, mut sxy) = (0f64, 0f64, 0f64, 0f64, 0f64);
    for b2 in 0..nb {
        let i0 = PRE_LEN + b2 * BLOCK_LEN + DATA_LEN;
        let mut c = [0f64; 3];
        for (k, d) in [-1i64, 0, 1].iter().enumerate() {
            let mut a = C::default();
            for q in 0..T_LEN {
                a += u[(uoff as i64 + 2 * (i0 + q) as i64 + d) as usize] * phy::T[q] as f32;
            }
            c[k] = a.norm() as f64;
        }
        let den = c[0] - 2.0 * c[1] + c[2];
        if den >= 0.0 || c[1] < c[0] || c[1] < c[2] {
            continue;
        }
        let tau = 0.25 * (c[0] - c[2]) / den;
        let wgt = c[1] * c[1];
        let xx = i0 as f64 + 0.5 * T_LEN as f64;
        sw += wgt;
        sx += wgt * xx;
        sy += wgt * tau;
        sxx += wgt * xx * xx;
        sxy += wgt * xx * tau;
    }
    let dd = sw * sxx - sx * sx;
    if sw > 0.0 && dd > 1e-9 * sw * sw {
        let slope = (sw * sxy - sx * sy) / dd;
        let off = (sy - slope * sx) / sw;
        if slope.abs() < 4e-4 && off.abs() < 0.5 {
            for m in 0..u.len() {
                let si = (m as f64 - uoff as f64) / 2.0;
                u[m] = cubic_at(x, t0 + (si + off + slope * si) * SPS as f64 - x_base as f64)
                    * C::from_polar(1.0, (-2.0 * PI * bf * si / BAUD) as f32);
            }
        }
    }
    let at = |i: usize| u[uoff + 2 * i];
    let mut g = vec![C::default(); nb + 1];
    let mut ctr = vec![0f64; nb + 1];
    {
        let i0 = PRE_LEN - TRAIN * T_LEN;
        let mut a = C::default();
        for i in i0..PRE_LEN {
            a += at(i) * pre[i] as f32;
        }
        g[0] = a / (PRE_LEN - i0) as f32;
        ctr[0] = 0.5 * (i0 + PRE_LEN) as f64;
    }
    for b2 in 0..nb {
        let i0 = PRE_LEN + b2 * BLOCK_LEN + DATA_LEN;
        let mut a = C::default();
        for q in 0..T_LEN {
            a += at(i0 + q) * phy::T[q] as f32;
        }
        g[b2 + 1] = a / T_LEN as f32;
        ctr[b2 + 1] = i0 as f64 + 0.5 * T_LEN as f64;
    }
    let gain_at = |i: f64| {
        let mut k = 0;
        while k + 2 < g.len() && i > ctr[k + 1] {
            k += 1;
        }
        let f = ((i - ctr[k]) / (ctr[k + 1] - ctr[k])) as f32;
        g[k] * (1.0 - f) + g[k + 1] * f
    };
    let (mut e_all, mut n_all) = (0f64, 0usize);
    let mut di = 0;
    for b2 in 0..nb {
        let i0 = PRE_LEN + b2 * BLOCK_LEN;
        for q in 0..DATA_LEN {
            let gi = gain_at((i0 + q) as f64);
            data[di] = at(i0 + q) * gi.conj() / (gi.norm_sqr() + 1e-12) * scr[di] as f32;
            di += 1;
        }
        let mut e = 0f64;
        for q in 0..T_LEN {
            let gi = gain_at((i0 + DATA_LEN + q) as f64);
            let z = at(i0 + DATA_LEN + q) * gi.conj() / (gi.norm_sqr() + 1e-12);
            e += (z - C::new(phy::T[q] as f32, 0.0)).norm_sqr() as f64;
        }
        probe_err[b2 + 1] = e / T_LEN as f64;
        e_all += e;
        n_all += T_LEN;
    }
    probe_err[0] = if probe_err.len() > 1 {
        probe_err[1]
    } else {
        1.0
    };
    (e_all / n_all.max(1) as f64).max(1e-4)
}
