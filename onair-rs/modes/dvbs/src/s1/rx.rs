// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-S receive chain after the timing recovery: QPSK carrier recovery (fourth-power estimate and a soft decision
//! phase locked loop), the search of the code rate, puncturing phase and constellation variant, and the streaming
//! decoder (Viterbi, de-interleaver, Reed-Solomon, energy dispersal). Port of `dvbs_carrier.cpp` and `dvbs_s1.cpp`.

use super::viterbi;
use super::{BITS, ConvInterleaver, PUNCT, RS, STEPS, SYM_PER, dispersal};
use onair_core::Complex32;
use rustfft::FftPlanner;
use std::collections::VecDeque;
use std::f32::consts::FRAC_1_SQRT_2;
use std::f64::consts::PI;

// ============================================================================ carrier recovery
/// Fourth-power estimate of the carrier of timing recovered QPSK symbols.
#[derive(Clone, Copy, Debug, Default)]
pub struct QpskEstimate {
    pub ok: bool,
    /// Cycles per symbol, within +-1/8.
    pub freq: f64,
    /// Radians at the first symbol, modulo 90 degrees.
    pub phase: f64,
    /// Height of the line over the mean of the spectrum.
    pub ratio: f64,
}

/// `n` is rounded down to a power of two (at most 16384).
pub fn qpsk_estimate(z: &[Complex32]) -> QpskEstimate {
    let mut e = QpskEstimate::default();
    let mut lg = 0;
    while (2usize << lg) <= z.len() && lg < 14 {
        lg += 1;
    }
    if lg < 9 {
        return e;
    }
    let n = 1usize << lg;
    let mut v: Vec<rustfft::num_complex::Complex<f32>> = z[..n]
        .iter()
        .map(|&x| {
            let a = x.norm();
            let u = if a > 1e-9 && a.is_finite() {
                x / a
            } else {
                Complex32::new(1.0, 0.0)
            };
            let u2 = u * u;
            let u4 = u2 * u2;
            rustfft::num_complex::Complex::new(u4.re, u4.im)
        })
        .collect();
    FftPlanner::new().plan_fft_forward(n).process(&mut v);
    let mag: Vec<f32> = v.iter().map(|c| c.norm()).collect();
    let mut kp = 0;
    for i in 1..n {
        if mag[i] > mag[kp] {
            kp = i;
        }
    }
    let sum: f64 = mag.iter().map(|&m| (m as f64) * m as f64).sum();
    let mean = (sum - (mag[kp] as f64).powi(2)) / (n - 1) as f64;
    e.ratio = (mag[kp] as f64).powi(2) / mean.max(1e-30);
    let (a, b, c) = (mag[(kp + n - 1) % n], mag[kp], mag[(kp + 1) % n]);
    let den = a as f64 - 2.0 * b as f64 + c as f64;
    let d = if den != 0.0 {
        0.5 * (a as f64 - c as f64) / den
    } else {
        0.0
    };
    let mut f4 = (kp as f64 + d) / n as f64;
    if f4 > 0.5 {
        f4 -= 1.0;
    }
    e.freq = f4 / 4.0;
    let arg = (v[kp].im as f64).atan2(v[kp].re as f64);
    let phi4 = arg - PI * d * (n as f64 - 1.0) / n as f64 - PI;
    e.phase = (phi4 / 4.0) % (PI / 2.0);
    e.ok = e.ratio > 25.0 && e.freq.is_finite();
    e
}

/// QPSK carrier loop: the maximum likelihood detector (tanh of the soft decisions), updated every 8 symbols.
#[derive(Clone, Debug)]
pub struct QpskPll {
    theta: f64,
    omega: f64,
    kp: f64,
    ki: f64,
    lock: f32,
    snr_db: f32,
    sigma2: f32,
    amp: f32,
    m2: f64,
    m4: f64,
    c4re: f64,
    count: usize,
}

impl Default for QpskPll {
    fn default() -> Self {
        QpskPll {
            theta: 0.0,
            omega: 0.0,
            kp: 0.0,
            ki: 0.0,
            lock: 0.0,
            snr_db: 0.0,
            sigma2: 0.1,
            amp: FRAC_1_SQRT_2,
            m2: 1.0,
            m4: 1.0,
            c4re: 0.0,
            count: 0,
        }
    }
}

impl QpskPll {
    pub fn start(&mut self, freq: f64, phase: f64, bnt: f64) {
        *self = QpskPll {
            theta: phase,
            omega: 2.0 * PI * freq,
            ..Default::default()
        };
        self.set_bandwidth(bnt);
    }

    pub fn set_bandwidth(&mut self, bnt: f64) {
        let zeta = 0.707;
        let kd = 1.4;
        let th = bnt / (zeta + 1.0 / (4.0 * zeta));
        let d = 1.0 + 2.0 * zeta * th + th * th;
        self.kp = 4.0 * zeta * th / d / kd;
        self.ki = 4.0 * th * th / d / kd;
    }

    /// Carrier offset in cycles per symbol.
    pub fn freq(&self) -> f64 {
        self.omega / (2.0 * PI)
    }
    /// About 1 when locked.
    pub fn lock(&self) -> f32 {
        self.lock
    }
    pub fn snr_db(&self) -> f32 {
        self.snr_db
    }

    pub fn process(&mut self, z: &[Complex32], out: &mut [Complex32]) {
        let n = z.len().min(out.len());
        let (mut m2, mut m4, mut c4) = (0f64, 0f64, 0f64);
        let mut gain = self.amp / self.sigma2.max(1e-3);
        let mut i = 0;
        while i < n {
            let m = (n - i).min(8);
            let (th0, om) = (self.theta, self.omega);
            let mut e = 0f32;
            for k in 0..m {
                let ph = th0 + k as f64 * om;
                let (s, c) = (ph as f32).sin_cos();
                let x = z[i + k];
                let r = x.re * c + x.im * s;
                let q = x.im * c - x.re * s;
                out[i + k] = Complex32::new(r, q);
                let ti = (gain * r).tanh();
                let tq = (gain * q).tanh();
                e += ti * q - tq * r;
                let p = (r * r + q * q) as f64;
                m2 += p;
                m4 += p * p;
                let a2 = (r * r - q * q) as f64;
                let b2 = 2.0 * (r * q) as f64;
                c4 += a2 * a2 - b2 * b2;
            }
            if !e.is_finite() {
                e = 0.0;
            }
            self.theta += m as f64 * om + self.kp * e as f64;
            self.omega += self.ki * e as f64;
            if !self.theta.is_finite() || !self.omega.is_finite() {
                self.theta = 0.0;
                self.omega = 0.0;
            }
            self.theta = (self.theta + PI).rem_euclid(2.0 * PI) - PI;
            let c0 = self.count;
            self.count += m;
            if (self.count >> 8) != (c0 >> 8) {
                let s = (2.0 * self.m2 * self.m2 - self.m4).max(0.0).sqrt();
                let nn = (self.m2 - s).max(1e-4);
                self.sigma2 = (nn / 2.0).min(2.0) as f32;
                self.amp = (s / 2.0).sqrt() as f32;
                gain = self.amp / self.sigma2.max(1e-3);
                self.snr_db = (10.0 * (s / nn).max(1e-6).log10()) as f32;
            }
            i += m;
        }
        if n > 0 && m2.is_finite() && m4.is_finite() {
            let w = (n as f64 / 2048.0).min(1.0);
            self.m2 += w * (m2 / n as f64 - self.m2);
            self.m4 += w * (m4 / n as f64 - self.m4);
            let pw = (m4 / n as f64).max(1e-9);
            self.c4re += w * (-(c4 / n as f64) / pw - self.c4re);
            self.lock = self.c4re.clamp(0.0, 1.0) as f32;
        }
    }
}

// ============================================================================ hypotheses
/// The four constellation variants left after the loop settled: identity, +90 degrees, spectral inversion,
/// inversion and +90 degrees.
#[inline]
pub fn variant(z: Complex32, v: usize) -> Complex32 {
    match v & 3 {
        0 => z,
        1 => Complex32::new(-z.im, z.re),
        2 => Complex32::new(z.re, -z.im),
        _ => Complex32::new(z.im, z.re),
    }
}

/// A code rate / puncturing phase / variant found in the symbols.
#[derive(Clone, Copy, Debug, Default)]
pub struct S1Hypothesis {
    pub ok: bool,
    pub variant: usize,
    pub rate: usize,
    pub offset: usize,
    pub score: f64,
    pub second: f64,
    pub packets: usize,
    pub inverted: bool,
}

/// Where a stream that starts at serial position `s0` of the puncturing period begins a trellis step: (values to
/// drop, step phase).
fn align_start(rate: usize, s0: usize) -> (usize, usize) {
    let mut cum = 0;
    let k = STEPS[rate];
    for i in 0..k {
        let n = PUNCT[rate][i].count_ones() as usize;
        if s0 == cum {
            return (0, i);
        }
        if n == 2 && s0 == cum + 1 {
            return (1, (i + 1) % k);
        }
        cum += n;
    }
    (0, 0)
}

/// Serial soft values -> depunctured i8 pairs for whole puncturing periods; returns the values used.
fn depuncture(llr: &[f32], rate: usize, phase: usize, scale: f32, out: &mut Vec<i8>) -> usize {
    out.clear();
    let k = STEPS[rate];
    let per = BITS[rate];
    let periods = llr.len() / per;
    let q = |v: f32| (v * scale).clamp(-127.0, 127.0) as i8;
    let mut p = 0;
    for _ in 0..periods {
        for i in 0..k {
            let pat = PUNCT[rate][(phase + i) % k];
            let x = if pat & 1 != 0 {
                p += 1;
                q(llr[p - 1])
            } else {
                0
            };
            let y = if pat & 2 != 0 {
                p += 1;
                q(llr[p - 1])
            } else {
                0
            };
            out.push(x);
            out.push(y);
        }
    }
    p
}

fn bits_to_bytes(bits: &[u8], off: usize) -> Vec<u8> {
    let n = (bits.len().saturating_sub(off)) / 8;
    (0..n)
        .map(|i| {
            bits[off + 8 * i..off + 8 * i + 8]
                .iter()
                .fold(0u8, |a, &b| (a << 1) | (b & 1))
        })
        .collect()
}

/// Finds the byte phase and packet position from the 0x47 / 0xB8 sync bytes: (hits, bit offset, byte position,
/// inverted, packets examined).
pub fn find_sync(bits: &[u8]) -> (usize, usize, usize, bool, usize) {
    if bits.len() < 8 * 204 * 8 {
        return (0, 0, 0, false, 0);
    }
    let mut best = (0usize, 0usize, 0usize);
    for off in 0..8 {
        let by = bits_to_bytes(bits, off);
        for pos in 0..204 {
            let mut score = 0;
            let mut i = pos;
            while i < by.len() {
                score += (by[i] == 0x47 || by[i] == 0xB8) as usize;
                i += 204;
            }
            if score > best.0 {
                best = (score, off, pos);
            }
        }
    }
    let (score, off, pos) = best;
    if score == 0 {
        return (0, 0, 0, false, 0);
    }
    let blocks = (bits.len() - off - 8 * pos) / 8 / 204;
    let by = bits_to_bytes(bits, off);
    let s: Vec<u8> = by.iter().skip(pos).step_by(204).copied().collect();
    let mut best_vote = -1i64;
    let mut pol = false;
    for p in [false, true] {
        for g0 in 0..8 {
            let mut v = 0i64;
            for (m, &b) in s.iter().enumerate() {
                let want = if (m + 8 - g0) % 8 == 0 { 0xB8 } else { 0x47 };
                v += ((b ^ if p { 0xFF } else { 0 }) == want) as i64;
            }
            if v > best_vote {
                best_vote = v;
                pol = p;
            }
        }
    }
    (score, off, pos, pol, blocks)
}

fn soft_scale(llr: &[f32]) -> f32 {
    let mean = llr.iter().map(|v| v.abs() as f64).sum::<f64>() / llr.len().max(1) as f64;
    (22.0 / mean.max(1e-6)).min(40.0) as f32
}

/// Looks for the code rate, puncturing phase and constellation variant in carrier-corrected symbols (at least
/// 16000). `rate_hint`: `None` tries all five rates.
pub fn search(y: &[Complex32], rate_hint: Option<usize>) -> S1Hypothesis {
    let mut best = S1Hypothesis::default();
    if y.len() < 16000 {
        return best;
    }
    let y = &y[..y.len().min(32768)];
    let mut second = 0f64;
    let mut soft = Vec::new();
    let mut bits = Vec::new();
    let mut dec = Vec::new();
    for v in 0..4 {
        let llr: Vec<f32> = y
            .iter()
            .flat_map(|&z| {
                let u = variant(z, v);
                [u.re, u.im]
            })
            .collect();
        let scale = soft_scale(&llr);
        for r in 0..5 {
            if rate_hint.is_some_and(|h| h != r) {
                continue;
            }
            for o in 0..SYM_PER[r] {
                let (drop, phase) = align_start(r, (2 * o) % BITS[r]);
                depuncture(&llr[drop..], r, phase, scale, &mut soft);
                bits.clear();
                bits.resize(soft.len() / 2, 0);
                viterbi::decode(&soft, &mut bits, &mut dec);
                let (hits, _, _, inv, blocks) = find_sync(&bits);
                let sc = if blocks > 0 {
                    hits as f64 / blocks as f64
                } else {
                    0.0
                };
                if sc > best.score {
                    second = best.score;
                    best = S1Hypothesis {
                        ok: false,
                        variant: v,
                        rate: r,
                        offset: o,
                        score: sc,
                        second: 0.0,
                        packets: blocks,
                        inverted: inv,
                    };
                } else if sc > second {
                    second = sc;
                }
            }
        }
    }
    best.second = second;
    best.ok = best.packets >= 12 && best.score >= 0.33 && best.score > 2.0 * second;
    best
}

// ============================================================================ streaming decoder
const WIN_L: usize = 192;

/// Streaming decoder for one hypothesis: carrier-corrected symbols in, 188-byte packets out.
pub struct S1Decoder {
    h: S1Hypothesis,
    started: bool,
    sync_locked: bool,
    inverted: bool,
    llr: Vec<f32>,
    skip: usize,
    phase: usize,
    carry: Vec<i8>,
    bits: Vec<u8>,
    after: Vec<u8>,
    held: VecDeque<([u8; 188], i32)>,
    out: Vec<[u8; 188]>,
    deint: ConvInterleaver,
    warm: usize,
    group: usize,
    have_group: bool,
    consec_bad: usize,
    sync_misses: usize,
    ber: f64,
    soft: Vec<i8>,
    dec: Vec<[u8; 64]>,
    vbits: Vec<u8>,
    /// Counters since start.
    pub packets: u64,
    pub rs_clean: u64,
    pub rs_corrected: u64,
    pub rs_failed: u64,
    pub sync_losses: u64,
}

impl Default for S1Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl S1Decoder {
    pub fn new() -> Self {
        S1Decoder {
            h: S1Hypothesis::default(),
            started: false,
            sync_locked: false,
            inverted: false,
            llr: Vec::new(),
            skip: 0,
            phase: 0,
            carry: Vec::new(),
            bits: Vec::new(),
            after: Vec::new(),
            held: VecDeque::new(),
            out: Vec::new(),
            deint: ConvInterleaver::new(true),
            warm: 0,
            group: 0,
            have_group: false,
            consec_bad: 0,
            sync_misses: 0,
            ber: 0.0,
            soft: Vec::new(),
            dec: Vec::new(),
            vbits: Vec::new(),
            packets: 0,
            rs_clean: 0,
            rs_corrected: 0,
            rs_failed: 0,
            sync_losses: 0,
        }
    }

    /// `skipped`: symbols between the first symbol of the window the hypothesis was found in and the first one pushed.
    pub fn start(&mut self, h: S1Hypothesis, skipped: u64) {
        let losses = self.sync_losses;
        *self = S1Decoder::new();
        self.sync_losses = losses;
        self.h = h;
        self.h.offset = ((h.offset as u64 + skipped) % SYM_PER[h.rate] as u64) as usize;
        self.started = true;
        let (d, p) = align_start(h.rate, (2 * self.h.offset) % BITS[h.rate]);
        self.skip = d;
        self.phase = p;
    }

    pub fn reset(&mut self) {
        let losses = self.sync_losses;
        *self = S1Decoder::new();
        self.sync_losses = losses;
    }

    pub fn started(&self) -> bool {
        self.started
    }
    pub fn synced(&self) -> bool {
        self.sync_locked
    }
    pub fn hypothesis(&self) -> &S1Hypothesis {
        &self.h
    }
    pub fn rate(&self) -> usize {
        self.h.rate
    }
    /// Fraction of bytes Reed-Solomon had to change.
    pub fn byte_error_rate(&self) -> f64 {
        self.ber
    }

    pub fn push(&mut self, y: &[Complex32]) {
        if !self.started {
            return;
        }
        for &z in y {
            let u = variant(z, self.h.variant);
            self.llr.push(u.re);
            self.llr.push(u.im);
        }
        if self.llr.len() >= 32768 {
            self.process();
        }
    }

    /// Decode what waits for a full window (the end of a recording).
    pub fn flush(&mut self) {
        if self.started && !self.llr.is_empty() {
            self.process();
        }
    }

    /// Takes the decoded packets (those Reed-Solomon could not repair have the transport error indicator set).
    pub fn take_packets(&mut self, out: &mut Vec<[u8; 188]>) {
        out.append(&mut self.out);
    }

    fn process(&mut self) {
        if self.skip > 0 {
            let k = self.skip.min(self.llr.len());
            self.llr.drain(..k);
            self.skip -= k;
        }
        let p = BITS[self.h.rate];
        let m = self.llr.len() / p * p;
        if m == 0 {
            return;
        }
        let scale = soft_scale(&self.llr[..m]);
        let mut soft = std::mem::take(&mut self.soft);
        depuncture(&self.llr[..m], self.h.rate, self.phase, scale, &mut soft);
        self.llr.drain(..m);
        let mut window = std::mem::take(&mut self.carry);
        window.extend_from_slice(&soft);
        self.soft = soft;
        let steps = window.len() / 2;
        self.vbits.clear();
        self.vbits.resize(steps, 0);
        viterbi::decode(&window, &mut self.vbits, &mut self.dec);
        let from = if window.len() == self.soft.len() {
            0
        } else {
            WIN_L
        };
        let to = steps.saturating_sub(WIN_L);
        if to > from {
            self.bits.extend_from_slice(&self.vbits[from..to]);
        }
        let keep = (window.len() / 2).min(2 * WIN_L);
        self.carry = window[window.len() - 2 * keep..].to_vec();

        if !self.sync_locked {
            self.find_sync();
        }
        if !self.sync_locked {
            return;
        }
        let nb = self.bits.len() / 8 / 12 * 12;
        if nb == 0 {
            return;
        }
        let mut by = bits_to_bytes(&self.bits[..nb * 8], 0);
        self.bits.drain(..nb * 8);
        if self.inverted {
            by.iter_mut().for_each(|b| *b = !*b);
        }
        self.deint.process(&mut by);
        self.after.extend_from_slice(&by);
        let ks = dispersal();
        let mut pos = 0;
        let (mut fixed, mut nblk) = (0u64, 0u64);
        while self.after.len() - pos >= 204 {
            if self.warm > 0 {
                self.warm -= 1;
                pos += 204;
                continue;
            }
            let blk = &mut self.after[pos..pos + 204];
            let sync_ok = blk[0] == 0x47 || blk[0] == 0xB8;
            let r = RS.decode(blk, false);
            self.packets += 1;
            nblk += 1;
            let mut pkt = [0u8; 188];
            pkt.copy_from_slice(&blk[..188]);
            if r < 0 {
                self.rs_failed += 1;
                self.consec_bad += 1;
            } else {
                self.consec_bad = 0;
                if r == 0 {
                    self.rs_clean += 1;
                } else {
                    self.rs_corrected += 1;
                    fixed += r as u64;
                }
            }
            if r >= 0 && pkt[0] == 0xB8 {
                self.group = 0;
                self.have_group = true;
            } else if self.have_group {
                self.group = (self.group + 1) % 8;
            }
            if self.have_group && self.consec_bad < 8 {
                pkt[0] = 0x47;
                for j in 1..188 {
                    pkt[j] ^= ks[self.group][j];
                }
                if r < 0 {
                    pkt[1] |= 0x80;
                }
                self.deliver(pkt, r);
            }
            if r >= 0 || sync_ok {
                self.sync_misses = 0;
            } else {
                self.sync_misses += 1;
            }
            if self.sync_misses > 100 || self.consec_bad >= 48 {
                self.sync_locked = false;
                self.started = false;
                self.sync_losses += 1;
                self.bits.clear();
                self.after.clear();
                self.carry.clear();
                self.llr.clear();
                self.have_group = false;
                self.release(0);
                return;
            }
            pos += 204;
        }
        self.after.drain(..pos);
        if nblk > 0 {
            self.ber = 0.9 * self.ber + 0.1 * (fixed as f64 / (nblk * 204) as f64);
        }
    }

    // A corrected block next to a loss of signal can be a false correction: it is held for three blocks; when three
    // fail behind it, it goes out with the error flag set.
    fn deliver(&mut self, pkt: [u8; 188], r: i32) {
        if self.held.is_empty() && r <= 0 {
            self.out.push(pkt);
            return;
        }
        self.held.push_back((pkt, r));
        if r < 0 && self.consec_bad == 3 {
            for e in self.held.iter_mut() {
                if e.1 > 0 {
                    e.0[1] |= 0x80;
                }
            }
        }
        self.release(3);
    }

    fn release(&mut self, keep: usize) {
        while let Some(f) = self.held.front() {
            if self.held.len() > keep || f.1 <= 0 {
                if let Some(e) = self.held.pop_front() {
                    self.out.push(e.0);
                }
            } else {
                break;
            }
        }
    }

    fn find_sync(&mut self) {
        if self.bits.len() < 8 * 204 * 14 {
            return;
        }
        let (hits, off, pos, inv, blocks) = find_sync(&self.bits);
        if hits < 10 || hits * 2 < blocks {
            if self.bits.len() > 8 * 204 * 40 {
                self.bits.drain(..8 * 204 * 20);
            }
            return;
        }
        self.inverted = inv;
        self.bits.drain(..off + 8 * pos);
        self.sync_locked = true;
        self.deint = ConvInterleaver::new(true);
        self.warm = 12;
        self.have_group = false;
        self.after.clear();
        self.consec_bad = 0;
        self.sync_misses = 0;
    }
}
