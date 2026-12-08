// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRaWAN FSK (DR7, 50 kbit/s GFSK): frame coding (length byte, CRC-16 CCITT seed 0x1D0F inverted, PN9 whitening seed 0x1FF),
//! the modulator of the test signal and a receiver: two mix / low-pass / decimate stages to about 250 ksps, FM discriminator,
//! a one-bit moving average, a normalised correlation against the last preamble byte and the sync word C1 94 C1 (both the
//! SX126x 0x55 and the SX1276 0xAA preamble, either sign), carrier and deviation from the preamble, then slicing with a Gardner
//! loop. Sources: RP002-1.0.2 4.2, Semtech LoRaMac-node, the SX1276 and SX1261 datasheets (listed in the C++ header).
//! Port of core/src/lorawan/lorawan_fsk.cpp; synthetic tests only.

use crate::dsp::{Discriminator, GroupDecimator};
use onair_core::Complex32;
use std::f64::consts::PI;

pub const BIT_RATE: f64 = 50_000.0;
pub const DEVIATION_HZ: f64 = 25_000.0;
pub const PREAMBLE_BYTES: usize = 5;
pub const SYNC_WORD: u32 = 0xC194C1;
const CRC_POLY: u16 = 0x1021;
const CRC_SEED: u16 = 0x1D0F;
const WHITENING_SEED: u16 = 0x01FF;
pub const MAX_PHY_PAYLOAD: usize = 255;

pub fn crc16(p: &[u8]) -> u16 {
    let mut crc = CRC_SEED;
    for &b in p {
        let mut d = b;
        for _ in 0..8 {
            let x = ((crc & 0x8000) >> 8) as u8 ^ (d & 0x80) != 0;
            crc <<= 1;
            if x {
                crc ^= CRC_POLY;
            }
            d <<= 1;
        }
    }
    !crc
}

/// XORs with the PN9 sequence (x^9 + x^5 + 1); the same call de-whitens.
pub fn whiten(p: &mut [u8]) {
    let mut r = u32::from(WHITENING_SEED & 0x1FF);
    for v in p {
        let mut m = 0u8;
        for b in (0..8).rev() {
            m |= ((r & 1) as u8) << b;
            let fb = (r ^ (r >> 5)) & 1;
            r = (r >> 1) | (fb << 8);
        }
        *v ^= m;
    }
}

/// Length byte, PHY payload, CRC (high byte first), whitened. Empty if longer than 255.
pub fn encode(phy: &[u8]) -> Vec<u8> {
    if phy.len() > MAX_PHY_PAYLOAD {
        return Vec::new();
    }
    let mut v = vec![phy.len() as u8];
    v.extend_from_slice(phy);
    let c = crc16(&v);
    v.extend_from_slice(&c.to_be_bytes());
    whiten(&mut v);
    v
}

/// De-whitens, reads the length and checks the CRC: (payload, crc ok), None when too short.
pub fn decode(on_air: &[u8]) -> Option<(Vec<u8>, bool)> {
    if on_air.is_empty() {
        return None;
    }
    let mut b = on_air.to_vec();
    whiten(&mut b);
    let len = usize::from(b[0]);
    if b.len() < len + 3 {
        return None;
    }
    let ok = crc16(&b[..len + 1]) == u16::from_be_bytes([b[len + 1], b[len + 2]]);
    Some((b[1..1 + len].to_vec(), ok))
}

/// The whole frame as bits, MSB first: preamble bytes, sync word, `encode(phy)`.
pub fn frame_bits(phy: &[u8], preamble_byte: u8) -> Vec<u8> {
    let mut bytes = vec![preamble_byte; PREAMBLE_BYTES];
    bytes.extend_from_slice(&SYNC_WORD.to_be_bytes()[1..]);
    bytes.extend(encode(phy));
    bytes
        .iter()
        .flat_map(|v| (0..8).rev().map(move |b| (v >> b) & 1))
        .collect()
}

pub fn air_seconds(phy_len: usize) -> f64 {
    (8 * (PREAMBLE_BYTES + 3 + 1 + phy_len + 2)) as f64 / BIT_RATE
}

fn erf(x: f64) -> f64 {
    // Numerical Recipes erfc approximation (fractional error below 1.2e-7).
    let t = 1.0 / (1.0 + 0.5 * x.abs());
    let y = 1.0
        - t * (-x * x - 1.26551223
            + t * (1.00002368
                + t * (0.37409196
                    + t * (0.09678418
                        + t * (-0.18628806
                            + t * (0.27886807
                                + t * (-1.13520398
                                    + t * (1.48851587 + t * (-0.82215223 + t * 0.17087277)))))))))
            .exp();
    if x >= 0.0 { y } else { -y }
}

/// Frequency response of one bit through the Gaussian filter, x in bits from the bit's centre.
pub fn gauss_pulse(x: f64, bt: f64) -> f64 {
    if bt <= 0.0 {
        return if x.abs() < 0.5 { 1.0 } else { 0.0 };
    }
    let s = (2.0 * 2f64.ln()).sqrt() / (2.0 * PI * bt);
    0.5 * (erf((x + 0.5) / s) - erf((x - 0.5) / s))
}

/// (G)FSK modulator: bits at `bit_rate` with `dev_hz`, carrier at `freq_hz`, clock off by `ppm`; one bit of ramp before and after.
#[allow(clippy::too_many_arguments)]
pub fn modulate_fsk(
    bits: &[u8],
    bit_rate: f64,
    dev_hz: f64,
    rate: f64,
    freq_hz: f64,
    bt: f64,
    ppm: f64,
    start_frac: f64,
    amp: f32,
    phase0: f64,
) -> Vec<Complex32> {
    if bits.is_empty() || rate.is_nan() || rate <= 0.0 {
        return Vec::new();
    }
    let t = (1.0 + ppm * 1e-6) / bit_rate;
    let nb = bits.len() as f64;
    let n = (((nb + 2.0) * t) * rate - start_frac).ceil().max(0.0) as usize + 1;
    let mut out = Vec::with_capacity(n);
    let mut ph = phase0;
    let span: i64 = if bt > 0.0 { 3 } else { 1 };
    for j in 0..n {
        let tb = (j as f64 + start_frac) / rate / t - 1.0;
        let k0 = tb.floor() as i64;
        let mut f = 0.0;
        for k in k0 - span..=k0 + span {
            let kb = k.clamp(0, bits.len() as i64 - 1) as usize;
            f += (if bits[kb] != 0 { 1.0 } else { -1.0 }) * gauss_pulse(tb - (k as f64 + 0.5), bt);
        }
        let mut a = f64::from(amp);
        if tb < 0.0 {
            a *= 0.5 - 0.5 * (PI * (tb + 1.0).max(0.0)).cos();
        } else if tb > nb {
            a *= 0.5 - 0.5 * (PI * (nb + 1.0 - tb).max(0.0)).cos();
        }
        out.push(Complex32::new((a * ph.cos()) as f32, (a * ph.sin()) as f32));
        ph += 2.0 * PI * (freq_hz + dev_hz * f) / rate;
        ph %= 2.0 * PI;
    }
    out
}

// ---------------------------------------------------------------- receiver

const TPL_BITS: usize = 32;
const SYNC_THRESHOLD: f64 = 0.78;
const STRONG_SYNC: f64 = 0.9;
const KEEP_HZ: f64 = 90e3;
const MAX_PENDING: usize = 12;
const NOISE_BLOCK: usize = 512;
const NOISE_BLOCKS: usize = 64;

fn template_bits(pre: u8) -> [i32; TPL_BITS] {
    let w = u32::from(pre) << 24 | SYNC_WORD;
    let mut t = [0; TPL_BITS];
    for (k, v) in t.iter_mut().enumerate() {
        *v = if (w >> (TPL_BITS - 1 - k)) & 1 != 0 {
            1
        } else {
            -1
        };
    }
    t
}

#[derive(Clone, Default)]
struct Cand {
    p0: f64,
    dev: f64,
    thr: f64,
    cfo: f64,
    tau: f64,
    y_prev: f64,
    score: f64,
    need: usize,
    done: usize,
    bits: Vec<u8>,
    pw_sum: f64,
    pw_n: usize,
}

/// A received FSK frame (good CRC only).
#[derive(Clone, Debug, Default)]
pub struct RxFrame {
    pub sec: f64,
    pub chan: usize,
    pub cfo_hz: f64,
    pub dev_hz: f64,
    pub inverted: bool,
    pub level_db: f32,
    pub snr_db: f32,
    pub sync_score: f32,
    pub payload: Vec<u8>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub syncs: u64,
    pub frames: u64,
    pub crc_bad: u64,
    pub on: bool,
}

struct Chan {
    d1: Option<GroupDecimator>,
    d2: GroupDecimator,
    r2: f64,
    sps: f64,
    w: usize,
    off: [i64; TPL_BITS],
    raw: [[i32; TPL_BITS]; 2],
    tpl: [[f64; TPL_BITS]; 2],
    norm: [f64; 2],
    disc: Discriminator,
    fr: Vec<f32>,
    mf: Vec<f32>,
    pw: Vec<f32>,
    base: i64,
    ma_sum: f64,
    scan_at: i64,
    hold_until: i64,
    in_peak: bool,
    peak_until: i64,
    best_idx: i64,
    best_c: f64,
    best_tpl: usize,
    pend: Vec<Cand>,
    blk: f64,
    blk_n: usize,
    blocks: [f64; NOISE_BLOCKS],
    n_blocks: usize,
    blk_pos: usize,
    noise: f64,
    st: Stats,
}

impl Chan {
    fn end(&self) -> i64 {
        self.base + self.fr.len() as i64
    }
    fn at(v: &[f32], base: i64, i: i64) -> f32 {
        v[(i - base) as usize]
    }
    fn interp(&self, pos: f64) -> f64 {
        let i = pos.floor() as i64;
        let f = pos - i as f64;
        (1.0 - f) * f64::from(Self::at(&self.mf, self.base, i))
            + f * f64::from(Self::at(&self.mf, self.base, i + 1))
    }
    fn new(rate: f64, off_hz: f64) -> Option<Chan> {
        if !Receiver::fits(rate, off_hz) {
            return None;
        }
        let d1n = if rate >= 2e6 {
            (rate / 1e6).floor() as usize
        } else {
            1
        };
        let mut r1 = rate;
        let d1 = if d1n >= 2 {
            let d = GroupDecimator::new(rate, off_hz, 150e3, d1n, 20e3, 1201)?;
            r1 = d.out_rate();
            Some(d)
        } else {
            None
        };
        let d2n = ((r1 / 250e3 + 1e-9).floor() as usize).max(2);
        let d2 = GroupDecimator::new(
            r1,
            if d1.is_some() { 0.0 } else { off_hz },
            KEEP_HZ,
            d2n,
            20e3,
            1201,
        )?;
        let r2 = d2.out_rate();
        let sps = r2 / BIT_RATE;
        let mut off = [0i64; TPL_BITS];
        for (k, o) in off.iter_mut().enumerate() {
            *o = ((TPL_BITS - 1 - k) as f64 * sps).round() as i64;
        }
        let raw = [template_bits(0xAA), template_bits(0x55)];
        let mut tpl = [[0.0; TPL_BITS]; 2];
        let mut norm = [0.0; 2];
        for t in 0..2 {
            let mean = raw[t].iter().sum::<i32>() as f64 / TPL_BITS as f64;
            for k in 0..TPL_BITS {
                tpl[t][k] = raw[t][k] as f64 - mean;
                norm[t] += tpl[t][k] * tpl[t][k];
            }
        }
        Some(Chan {
            d1,
            d2,
            r2,
            sps,
            w: (sps.round() as usize).max(2),
            off,
            raw,
            tpl,
            norm,
            disc: Discriminator::default(),
            fr: Vec::new(),
            mf: Vec::new(),
            pw: Vec::new(),
            base: 0,
            ma_sum: 0.0,
            scan_at: 0,
            hold_until: 0,
            in_peak: false,
            peak_until: 0,
            best_idx: 0,
            best_c: 0.0,
            best_tpl: 0,
            pend: Vec::new(),
            blk: 0.0,
            blk_n: 0,
            blocks: [0.0; NOISE_BLOCKS],
            n_blocks: 0,
            blk_pos: 0,
            noise: 0.0,
            st: Stats {
                on: true,
                ..Stats::default()
            },
        })
    }

    fn corr(&self, i: i64, tpl: usize) -> f64 {
        let (mut sy, mut syy, mut d) = (0.0, 0.0, 0.0);
        for k in 0..TPL_BITS {
            let y = f64::from(Self::at(&self.mf, self.base, i - self.off[k]));
            sy += y;
            syy += y * y;
            d += self.tpl[tpl][k] * y;
        }
        let var = syy - sy * sy / TPL_BITS as f64;
        if var <= 1e-9 {
            return 0.0;
        }
        d / (self.norm[tpl] * var).sqrt()
    }

    fn push(&mut self, z: &[Complex32]) {
        for &v in z {
            let d = self.disc.next(v, self.r2);
            let p = v.norm_sqr();
            self.fr.push(d);
            self.pw.push(p);
            self.ma_sum += f64::from(d);
            let idx = self.end() - 1;
            if idx - self.w as i64 >= self.base {
                self.ma_sum -= f64::from(Self::at(&self.fr, self.base, idx - self.w as i64));
            }
            if idx & 4095 == 0 && idx - self.w as i64 + 1 >= self.base {
                self.ma_sum = (idx - self.w as i64 + 1..=idx)
                    .map(|j| f64::from(Self::at(&self.fr, self.base, j)))
                    .sum();
            }
            self.mf.push((self.ma_sum / self.w as f64) as f32);
            self.blk += f64::from(p);
            self.blk_n += 1;
            if self.blk_n == NOISE_BLOCK {
                self.blocks[self.blk_pos] = self.blk / NOISE_BLOCK as f64;
                self.blk_pos = (self.blk_pos + 1) % NOISE_BLOCKS;
                self.n_blocks = (self.n_blocks + 1).min(NOISE_BLOCKS);
                self.noise = self.blocks[..self.n_blocks]
                    .iter()
                    .copied()
                    .fold(f64::INFINITY, f64::min);
                self.blk = 0.0;
                self.blk_n = 0;
            }
        }
    }

    fn start_cand(&mut self) {
        let i = self.best_idx;
        let tpl = self.best_tpl;
        if i - 1 - self.off[0] < self.base || i + 1 >= self.end() {
            return;
        }
        let (c0, cm, cp) = (
            self.corr(i, tpl),
            self.corr(i - 1, tpl),
            self.corr(i + 1, tpl),
        );
        let sg = if c0 < 0.0 { -1.0 } else { 1.0 };
        let den = sg * (cm - 2.0 * c0 + cp);
        let delta = if den < -1e-12 {
            (0.5 * sg * (cm - cp) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let mut k = Cand {
            p0: i as f64 + delta,
            score: c0.abs(),
            need: 8,
            ..Cand::default()
        };
        let (b0, e0) = (self.base as f64, self.end() as f64);
        let mut sp = 0.0;
        for b in 0..16 {
            let pos = k.p0 - (24 + 15 - b) as f64 * self.sps;
            if pos < b0 || pos + 1.0 >= e0 {
                return;
            }
            sp += self.interp(pos);
        }
        k.cfo = sp / 16.0;
        let (mut stt, mut sty) = (0.0, 0.0);
        for b in 0..TPL_BITS {
            let pos = k.p0 - (TPL_BITS - 1 - b) as f64 * self.sps;
            if pos < b0 || pos + 1.0 >= e0 {
                return;
            }
            let t = self.raw[tpl][b] as f64;
            stt += t * t;
            sty += t * (self.interp(pos) - k.cfo);
        }
        k.dev = sty / stt;
        k.thr = k.cfo;
        if k.dev.abs() < 8e3 || k.dev.abs() > 50e3 || k.cfo.abs() > 70e3 {
            return;
        }
        let s0 = (k.p0 - (8.0 * (PREAMBLE_BYTES + 3) as f64) * self.sps).floor() as i64;
        for j in s0.max(self.base)..=i {
            k.pw_sum += f64::from(Self::at(&self.pw, self.base, j));
            k.pw_n += 1;
        }
        if self.pend.len() >= MAX_PENDING {
            return;
        }
        if k.score >= STRONG_SYNC {
            self.st.syncs += 1;
        }
        self.pend.push(k);
    }

    fn scan(&mut self) {
        let first = self.base + self.off[0] + 1;
        self.scan_at = self.scan_at.max(first);
        let e = self.end() - 1;
        let mut i = self.scan_at;
        while i < e {
            if self.in_peak && i > self.peak_until {
                self.in_peak = false;
                self.start_cand();
                self.hold_until = self.best_idx + (8.0 * self.sps) as i64;
            }
            if i < self.hold_until && !self.in_peak {
                i += 1;
                continue;
            }
            for tpl in 0..2 {
                let v = self.corr(i, tpl);
                if v.abs() < SYNC_THRESHOLD {
                    continue;
                }
                if !self.in_peak {
                    self.in_peak = true;
                    self.peak_until = i + self.sps.ceil() as i64;
                    self.best_c = 0.0;
                }
                if v.abs() > self.best_c {
                    self.best_c = v.abs();
                    self.best_idx = i;
                    self.best_tpl = tpl;
                }
            }
            i += 1;
        }
        self.scan_at = self.scan_at.max(e);
    }

    /// Slices the bits of candidate `ki` the stream holds; Some(frame or not) when it is finished.
    fn advance(&mut self, ki: usize, chan: usize, out: &mut Vec<RxFrame>) -> bool {
        let mut k = std::mem::take(&mut self.pend[ki]);
        let sgn = if k.dev < 0.0 { -1.0 } else { 1.0 };
        let adev = k.dev.abs();
        while k.done < k.need {
            let pos = k.p0 + (k.done + 1) as f64 * self.sps + k.tau;
            if pos + 2.0 >= self.end() as f64 || pos - 0.5 * self.sps < self.base as f64 {
                if pos - 0.5 * self.sps < self.base as f64 {
                    return true;
                }
                self.pend[ki] = k;
                return false;
            }
            let y = self.interp(pos);
            let bit = (y - k.thr) * sgn > 0.0;
            let ym = self.interp(pos - 0.5 * self.sps) - k.thr;
            if k.done > 0 && (((k.y_prev - k.thr) * sgn > 0.0) != bit) {
                let e = ym * ((k.y_prev - k.thr) - (y - k.thr)) / (adev * adev);
                k.tau += (0.25 * e * self.sps).clamp(-0.15, 0.15);
            }
            k.thr += 0.01 * (y - (k.thr + k.dev * if bit { 1.0 } else { -1.0 }));
            k.y_prev = y;
            k.pw_sum += f64::from(Self::at(&self.pw, self.base, pos.floor() as i64));
            k.pw_n += 1;
            k.bits.push(u8::from(bit));
            k.done += 1;
            if k.done == 8 {
                let mut len = [k.bits.iter().fold(0u8, |a, &b| a << 1 | b)];
                whiten(&mut len);
                if len[0] == 0 {
                    return true;
                }
                k.need = 8 * (1 + usize::from(len[0]) + 2);
            }
        }
        let mut bytes = vec![0u8; k.need / 8];
        for (b, &v) in k.bits.iter().enumerate() {
            bytes[b / 8] = bytes[b / 8] << 1 | v;
        }
        let Some((payload, ok)) = decode(&bytes) else {
            return true;
        };
        if !ok {
            if k.score >= STRONG_SYNC {
                self.st.crc_bad += 1;
            }
            return true;
        }
        self.st.frames += 1;
        let start = k.p0 - (8.0 * (PREAMBLE_BYTES + 3) as f64) * self.sps - self.w as f64 * 0.5;
        let p = if k.pw_n > 0 {
            k.pw_sum / k.pw_n as f64
        } else {
            0.0
        };
        let n100 = self.noise * 100e3 / self.r2;
        out.push(RxFrame {
            sec: start / self.r2,
            chan,
            cfo_hz: k.cfo,
            dev_hz: adev,
            inverted: k.dev < 0.0,
            level_db: (10.0 * (p + 1e-20).log10()) as f32,
            snr_db: if n100 > 1e-20 {
                (10.0 * ((p - self.noise) / n100).max(1e-3).log10()).min(60.0) as f32
            } else {
                60.0
            },
            sync_score: k.score as f32,
            payload,
        });
        let end_pos = k.p0 + k.need as f64 * self.sps;
        let p0 = k.p0;
        // other candidates inside this frame were its own bits: mark them finished
        for (j, o) in self.pend.iter_mut().enumerate() {
            if j != ki && o.p0 > p0 && o.p0 < end_pos {
                o.need = 0;
                o.done = 0;
                o.bits.clear();
                o.p0 = f64::NAN;
            }
        }
        true
    }

    fn trim(&mut self) {
        let mut keep = self.scan_at
            - (8.0 * (PREAMBLE_BYTES + 4) as f64 * self.sps).ceil() as i64
            - self.w as i64
            - 8;
        if self.in_peak {
            keep = keep.min(self.best_idx - self.off[0] - 8);
        }
        for k in &self.pend {
            keep =
                keep.min((k.p0 + k.done as f64 * self.sps + k.tau - self.sps).floor() as i64 - 4);
        }
        if keep - self.base < 1 << 16 {
            return;
        }
        let drop = (keep - self.base) as usize;
        self.fr.drain(..drop);
        self.mf.drain(..drop);
        self.pw.drain(..drop);
        self.base = keep;
    }
}

/// The FSK receiver over one or more channels of a capture.
#[derive(Default)]
pub struct Receiver {
    rate: f64,
    n_in: i64,
    ch: Vec<Option<Chan>>,
    stats: Vec<Stats>,
}

impl Receiver {
    pub fn fits(rate: f64, off_hz: f64) -> bool {
        rate >= 500e3 && off_hz.abs() + 100e3 <= 0.45 * rate
    }
    pub fn new(rate: f64, offsets: &[f64]) -> Self {
        let ch: Vec<Option<Chan>> = offsets.iter().map(|&o| Chan::new(rate, o)).collect();
        let stats = ch
            .iter()
            .map(|c| Stats {
                on: c.is_some(),
                ..Stats::default()
            })
            .collect();
        Receiver {
            rate,
            n_in: 0,
            ch,
            stats,
        }
    }
    pub fn any_on(&self) -> bool {
        self.ch.iter().any(|c| c.is_some())
    }
    pub fn stats(&self) -> &[Stats] {
        &self.stats
    }
    pub fn time_sec(&self) -> f64 {
        if self.rate > 0.0 {
            self.n_in as f64 / self.rate
        } else {
            0.0
        }
    }
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<RxFrame>) {
        self.n_in += x.len() as i64;
        for (ci, slot) in self.ch.iter_mut().enumerate() {
            let Some(c) = slot else { continue };
            let z: Vec<Complex32> = match &mut c.d1 {
                Some(d1) => {
                    let a = d1.process(x).to_vec();
                    c.d2.process(&a).to_vec()
                }
                None => c.d2.process(x).to_vec(),
            };
            c.push(&z);
            c.scan();
            let mut k = 0;
            while k < c.pend.len() {
                if c.pend[k].p0.is_nan() || c.advance(k, ci, out) {
                    c.pend.remove(k);
                } else {
                    k += 1;
                }
            }
            c.pend.retain(|k| !k.p0.is_nan());
            c.trim();
            self.stats[ci] = c.st;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coding_roundtrip() {
        let phy: Vec<u8> = (0..30u8).collect();
        let e = encode(&phy);
        let (p, ok) = decode(&e).unwrap();
        assert!(ok);
        assert_eq!(p, phy);
        let mut bad = e.clone();
        bad[5] ^= 1;
        assert!(!decode(&bad).unwrap().1);
        assert!(decode(&[]).is_none());
        assert!((gauss_pulse(0.0, 1.0) - 0.98).abs() < 0.03);
    }
}

#[cfg(test)]
mod rx_tests {
    use super::*;
    #[test]
    fn fsk_alone() {
        let rate = 4e6;
        let phy: Vec<u8> = (0..20u8).collect();
        let bits = frame_bits(&phy, 0x55);
        let mut x = vec![Complex32::default(); 20000];
        x.extend(modulate_fsk(
            &bits,
            BIT_RATE,
            DEVIATION_HZ,
            rate,
            500e3,
            1.0,
            0.0,
            0.0,
            0.3,
            0.0,
        ));
        x.extend(vec![Complex32::default(); 20000]);
        let mut rx = Receiver::new(rate, &[500e3]);
        let mut out = Vec::new();
        for c in x.chunks(4096) {
            rx.feed(c, &mut out);
        }
        assert_eq!(out.len(), 1);
    }
}
