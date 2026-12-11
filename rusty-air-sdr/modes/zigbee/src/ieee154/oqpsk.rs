// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The 2.4 GHz O-QPSK PHY of IEEE 802.15.4 (2 Mchip/s, half-sine pulses, 16 32-chip sequences, 250 kbit/s): the demodulator at
//! 8 Msps (4 samples per chip) and the chip waveform of the test signal. Port of the demodulator of core/src/zigbee/zigbee_rx.cpp
//! and of core/src/zigbee/zigbee_gen.cpp.
//!
//! The phase change over every chip window is taken (+-pi/2 plus the carrier offset). Each of the four sample phases slices the
//! chips against a running mean and looks for the preamble symbol (3 symbols in a row, a few chip errors allowed); the frame
//! decoder then estimates the carrier offset from the preamble, correlates every symbol with the 16 sequences (soft, with symbol by
//! symbol timing tracking), finds the SFD, reads the length and the PSDU, and keeps the frame when the FCS passes (with a second
//! try over the 4 least sure symbols).

use super::mac::{CHIP_TABLE, fcs_ok};
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::LazyLock;

pub const CHIP_RATE: f64 = 2e6;
pub const DEMOD_RATE: f64 = 8e6;
const SPS: i64 = 4;
const SYM: i64 = 32 * SPS;
const MEAN: usize = 128;
const MAX_SYMS: usize = 12 + 2 + 2 + 2 * 127;
const NEED: i64 = MAX_SYMS as i64 * SYM + 64;
const HIST: i64 = 4 * SYM + 64;
const ERR: u32 = 7;

struct Tables {
    d: [[f32; 32]; 16],
    r0: u32,
}

/// The sign of the frequency during chip n of a symbol: c'_n c'_{n-1} (-1)^(n+1).
static TABLES: LazyLock<Tables> = LazyLock::new(|| {
    let mut d = [[0f32; 32]; 16];
    for (s, row) in d.iter_mut().enumerate() {
        let t = CHIP_TABLE[s];
        for (n, v) in row.iter_mut().enumerate() {
            let cn = if t >> (31 - n) & 1 != 0 { 1 } else { -1 };
            let cp = if t >> (31 - (n + 31) % 32) & 1 != 0 {
                1
            } else {
                -1
            };
            *v = (cn * cp * if n % 2 == 0 { -1 } else { 1 }) as f32;
        }
    }
    let mut r0 = 0u32;
    for n in 0..32 {
        if d[0][n] > 0.0 {
            r0 |= 1 << (31 - n);
        }
    }
    Tables { d, r0 }
});

/// A frame whose FCS passed.
#[derive(Clone, Debug)]
pub struct PhyFrame {
    /// The PSDU with its FCS.
    pub psdu: Vec<u8>,
    pub rssi_db: f32,
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// The start of the frame in demodulator samples.
    pub start: i64,
    /// True when the soft second try fixed the FCS.
    pub soft_fixed: bool,
}

/// Counters of the demodulator.
#[derive(Clone, Copy, Debug, Default)]
pub struct PhyStats {
    pub preambles: u64,
    pub fcs_bad: u64,
}

pub struct OqpskDemod {
    yring: [Complex32; 4],
    mean_buf: [f32; MEAN],
    mean_pos: usize,
    mean_sum: f64,
    reg: [u32; 4],
    hlo: [u64; 4],
    hhi: [u64; 4],
    skip_trig: [i64; 4],
    vb: Vec<f32>,
    pb: Vec<f32>,
    base: i64,
    g: i64,
    cands: VecDeque<i64>,
    decoded_until: i64,
    z_avg: f32,
    pub soft: bool,
    pub stats: PhyStats,
}

impl Default for OqpskDemod {
    fn default() -> Self {
        Self::new()
    }
}

impl OqpskDemod {
    pub fn new() -> Self {
        OqpskDemod {
            yring: [Complex32::new(0.0, 0.0); 4],
            mean_buf: [0.0; MEAN],
            mean_pos: 0,
            mean_sum: 0.0,
            reg: [0; 4],
            hlo: [0; 4],
            hhi: [0; 4],
            skip_trig: [0; 4],
            vb: Vec::new(),
            pb: Vec::new(),
            base: 0,
            g: -1,
            cands: VecDeque::new(),
            decoded_until: 0,
            z_avg: 0.0,
            soft: true,
            stats: PhyStats::default(),
        }
    }

    pub fn reset(&mut self) {
        let soft = self.soft;
        let stats = self.stats;
        *self = Self::new();
        self.soft = soft;
        self.stats = stats;
    }

    /// One sample at 8 Msps.
    #[inline]
    pub fn push(&mut self, y: Complex32) {
        let t = &*TABLES;
        self.g += 1;
        let ph = (self.g & (SPS - 1)) as usize;
        let z = y * self.yring[ph].conj();
        self.yring[ph] = y;
        let v = z.im.atan2(z.re);
        self.z_avg += (z.norm() - self.z_avg) * (1.0 / 256.0);
        self.vb
            .push((std::f32::consts::FRAC_PI_2 * z.im / self.z_avg.max(1e-9)).clamp(-2.5, 2.5));
        self.pb.push(y.norm_sqr());
        self.mean_sum += (v - self.mean_buf[self.mean_pos]) as f64;
        self.mean_buf[self.mean_pos] = v;
        self.mean_pos = (self.mean_pos + 1) % MEAN;
        let bit = u32::from(v > (self.mean_sum / MEAN as f64) as f32);
        self.reg[ph] = (self.reg[ph] << 1) | bit;
        let m = (self.reg[ph] ^ t.r0).count_ones() <= ERR;
        self.hhi[ph] = (self.hhi[ph] << 1) | (self.hlo[ph] >> 63);
        self.hlo[ph] = (self.hlo[ph] << 1) | u64::from(m);
        if m && (self.hlo[ph] >> 32 & 1) != 0
            && (self.hhi[ph] & 1) != 0
            && self.g >= self.skip_trig[ph]
        {
            if self.cands.len() < 4096 {
                self.cands.push_back(self.g);
            }
            self.skip_trig[ph] = self.g + 2 * SYM;
            self.stats.preambles += 1;
        }
    }

    #[inline]
    fn at(&self, k: i64) -> f32 {
        let i = k - self.base;
        if i >= 0 && (i as usize) < self.vb.len() {
            self.vb[i as usize]
        } else {
            0.0
        }
    }

    /// Decode the candidates whose frame time has passed; good frames go to `out`.
    pub fn process(&mut self, out: &mut Vec<PhyFrame>) {
        let end = self.base + self.vb.len() as i64;
        while let Some(&c) = self.cands.front() {
            if c + NEED >= end {
                break;
            }
            self.cands.pop_front();
            if c < self.decoded_until {
                continue;
            }
            if let Some(f) = self.decode(c) {
                out.push(f);
            }
        }
        let keep_from = self.cands.front().copied().unwrap_or(end) - HIST;
        if keep_from - self.base > 65536 {
            let drop = (keep_from - self.base) as usize;
            self.vb.drain(..drop);
            self.pb.drain(..drop);
            self.base += drop as i64;
        }
    }

    /// Correlation of chips 1..31 of the symbol starting after sample `b` with every sequence: (best, score, second, second score, residual).
    fn symbol(&self, b: i64, w0: f64) -> (usize, f64, usize, f64, f64) {
        let t = &*TABLES;
        let mut vv = [0f32; 32];
        for n in 1..32 {
            vv[n] = self.at(b + SPS * (n as i64 + 1)) - w0 as f32;
        }
        let (mut bs, mut bs2, mut bsc, mut bsc2) = (0usize, 0usize, -1e30f64, -1e30f64);
        for s in 0..16 {
            let mut sc = 0f32;
            for n in 1..32 {
                sc += t.d[s][n] * vv[n];
            }
            let sc = sc as f64;
            if sc > bsc {
                bsc2 = bsc;
                bs2 = bs;
                bsc = sc;
                bs = s;
            } else if sc > bsc2 {
                bsc2 = sc;
                bs2 = s;
            }
        }
        let mut e = 0f64;
        for n in 1..32 {
            let r = vv[n] as f64 - (PI / 2.0) * t.d[bs][n] as f64;
            e += r * r;
        }
        (bs, bsc, bs2, bsc2, e / 31.0)
    }

    fn decode(&mut self, cd: i64) -> Option<PhyFrame> {
        let t = &*TABLES;
        let mut b0 = cd;
        let (mut best_sc, mut w0) = (-1e30f64, 0f64);
        for s in -1..=1 {
            let b = cd + s;
            if b - 3 * SYM + SPS < self.base {
                continue;
            }
            let (mut sum, mut cnt) = (0f64, 0);
            for j in -3..=-1i64 {
                for n in 1..32 {
                    sum += self.at(b + j * SYM + SPS * (n as i64 + 1)) as f64
                        - (PI / 2.0) * t.d[0][n] as f64;
                    cnt += 1;
                }
            }
            let w = if cnt > 0 { sum / cnt as f64 } else { 0.0 };
            let mut sc = 0f64;
            for j in -3..=-1i64 {
                for n in 1..32 {
                    sc +=
                        t.d[0][n] as f64 * (self.at(b + j * SYM + SPS * (n as i64 + 1)) as f64 - w);
                }
            }
            if sc > best_sc {
                best_sc = sc;
                b0 = b;
                w0 = w;
            }
        }
        if best_sc < 0.35 * (PI / 2.0) * 93.0 {
            return None;
        }
        let mut b = b0;
        let (mut zeros, mut state) = (0, 0);
        let (mut len, mut nibbles, mut got) = (0usize, 0usize, false);
        let mut psdu: Vec<u8> = Vec::new();
        let mut alt: Vec<(usize, usize, f64)> = Vec::new();
        let (mut resid_sum, mut resid_n) = (0f64, 0);
        let mut phr_lo = 0usize;
        for _ in 0..MAX_SYMS {
            let r: [(usize, f64, usize, f64, f64); 3] = [
                self.symbol(b - 1, w0),
                self.symbol(b, w0),
                self.symbol(b + 1, w0),
            ];
            let mut pick = 1;
            if r[0].1 > r[1].1 * 1.04 && r[0].1 >= r[2].1 {
                pick = 0;
            } else if r[2].1 > r[1].1 * 1.04 {
                pick = 2;
            }
            let s = r[pick].0;
            b += pick as i64 - 1;
            let mut e = 0f64;
            for n in 1..32 {
                e += self.at(b + SPS * (n as i64 + 1)) as f64 - (PI / 2.0) * t.d[s][n] as f64;
            }
            w0 = 0.9 * w0 + 0.1 * (e / 31.0);
            resid_sum += r[pick].4;
            resid_n += 1;
            b += SYM;
            match state {
                0 => {
                    if s == 0 {
                        zeros += 1;
                        if zeros > 12 {
                            return None;
                        }
                        continue;
                    }
                    if s != 7 {
                        return None;
                    }
                    state = 1;
                }
                1 => {
                    if s != 0xA {
                        return None;
                    }
                    state = 2;
                }
                2 => {
                    phr_lo = s;
                    state = 3;
                }
                3 => {
                    len = phr_lo | (s & 7) << 4;
                    if len < 3 {
                        return None;
                    }
                    psdu = vec![0u8; len];
                    state = 4;
                }
                _ => {
                    let bi = nibbles >> 1;
                    if nibbles & 1 != 0 {
                        psdu[bi] |= (s << 4) as u8;
                    } else {
                        psdu[bi] = s as u8;
                    }
                    let margin = (r[pick].1 - r[pick].3) / r[pick].1.abs().max(1e-9);
                    alt.push((nibbles, r[pick].2, margin));
                    nibbles += 1;
                    if nibbles >= 2 * len {
                        got = true;
                        break;
                    }
                }
            }
        }
        if !got {
            return None;
        }
        self.decoded_until = b;
        let mut soft_fixed = false;
        if !fcs_ok(&psdu) {
            let mut fixed = false;
            if self.soft && !alt.is_empty() {
                let mut w = alt.clone();
                w.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal));
                let k = w.len().min(4);
                let mut kk = 0;
                while kk < k && w[kk].2 < 0.3 {
                    kk += 1;
                }
                for m in 1u32..(1u32 << kk) {
                    let mut q = psdu.clone();
                    for (j, a) in w.iter().enumerate().take(kk) {
                        if (m >> j) & 1 != 0 {
                            let bi = a.0 >> 1;
                            if a.0 & 1 != 0 {
                                q[bi] = (q[bi] & 0x0F) | ((a.1 as u8) << 4);
                            } else {
                                q[bi] = (q[bi] & 0xF0) | a.1 as u8;
                            }
                        }
                    }
                    if fcs_ok(&q) {
                        psdu = q;
                        fixed = true;
                        break;
                    }
                }
            }
            if !fixed {
                self.stats.fcs_bad += 1;
                return None;
            }
            soft_fixed = true;
        }
        let (mut pw, mut np) = (0f64, 0);
        for k in self.base.max(b0 - 3 * SYM)..b0 {
            pw += self.pb[(k - self.base) as usize] as f64;
            np += 1;
        }
        let rssi = (10.0 * (pw / np.max(1) as f64 + 1e-20).log10()) as f32;
        let resid = if resid_n > 0 {
            resid_sum / resid_n as f64
        } else {
            1.0
        };
        let snr = if resid > 0.0 {
            (10.0 * ((PI / 2.0) * (PI / 2.0) / resid).log10()).min(40.0)
        } else {
            40.0
        };
        Some(PhyFrame {
            psdu,
            rssi_db: rssi,
            snr_db: snr,
            cfo_hz: w0 * CHIP_RATE / (2.0 * PI),
            start: b0 - 3 * SYM,
            soft_fixed,
        })
    }
}

// ------------------------------------------------------------------ transmitter

/// The chips of a PPDU: preamble symbols of 0, SFD 0xA7, PHR, PSDU (low nibble first).
pub fn chips(psdu: &[u8], preamble_syms: usize) -> Vec<u8> {
    let len = psdu.len().min(127);
    let mut syms: Vec<u8> = vec![0; preamble_syms];
    syms.extend_from_slice(&[0x7, 0xA, (len & 15) as u8, (len >> 4 & 7) as u8]);
    for &b in &psdu[..len] {
        syms.push(b & 15);
        syms.push(b >> 4);
    }
    let mut c = Vec::with_capacity(syms.len() * 32);
    for s in syms {
        for k in 0..32 {
            c.push((CHIP_TABLE[s as usize] >> (31 - k) & 1) as u8);
        }
    }
    c
}

/// The O-QPSK baseband at fractional chip time u (chip n occupies [n, n + 2]: a half-sine, even chips on I, odd on Q).
pub fn oqpsk_at(chips: &[u8], u: f64) -> Complex32 {
    let n1 = u.floor() as i64;
    let (mut re, mut im) = (0f32, 0f32);
    for n in n1 - 1..=n1 {
        if n < 0 || n as usize >= chips.len() {
            continue;
        }
        let x = u - n as f64;
        if !(0.0..=2.0).contains(&x) {
            continue;
        }
        let a = (if chips[n as usize] != 0 { 1.0 } else { -1.0 }) * (PI * x / 2.0).sin() as f32;
        if n & 1 != 0 {
            im += a;
        } else {
            re += a;
        }
    }
    Complex32::new(re, im)
}
