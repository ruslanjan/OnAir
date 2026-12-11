// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode A / C reply detector and a small Mode S detector, both on the power of the samples (2 Msps or more).
//!
//! Like the C++ detector the power is integrated over fractional windows of a running sum, so any rate from 2 Msps up works. A Mode A / C
//! candidate is a pair of pulses 20.3 us apart; its timing is refined in 0.05 us steps, then the positions are measured against the weaker
//! framing pulse and the reply must be clean where it should be (X, the gaps, before F1 and after F2). Mode S messages (DF 0, 4, 5, 11, 16,
//! 17, 18, 20, 21 with a good parity) are found first and mask the Mode A / C search, and give the addresses, squawks and altitudes that the
//! receiver matches codes against.
//!
//! Unlike the C++ detector every decision depends only on the sample position: the noise level used at a position is the one of the 512
//! sample blocks before it, and both searches run a fixed distance behind the newest sample. So the block size of the input never changes
//! what is found.

use super::proto::{SLOT_F2, SLOT_SPI, SLOT_US, set_slot};
use rusty_air_sdr_core::Complex32;
use std::collections::{HashSet, VecDeque};

/// How far behind the newest sample the Mode A / C search runs, us.
const LAG_US: f64 = 230.0;
/// And the Mode S search.
const MS_LAG_US: f64 = 130.0;
const BLOCK: usize = 512;
const KEEP_BLOCKS: usize = 24;

#[derive(Clone, Debug)]
pub struct Reply {
    /// Start of F1, samples from the start.
    pub pos: f64,
    pub bits: u16,
    pub spi: bool,
    pub level_db: f32,
    pub snr_db: f32,
}

#[derive(Clone, Debug)]
pub struct ModeS {
    pub pos: f64,
    pub bytes: [u8; 14],
    pub nbits: i32,
    /// The aircraft address (from AA or from the parity).
    pub icao: u32,
    pub level_db: f32,
}

pub struct Detector {
    spus: f64,
    /// Global index of `pw[0]`.
    base: i64,
    pw: Vec<f32>,
    /// `cum[i]` = sum of `pw[..i]`.
    cum: Vec<f64>,
    dc: (f32, f32),
    dc_init: bool,
    block_sum: f64,
    block_count: usize,
    blocks: [f32; KEEP_BLOCKS],
    block_n: usize,
    block_pos: usize,
    /// (global sample where it becomes valid, noise power).
    n0_hist: VecDeque<(i64, f32)>,
    pub ac_pos: f64,
    pub ms_pos: f64,
    /// Mode S messages on the air (samples), oldest first.
    masks: VecDeque<(f64, f64)>,
    /// Addresses heard in DF11 / 17 / 18 (for the address / parity formats).
    known: HashSet<u32>,
    known_order: VecDeque<u32>,
    /// Pulse window over the noise power.
    pub k_pulse: f64,
    pub candidates: u64,
    pub accepted: u64,
    pub rejected: u64,
    pub masked: u64,
    pub mode_s: u64,
}

impl Detector {
    pub fn new(rate: f64) -> Detector {
        Detector {
            spus: rate * 1e-6,
            base: 0,
            pw: Vec::new(),
            cum: vec![0.0],
            dc: (0.0, 0.0),
            dc_init: false,
            block_sum: 0.0,
            block_count: 0,
            blocks: [0.0; KEEP_BLOCKS],
            block_n: 0,
            block_pos: 0,
            n0_hist: VecDeque::new(),
            ac_pos: 0.0,
            ms_pos: 0.0,
            masks: VecDeque::new(),
            known: HashSet::new(),
            known_order: VecDeque::new(),
            k_pulse: 10.0,
            candidates: 0,
            accepted: 0,
            rejected: 0,
            masked: 0,
            mode_s: 0,
        }
    }

    /// Samples in so far.
    pub fn end(&self) -> i64 {
        self.base + self.pw.len() as i64
    }

    pub fn noise_db(&self) -> f32 {
        self.n0_hist
            .back()
            .map(|&(_, n)| 10.0 * n.log10())
            .unwrap_or(-120.0)
    }

    /// Feeds samples and runs both searches; Mode S messages and replies come out in time order of their kind.
    pub fn feed(&mut self, x: &[Complex32], ms_out: &mut Vec<ModeS>, ac_out: &mut Vec<Reply>) {
        for c in x {
            let (mut re, mut im) = (c.re, c.im);
            if !re.is_finite() || !im.is_finite() {
                re = 0.0;
                im = 0.0;
            }
            re = re.clamp(-1e3, 1e3);
            im = im.clamp(-1e3, 1e3);
            if !self.dc_init {
                self.dc = (re, im);
                self.dc_init = true;
            }
            self.dc.0 += (re - self.dc.0) * (1.0 / 4096.0);
            self.dc.1 += (im - self.dc.1) * (1.0 / 4096.0);
            let (a, b) = (re - self.dc.0, im - self.dc.1);
            let p = a * a + b * b;
            self.pw.push(p);
            let last = *self.cum.last().unwrap_or(&0.0);
            self.cum.push(last + p as f64);
            self.update_noise(p);
        }
        self.scan_mode_s(ms_out);
        self.scan_ac(ac_out);
        self.compact();
    }

    fn update_noise(&mut self, p: f32) {
        self.block_sum += p as f64;
        self.block_count += 1;
        if self.block_count < BLOCK {
            return;
        }
        self.blocks[self.block_pos] = (self.block_sum / self.block_count as f64) as f32;
        self.block_pos = (self.block_pos + 1) % KEEP_BLOCKS;
        self.block_n = (self.block_n + 1).min(KEEP_BLOCKS);
        self.block_sum = 0.0;
        self.block_count = 0;
        if self.block_n < 8 {
            return;
        }
        // the lower quartile: Mode S traffic and replies lift the others
        let mut v = self.blocks[..self.block_n].to_vec();
        v.sort_by(|a, b| a.total_cmp(b));
        let n0 = v[self.block_n / 4].max(1e-12);
        self.n0_hist.push_back((self.end(), n0));
    }

    /// The noise of the blocks that ended at or before `pos`.
    fn n0_at(&self, pos: f64) -> Option<f64> {
        let i = self.n0_hist.partition_point(|&(at, _)| at as f64 <= pos);
        (i > 0).then(|| self.n0_hist[i - 1].1 as f64)
    }

    fn compact(&mut self) {
        let keep_from = self.ac_pos.min(self.ms_pos) - 40.0 * self.spus - 4.0;
        let drop = keep_from.floor() as i64 - self.base;
        if drop < 65536 || drop as usize >= self.pw.len() {
            return;
        }
        let drop = drop as usize;
        let c0 = self.cum[drop];
        self.pw.drain(..drop);
        self.cum.drain(..drop);
        for c in self.cum.iter_mut() {
            *c -= c0;
        }
        self.base += drop as i64;
        while self.n0_hist.len() > 1 && (self.n0_hist[1].0 as f64) <= keep_from {
            self.n0_hist.pop_front();
        }
        while self.masks.front().is_some_and(|m| m.1 < keep_from) {
            self.masks.pop_front();
        }
    }

    /// Mean power in [x, x + w) (global positions, samples).
    fn win(&self, x: f64, w: f64) -> f64 {
        let c = |pos: f64| {
            let l = pos - self.base as f64;
            if l <= 0.0 {
                return self.cum[0];
            }
            let i = l as usize;
            if i >= self.pw.len() {
                return *self.cum.last().unwrap_or(&0.0);
            }
            self.cum[i] + (l - i as f64) * self.pw[i] as f64
        };
        (c(x + w) - c(x)) / w
    }

    fn scan_ac(&mut self, out: &mut Vec<Reply>) {
        let sp = self.spus;
        let end_limit = self.end() as f64 - LAG_US * sp;
        let (w, step, d2) = (0.5 * sp, 0.125 * sp, 20.3 * sp);
        self.ac_pos = self.ac_pos.max(self.base as f64 + 2.0 * sp);
        while self.ac_pos < end_limit {
            let s = self.ac_pos;
            let Some(n0) = self.n0_at(s) else {
                self.ac_pos += step;
                continue;
            };
            let thr = self.k_pulse * n0;
            if self.win(s, w) < thr || self.win(s + d2, w) < thr {
                self.ac_pos += step;
                continue;
            }
            self.candidates += 1;
            // timing: the offset that makes the weaker of the two framing pulses strongest
            let (mut best, mut s_best) = (-1.0, s);
            for k in -8..=8 {
                let sx = s + k as f64 * 0.05 * sp;
                let sc = self.win(sx, w).min(self.win(sx + d2, w));
                if sc > best {
                    best = sc;
                    s_best = sx;
                }
            }
            match self.test_at(s_best, n0) {
                Some(r) => {
                    self.accepted += 1;
                    out.push(r);
                    self.ac_pos = s_best + 21.0 * sp;
                }
                None => self.ac_pos = s_best + 0.6 * sp,
            }
            // never step back
            self.ac_pos = self.ac_pos.max(s + step);
        }
    }

    fn test_at(&mut self, s0: f64, n0: f64) -> Option<Reply> {
        let sp = self.spus;
        let w = 0.5 * sp;
        let off = -0.025 * sp;
        let mut e = [0.0f64; 18];
        for k in 0..=SLOT_SPI {
            e[k] = self.win(s0 + off + k as f64 * SLOT_US * sp, w);
        }
        let l = e[0].min(e[SLOT_F2]);
        if l < self.k_pulse * n0 || e[0].max(e[SLOT_F2]) > 4.0 * l {
            self.rejected += 1;
            return None;
        }
        let on = 0.4 * l;
        if e[7] > on
            || e[15] > on * 0.8
            || e[16] > on * 0.8
            || self.win(s0 + off - SLOT_US * sp, w) > on
        {
            self.rejected += 1;
            return None;
        }
        // little energy between the pulses
        let (mut gmax, mut gsum) = (0.0f64, 0.0);
        for k in 0..14 {
            let g = self.win(s0 + (k as f64 * SLOT_US + 0.62) * sp, 0.7 * sp);
            gmax = gmax.max(g);
            gsum += g;
        }
        if gmax > 0.45 * l || gsum / 14.0 > 0.18 * l {
            self.rejected += 1;
            return None;
        }
        let (a, b) = (s0 - 1.5 * sp, s0 + (super::proto::REPLY_US + 1.0) * sp);
        if self.masks.iter().any(|m| m.0 < b && m.1 > a) {
            self.masked += 1;
            return None;
        }
        let mut bits = 0u16;
        let (mut psum, mut pn) = (e[0] + e[SLOT_F2], 2.0);
        for s in 1..=13 {
            if e[s] > on {
                bits = set_slot(bits, s, true);
                psum += e[s];
                pn += 1.0;
            }
        }
        let lvl = psum / pn;
        Some(Reply {
            pos: s0,
            bits,
            spi: e[SLOT_SPI] > on,
            level_db: (10.0 * lvl.max(1e-12).log10()) as f32,
            snr_db: (10.0 * (lvl / n0).max(1e-6).log10()) as f32,
        })
    }

    fn scan_mode_s(&mut self, out: &mut Vec<ModeS>) {
        let sp = self.spus;
        let end_limit = self.end() as f64 - MS_LAG_US * sp;
        let (w, step) = (0.5 * sp, 0.125 * sp);
        self.ms_pos = self.ms_pos.max(self.base as f64 + 2.0 * sp);
        while self.ms_pos < end_limit {
            let s = self.ms_pos;
            let Some(n0) = self.n0_at(s) else {
                self.ms_pos += step;
                continue;
            };
            let thr = self.k_pulse * n0;
            if self.win(s, w) < thr || self.win(s + 3.5 * sp, w) < thr {
                self.ms_pos += step;
                continue;
            }
            let pre = |d: &Detector, x: f64| {
                let p = [
                    d.win(x, w),
                    d.win(x + sp, w),
                    d.win(x + 3.5 * sp, w),
                    d.win(x + 4.5 * sp, w),
                ];
                p.iter().copied().fold(f64::MAX, f64::min)
            };
            let (mut best, mut s_best) = (-1.0, s);
            for k in -4..=4 {
                let sx = s + k as f64 * 0.05 * sp;
                let v = pre(self, sx);
                if v > best {
                    best = v;
                    s_best = sx;
                }
            }
            match self.mode_s_at(s_best, best, thr) {
                Some(m) => {
                    let len = (8 + m.nbits) as f64 * sp;
                    self.masks.push_back((s_best - sp, s_best + len + sp));
                    if self.masks.len() > 4096 {
                        self.masks.pop_front();
                    }
                    self.mode_s += 1;
                    out.push(m);
                    self.ms_pos = s_best + len;
                }
                None => self.ms_pos += step,
            }
            self.ms_pos = self.ms_pos.max(s + step);
        }
    }

    fn mode_s_at(&mut self, s: f64, l: f64, thr: f64) -> Option<ModeS> {
        let sp = self.spus;
        if l < thr {
            return None;
        }
        // quiet between the preamble pulses
        if self.win(s + 1.75 * sp, 1.5 * sp) > 0.35 * l
            || self.win(s + 5.25 * sp, 2.5 * sp) > 0.35 * l
        {
            return None;
        }
        let w = 0.45 * sp;
        let mut b = [0u8; 14];
        let mut sum = 0.0;
        for i in 0..112 {
            let x = s + (8.0 + i as f64) * sp + 0.025 * sp;
            let (a, c) = (self.win(x, w), self.win(x + 0.5 * sp, w));
            if a > c {
                b[i / 8] |= 0x80 >> (i % 8);
            }
            sum += a.max(c);
            if i == 55
                && (b[0] >> 3) as i32 != 17
                && rusty_air_sdr_adsb::crc::df_length((b[0] >> 3) as i32) == 56
            {
                break;
            }
        }
        let df = (b[0] >> 3) as i32;
        let nbits = rusty_air_sdr_adsb::crc::df_length(df);
        if nbits == 0 || df >= 24 || df == 19 {
            return None;
        }
        let rem = rusty_air_sdr_adsb::crc::crc24(&b, nbits);
        let icao = match df {
            11 if rem < 128 => rusty_air_sdr_adsb::bits::get(&b, 9, 24),
            17 | 18 if rem == 0 => rusty_air_sdr_adsb::bits::get(&b, 9, 24),
            0 | 4 | 5 | 16 | 20 | 21 if self.known.contains(&rem) => rem,
            _ => return None,
        };
        if matches!(df, 11 | 17 | 18) && self.known.insert(icao) {
            self.known_order.push_back(icao);
            if self.known_order.len() > 2000
                && let Some(old) = self.known_order.pop_front()
            {
                self.known.remove(&old);
            }
        }
        let lvl = sum / nbits as f64;
        Some(ModeS {
            pos: s,
            bytes: b,
            nbits,
            icao,
            level_db: (10.0 * lvl.max(1e-12).log10()) as f32,
        })
    }
}
