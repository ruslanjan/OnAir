// SPDX-License-Identifier: GPL-3.0-or-later
//! AMSS, the AM signalling system (ETSI TS 102 386): the AM carrier is phase
//! modulated by +-20 degrees at 46.875 bit/s. Port of `core/src/amss/amss.cpp`.
//!
//! The decoder takes the complex baseband of an AM channel (carrier near
//! 0 Hz), tracks the carrier, recovers the bits, finds the 94-bit groups by
//! their offset words and checks each 47-bit block with its 11-bit check
//! word. Block 1 gives the service identifier. Block 2 carries the data
//! entity group in segments; its label entity gives the name of the station.

pub mod code;
#[cfg(test)]
mod tests;

use code::{OFFSET_BLOCK1, OFFSET_BLOCK2, block_correct, block_valid, parse_entity_group};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

/// Bit rate, bit/s (one bit = 256 samples at 12 kHz).
pub const BIT_RATE: f64 = 46.875;
const TB: f64 = 1.0 / BIT_RATE;
/// Carrier low-pass: keeps the data band (up to 2 / t_d) and no audio.
const LP_TAPS: usize = 127;
const LP_HZ: f64 = 150.0;
/// 3000 Hz / 46.875 bit/s.
const BIT_SAMPLES3: u64 = 64;
/// Template support in 3 kHz samples: -1 bit ..= +2 bits.
const TMPL_LO: i64 = -64;
const TMPL_HI: i64 = 128;
const MASK47: u64 = (1 << 47) - 1;

/// The shaping pulse of the transmitter (clause 7) as an impulse response:
/// H_T(f) = cos(pi f t_d / 4) for |f| <= 2 / t_d.
pub fn shaping_impulse(t: f64) -> f64 {
    let term = |a: f64| {
        if a.abs() < 1e-12 {
            2.0 / TB
        } else {
            (4.0 * PI * a / TB).sin() / (2.0 * PI * a)
        }
    };
    term(t + TB / 8.0) + term(t - TB / 8.0)
}

/// What the decoder knows about the station.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct AmssStatus {
    /// Block and group sync found.
    pub locked: bool,
    /// 24-bit service identifier (block 1).
    pub service_id: u32,
    /// 0 normal, 1 AMC 1, 2 AMC 2, 3 DAM 1, 4 DAM 2 (block 1).
    pub carrier_mode: u8,
    /// SDC language code (block 1).
    pub language: u8,
    /// Service label, empty until a data entity group passes its CRC.
    pub label: String,
    /// Data entity groups that passed their CRC.
    pub groups_ok: u64,
    /// Progress of the current data entity group.
    pub segments_got: u32,
    pub segments_of: u32,
}

/// Block and group sync of one bit polarity.
#[derive(Debug, Clone, Default)]
struct Sync {
    /// The last 64 bits, newest in bit 0.
    hist: u64,
    /// Bits seen.
    cnt: u64,
    locked: bool,
    /// `cnt` at a block 1 match that waits for its block 2.
    cand: Option<(u64, u64)>,
    /// `cnt` at which the next block 1 ends.
    next_b1: u64,
    fails: u32,
    /// Block 1 of the group in progress (None: not correctable).
    b1: Option<u64>,
}

/// AMSS decoder. The input rate must be a multiple of 12 kHz; with another
/// rate the decoder stays idle.
#[derive(Debug, Clone)]
pub struct AmssDecoder {
    ok: bool,
    /// Decimation to 12 kHz.
    d1: usize,
    acc: Complex32,
    acc_n: usize,
    lp: Vec<Complex32>,
    lp_taps: Vec<f32>,
    lp_pos: usize,
    /// Carrier loop: phase and frequency per sample at 12 kHz.
    th: f64,
    fr: f64,
    n12: u64,
    ph_acc: f32,
    ph_n: u32,
    /// The phase at 3 kHz, from the absolute index `p3_base`.
    phi3: Vec<f32>,
    p3_base: u64,
    next_m: u64,
    /// Bit phase (0 .. 63), chosen once per bit.
    timing: usize,
    tmpl: Vec<f32>,
    energy: [f64; BIT_SAMPLES3 as usize],
    /// Polarity +1 and -1.
    sync: [Sync; 2],
    /// The polarity that holds the lock.
    active: Option<usize>,
    g_version: Option<u8>,
    g_nseg: usize,
    seg_mask: u32,
    seg: [[u8; 4]; 16],
    st: AmssStatus,
}

impl AmssDecoder {
    pub fn new(rate: f64) -> Self {
        let ok = rate > 0.0 && rate % 12_000.0 == 0.0;
        let m = (LP_TAPS / 2) as f64;
        let fc = LP_HZ / 12_000.0;
        let mut taps: Vec<f64> = (0..LP_TAPS)
            .map(|k| {
                let x = k as f64 - m;
                let sinc = if x == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * PI * fc * x).sin() / (PI * x)
                };
                sinc * (0.54 - 0.46 * (2.0 * PI * k as f64 / (LP_TAPS - 1) as f64).cos())
            })
            .collect();
        let sum: f64 = taps.iter().sum();
        taps.iter_mut().for_each(|t| *t /= sum);
        let half = TB / 2.0;
        let tmpl = (TMPL_LO..TMPL_HI)
            .map(|j| {
                let t = j as f64 / 3000.0;
                (shaping_impulse(t) - shaping_impulse(t - half)) as f32
            })
            .collect();
        AmssDecoder {
            ok,
            d1: if ok { (rate / 12_000.0) as usize } else { 1 },
            acc: Complex32::default(),
            acc_n: 0,
            lp: vec![Complex32::default(); 2 * LP_TAPS],
            lp_taps: taps.into_iter().map(|t| t as f32).collect(),
            lp_pos: 0,
            th: 0.0,
            fr: 0.0,
            n12: 0,
            ph_acc: 0.0,
            ph_n: 0,
            phi3: Vec::new(),
            p3_base: 0,
            // the first correlation whose window starts at sample 0
            next_m: (BIT_SAMPLES3 as i64 - TMPL_LO) as u64,
            timing: 0,
            tmpl,
            energy: [0.0; BIT_SAMPLES3 as usize],
            sync: [Sync::default(), Sync::default()],
            active: None,
            g_version: None,
            g_nseg: 0,
            seg_mask: 0,
            seg: [[0; 4]; 16],
            st: AmssStatus::default(),
        }
    }

    pub fn status(&self) -> &AmssStatus {
        &self.st
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if !self.ok {
            return;
        }
        for &v in x {
            if v.re.is_finite() && v.im.is_finite() {
                self.acc += v;
            }
            self.acc_n += 1;
            if self.acc_n < self.d1 {
                continue;
            }
            let z = self.acc / self.d1 as f32;
            self.acc = Complex32::default();
            self.acc_n = 0;
            // carrier low-pass at 12 kHz
            self.lp[self.lp_pos] = z;
            self.lp[self.lp_pos + LP_TAPS] = z;
            self.lp_pos = (self.lp_pos + 1) % LP_TAPS;
            let y: Complex32 = self.lp[self.lp_pos..self.lp_pos + LP_TAPS]
                .iter()
                .zip(&self.lp_taps)
                .map(|(s, t)| s * *t)
                .sum();
            // Carrier loop: wide while it pulls in (1.5 s), then narrow, so
            // that the data does not pull it.
            let bw = if self.n12 < 18_000 { 25.0 } else { 4.0 };
            let wn = 2.0 * PI * bw / 12_000.0;
            let (al, be) = (2.0 * 0.707 * wn, wn * wn);
            let u = y * Complex32::from_polar(1.0, -self.th as f32);
            let e = f64::from(u.im).atan2(f64::from(u.re)); // the phase modulation
            self.fr += be * e;
            self.th = (self.th + self.fr + al * e + PI).rem_euclid(2.0 * PI) - PI;
            if !self.th.is_finite() || !self.fr.is_finite() {
                self.th = 0.0;
                self.fr = 0.0;
            }
            self.n12 += 1;
            // 3 kHz: the phase averaged over 4 samples
            self.ph_acc += e as f32;
            self.ph_n += 1;
            if self.ph_n < 4 {
                continue;
            }
            self.phi3.push(self.ph_acc / 4.0);
            self.ph_acc = 0.0;
            self.ph_n = 0;
            self.bit_step();
        }
    }

    /// Matched filter for every sample of the 3 kHz stream; the timing is the
    /// bit phase with the most energy.
    fn bit_step(&mut self) {
        let end_abs = self.p3_base + self.phi3.len() as u64;
        while self.next_m + (TMPL_HI as u64 - 1) < end_abs {
            let base = (self.next_m as i64 + TMPL_LO - self.p3_base as i64) as usize;
            let yv: f64 = self.phi3[base..base + self.tmpl.len()]
                .iter()
                .zip(&self.tmpl)
                .map(|(a, b)| f64::from(*a) * f64::from(*b))
                .sum();
            let r = (self.next_m % BIT_SAMPLES3) as usize;
            self.energy[r] += yv * yv;
            if r == 0 {
                // once per bit: the best bit phase is kept for the whole bit
                self.energy.iter_mut().for_each(|e| *e *= 0.98);
                self.timing = 0;
                for k in 1..self.energy.len() {
                    if self.energy[k] > self.energy[self.timing] {
                        self.timing = k;
                    }
                }
            }
            if r == self.timing {
                let bit = yv > 0.0;
                self.step_sync(0, bit);
                self.step_sync(1, !bit);
            }
            self.next_m += 1;
        }
        // drop what is no longer needed
        let keep_from = (self.next_m as i64 + TMPL_LO) as u64;
        if keep_from > self.p3_base + 1024 {
            let drop = (keep_from - self.p3_base) as usize;
            self.phi3.drain(..drop);
            self.p3_base += drop as u64;
        }
    }

    fn step_sync(&mut self, idx: usize, bit: bool) {
        let s = &mut self.sync[idx];
        s.hist = (s.hist << 1) | u64::from(bit);
        s.cnt += 1;
        let w = s.hist & MASK47;
        if self.active.is_some_and(|a| a != idx) {
            return; // the other polarity holds the lock
        }
        if !s.locked {
            match s.cand {
                Some((at, b1)) if s.cnt == at + 47 => {
                    s.cand = None;
                    if block_valid(w, OFFSET_BLOCK2) {
                        s.locked = true;
                        s.next_b1 = at + 94;
                        s.fails = 0;
                        self.active = Some(idx);
                        self.st.locked = true;
                        self.on_group(b1, w);
                    }
                }
                None if block_valid(w, OFFSET_BLOCK1) => s.cand = Some((s.cnt, w)),
                _ => {}
            }
            return;
        }
        if s.cnt == s.next_b1 {
            s.b1 = block_correct(w, OFFSET_BLOCK1);
        }
        if s.cnt == s.next_b1 + 47 {
            s.next_b1 += 94;
            match (s.b1, block_correct(w, OFFSET_BLOCK2)) {
                (Some(b1), Some(b2)) => {
                    s.fails = 0;
                    self.on_group(b1, b2);
                }
                _ => {
                    s.fails += 1;
                    if s.fails >= 4 {
                        s.locked = false;
                        s.cand = None;
                        self.active = None;
                        self.st.locked = false;
                    }
                }
            }
        }
    }

    fn on_group(&mut self, b1: u64, b2: u64) {
        // block 1: version 1, carrier mode 3, segments 4, language 4, service 24
        let p1 = b1 >> 11;
        // block 2: segment address 4, segment 32
        let p2 = b2 >> 11;
        let version = ((p1 >> 35) & 1) as u8;
        let nseg = ((p1 >> 28) & 0xF) as usize + 1;
        self.st.carrier_mode = ((p1 >> 32) & 7) as u8;
        self.st.language = ((p1 >> 24) & 0xF) as u8;
        self.st.service_id = (p1 & 0xFF_FFFF) as u32;
        if self.g_version != Some(version) || nseg != self.g_nseg {
            // a new data entity group: the old segments are discarded
            self.g_version = Some(version);
            self.g_nseg = nseg;
            self.seg_mask = 0;
        }
        let addr = ((p2 >> 32) & 0xF) as usize;
        if addr < nseg {
            self.seg[addr] = (p2 as u32).to_be_bytes();
            self.seg_mask |= 1 << addr;
        }
        let full = (1u32 << nseg) - 1;
        self.st.segments_of = nseg as u32;
        self.st.segments_got = (self.seg_mask & full).count_ones();
        if self.seg_mask & full == full {
            let buf: Vec<u8> = self.seg[..nseg].iter().flatten().copied().collect();
            if let Some(label) = parse_entity_group(&buf) {
                self.st.groups_ok += 1;
                if !label.is_empty() {
                    self.st.label = label;
                }
            }
        }
    }
}
