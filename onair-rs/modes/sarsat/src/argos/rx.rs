// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Argos receiver (port of `ArgosReceiver` in `core/src/argos/argos_rx.cpp`). Two links, picked from the tuning or by hand:
//!
//! * uplink, 401.650 MHz: burst finder at 128 kHz (4096 point spectra, a line well over the median bin that was not there a moment
//!   ago, or a weaker line in the same bin in 3 blocks in a row), the PTT-A2 demodulator, the message fields and a per-platform list
//!   of burst frequencies (the Doppler and drift curve). Bursts with another modulation are counted, not decoded.
//! * downlink, 465.9875 MHz: carrier acquisition on the squared signal within +-14 kHz, a squaring loop that follows the Doppler,
//!   400 bit/s Manchester bits, HDLC deframing three ways (NRZ, inverted, NRZI) with the FCS.

use super::demod::demod_uplink_burst;
use super::proto::{A2Message, HdlcDeframer, hex, parse_a2};
use crate::util::{FftBox, nth, parabolic};
use onair_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

type Cd = num_complex::Complex<f64>;

/// The receiver's input rate (the C++ burst finder's rate).
pub const RATE: f64 = 128_000.0;
const RING: usize = 262_144;
const BLOCK: usize = 4096;
const WEAK_LINE: f32 = 8.0;
const DL: f64 = 64_000.0;
const ACQ_N: usize = 8192;
const ACQ_AVG: u32 = 4;
/// Line over the median of the squared spectrum that locks (the C++ uses 40; noise alone stays under about 6).
const ACQ_THRESHOLD: f32 = 20.0;
/// Coherence of the squared signal over 0.25 s under which the loop counts as lost (the C++ uses 0.15, which drops a lock
/// below about 10 dB C/N in 2.4 kHz; noise alone gives about 0.01).
const COH_MIN: f64 = 0.06;
const SPB: usize = 160;
const LOOP_HZ: f64 = 60.0;
const PTT_MAX: usize = 200;
const FREQ_MAX: usize = 64;

#[derive(Clone, Debug)]
pub struct Ptt {
    pub id: u32,
    pub id_hex: String,
    pub count: u32,
    pub last_data: String,
    pub freq: Vec<(f64, f64)>,
    pub drift_hz_per_min: f64,
}

pub struct ArgosReceiver {
    mode: ModeId,
    link_set: u8,
    link: u8,
    dial: Hz,
    // uplink
    ring: Vec<Complex32>,
    n128: u64,
    win: Vec<f32>,
    fft: FftBox,
    buf: Vec<Complex32>,
    bg: Vec<f32>,
    warm: u32,
    active: bool,
    miss: u32,
    dets: u32,
    cand_run: u32,
    cand_pk: usize,
    cand_start: u64,
    first_block_start: u64,
    peaks: Vec<f64>,
    peak_snr: f32,
    peak_level: f32,
    // downlink
    half: Option<Complex32>,
    n64: u64,
    locked: bool,
    acq_buf: Vec<Complex32>,
    acq_mag: Vec<f32>,
    acq_half: Vec<f32>,
    acq_count: u32,
    acq_fft: FftBox,
    acq_win: Vec<f32>,
    th: f64,
    om: f64,
    coh_sum: Cd,
    coh_mag: f64,
    coh_n: u32,
    bad_win: u32,
    blk: Vec<Cd>,
    alpha_prev: f64,
    have_alpha: bool,
    sb: VecDeque<f32>,
    sb_base: u64,
    bit_pos: f64,
    prev_bit: u8,
    dfr: [HdlcDeframer; 3],
    dl_cnr_db: f32,
    dl_bits: u64,
    dl_coding: i32,
    // results
    ptts: Vec<Ptt>,
    bursts: u64,
    other_bursts: u64,
    blocks_ok: u64,
    blocks_bad: u64,
    cfo_hz: f64,
    snr_db: f32,
    level_db: f32,
    last_text: String,
    dirty: bool,
}

impl ArgosReceiver {
    pub fn new(mode: ModeId) -> Self {
        let hann = |n: usize| -> Vec<f32> {
            (0..n)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
                .collect()
        };
        ArgosReceiver {
            mode,
            link_set: 0,
            link: 0,
            dial: 0.0,
            ring: vec![Complex32::default(); RING],
            n128: 0,
            win: hann(BLOCK),
            fft: FftBox::new(BLOCK),
            buf: vec![Complex32::default(); BLOCK],
            bg: vec![0.0; BLOCK],
            warm: 0,
            active: false,
            miss: 0,
            dets: 0,
            cand_run: 0,
            cand_pk: 0,
            cand_start: 0,
            first_block_start: 0,
            peaks: Vec::new(),
            peak_snr: -200.0,
            peak_level: -200.0,
            half: None,
            n64: 0,
            locked: false,
            acq_buf: Vec::with_capacity(ACQ_N),
            acq_mag: vec![0.0; ACQ_N],
            acq_half: vec![0.0; ACQ_N],
            acq_count: 0,
            acq_fft: FftBox::new(ACQ_N),
            acq_win: hann(ACQ_N),
            th: 0.0,
            om: 0.0,
            coh_sum: Cd::new(0.0, 0.0),
            coh_mag: 0.0,
            coh_n: 0,
            bad_win: 0,
            blk: Vec::new(),
            alpha_prev: 0.0,
            have_alpha: false,
            sb: VecDeque::new(),
            sb_base: 0,
            bit_pos: -1.0,
            prev_bit: 0,
            dfr: Default::default(),
            dl_cnr_db: 0.0,
            dl_bits: 0,
            dl_coding: -1,
            ptts: Vec::new(),
            bursts: 0,
            other_bursts: 0,
            blocks_ok: 0,
            blocks_bad: 0,
            cfo_hz: 0.0,
            snr_db: 0.0,
            level_db: -200.0,
            last_text: String::new(),
            dirty: false,
        }
    }

    /// 0 automatic (from the tuning), 1 uplink, 2 downlink.
    pub fn set_link(&mut self, l: u8) {
        self.link_set = l.min(2);
        self.choose_link();
    }

    fn choose_link(&mut self) {
        let l = match self.link_set {
            1 => 0,
            2 => 1,
            _ => (self.dial > 430e6) as u8,
        };
        if l != self.link {
            self.link = l;
            self.reset_state();
        }
    }

    fn reset_state(&mut self) {
        self.n128 = 0;
        self.bg.fill(0.0);
        self.warm = 0;
        self.active = false;
        self.miss = 0;
        self.dets = 0;
        self.peaks.clear();
        self.cand_run = 0;
        self.half = None;
        self.n64 = 0;
        self.unlock();
        self.dfr = Default::default();
    }

    fn unlock(&mut self) {
        self.locked = false;
        self.acq_buf.clear();
        self.acq_mag.fill(0.0);
        self.acq_half.fill(0.0);
        self.acq_count = 0;
        self.blk.clear();
        self.sb.clear();
        self.sb_base = self.n64;
        self.bit_pos = -1.0;
        self.have_alpha = false;
        self.coh_sum = Cd::new(0.0, 0.0);
        self.coh_mag = 0.0;
        self.coh_n = 0;
        self.bad_win = 0;
    }

    fn add_ptt(&mut self, m: &A2Message, t: f64, f: f64) {
        let mut p = match self.ptts.iter().position(|p| p.id == m.id) {
            Some(i) => self.ptts.remove(i),
            None => Ptt {
                id: m.id,
                id_hex: m.id_hex.clone(),
                count: 0,
                last_data: String::new(),
                freq: Vec::new(),
                drift_hz_per_min: 0.0,
            },
        };
        p.count += 1;
        p.last_data = hex(&m.data);
        p.freq.push((t, f));
        if p.freq.len() > FREQ_MAX {
            p.freq.remove(0);
        }
        p.drift_hz_per_min = 0.0;
        if p.freq.len() >= 2 {
            let k = p.freq.len() as f64;
            let (mut st, mut sf, mut stt, mut stf) = (0.0, 0.0, 0.0, 0.0);
            for &(t, f) in &p.freq {
                st += t;
                sf += f;
                stt += t * t;
                stf += t * f;
            }
            let den = k * stt - st * st;
            if den > 1e-9 {
                p.drift_hz_per_min = 60.0 * (k * stf - st * sf) / den;
            }
        }
        self.ptts.insert(0, p);
        self.ptts.truncate(PTT_MAX);
        self.dirty = true;
    }

    fn finish_burst(&mut self, out: &mut RxOutput) {
        self.active = false;
        if self.dets >= 4 && self.peak_snr >= 10.0 && !self.peaks.is_empty() {
            self.bursts += 1;
            let start = self.first_block_start.saturating_sub(16_384);
            let from =
                if self.n128 > (RING - 4096) as u64 && start < self.n128 - (RING - 4096) as u64 {
                    self.n128 - (RING - 4096) as u64
                } else {
                    start
                };
            let mut pk: Vec<f64> = self.peaks.iter().take(4).copied().collect();
            pk.sort_by(|a, b| a.total_cmp(b));
            let carrier = pk[pk.len() / 2];
            let mut y = Vec::with_capacity(((self.n128 - from) / 4 + 1) as usize);
            {
                let st = Cd::from_polar(1.0, -2.0 * PI * carrier / RATE);
                let mut lo = Cd::new(1.0, 0.0);
                let mut acc = Cd::new(0.0, 0.0);
                for (j, i) in (from..self.n128).enumerate() {
                    let v = self.ring[(i % RING as u64) as usize];
                    acc += Cd::new(v.re as f64, v.im as f64) * lo;
                    lo *= st;
                    if j & 1023 == 1023 {
                        lo /= lo.norm();
                    }
                    if j & 3 == 3 {
                        y.push(Complex32::new(
                            (acc.re * 0.25) as f32,
                            (acc.im * 0.25) as f32,
                        ));
                        acc = Cd::new(0.0, 0.0);
                    }
                }
            }
            let hint = ((self.first_block_start - from) / 4) as usize;
            let (got, r) = demod_uplink_burst(&y, Some(hint));
            let t = from as f64 / RATE;
            let msg = if got { parse_a2(&r.bits) } else { None };
            if let Some(m) = msg {
                self.blocks_ok += 1;
                self.add_ptt(&m, t, carrier);
                let drift = self.ptts.first().map_or(0.0, |p| p.drift_hz_per_min);
                self.last_text = format!("Argos PTT {}, {} data bits", m.id_hex, m.data_bits);
                out.decodes.push(
                    Decode::new(
                        self.mode,
                        format!(
                            "Argos PTT {}: {} data bits {}",
                            m.id_hex,
                            m.data_bits,
                            hex(&m.data)
                        ),
                    )
                    .field("link", "uplink PTT-A2")
                    .field("platform_id", &m.id_hex)
                    .field("id20", format!("{:05X}", m.id20))
                    .field("length_field", m.len_field)
                    .field("sync", &m.sync_hex)
                    .field("data_bits", m.data_bits)
                    .field("data_hex", hex(&m.data))
                    .field("carrier_hz", format!("{carrier:+.0}"))
                    .field("snr_db", format!("{:.1}", self.peak_snr))
                    .field("carrier_ms", format!("{:.0}", r.carrier_ms))
                    .field("quality", format!("{:.2}", r.quality))
                    .field("drift_hz_per_min", format!("{drift:.1}"))
                    .field("raw_hex", &m.raw_hex),
                );
            } else if r.kind == 2 {
                self.other_bursts += 1;
                self.blocks_bad += 1;
                self.last_text = format!("Argos burst {carrier:+.0} Hz (not A2)");
                self.dirty = true;
            } else {
                self.blocks_bad += 1;
            }
            self.cfo_hz = carrier;
            self.snr_db = self.peak_snr;
        }
        self.peaks.clear();
        self.dets = 0;
        self.peak_snr = -200.0;
        self.peak_level = -200.0;
    }

    fn block(&mut self, out: &mut RxOutput) {
        let base = self.n128 - BLOCK as u64;
        let mut pw = 0.0f64;
        for i in 0..BLOCK {
            let v = self.ring[((base + i as u64) % RING as u64) as usize];
            pw += v.norm_sqr() as f64;
            self.buf[i] = v * self.win[i];
        }
        self.fft.forward(&mut self.buf);
        let p: Vec<f32> = self.buf.iter().map(|v| v.norm_sqr()).collect();
        let kmax = (46_000.0 / RATE * BLOCK as f64) as usize;
        let allowed = |k: usize| k <= kmax || k >= BLOCK - kmax;
        let mut sel: Vec<f32> = (0..BLOCK).filter(|&k| allowed(k)).map(|k| p[k]).collect();
        let sl = sel.len() / 2;
        let med = nth(&mut sel, sl).max(1e-20);
        let level = 10.0 * ((pw / BLOCK as f64) as f32 + 1e-12).log10();
        let (mut pk, mut pmax) = (0usize, 0.0f32);
        for k in 0..BLOCK {
            if allowed(k) && p[k] > pmax && p[k] > 6.0 * self.bg[k] {
                pmax = p[k];
                pk = k;
            }
        }
        let bin_of = |k: usize| {
            if k < BLOCK / 2 {
                k as f64
            } else {
                k as f64 - BLOCK as f64
            }
        };
        let strong = self.warm >= 12 && pmax >= 30.0 * med && pmax.is_finite();
        let mut det = strong;
        if !strong && self.warm >= 12 && pmax >= WEAK_LINE * med && pmax.is_finite() {
            let dk = pk.abs_diff(self.cand_pk);
            let near = dk.min(BLOCK - dk) <= 2;
            if self.cand_run > 0 && near {
                self.cand_run += 1;
            } else {
                self.cand_run = 1;
                self.cand_start = base;
            }
            self.cand_pk = pk;
            let near_burst = self.active
                && self
                    .peaks
                    .last()
                    .is_some_and(|&f| (bin_of(pk) - f / RATE * BLOCK as f64).abs() <= 3.0);
            if self.cand_run >= 3 || near_burst {
                det = true;
            }
        } else if !strong {
            self.cand_run = 0;
        }
        let mut snr = -200.0f32;
        let mut f = 0.0;
        if det {
            let a = (pk + BLOCK - 1) % BLOCK;
            let c = (pk + 1) % BLOCK;
            f = (bin_of(pk) + parabolic(p[a] as f64, p[pk] as f64, p[c] as f64, 1.0)) * RATE
                / BLOCK as f64;
            let nm = med / std::f32::consts::LN_2;
            snr = 10.0
                * ((p[a] + p[pk] + p[c] - 3.0 * nm) / (1.5 * nm))
                    .max(1e-3)
                    .log10();
        }
        if det && !strong && self.cand_run >= 3 && !self.active {
            self.active = true;
            self.first_block_start = self.cand_start;
            self.miss = 0;
            self.dets = self.cand_run - 1;
            self.peak_snr = -200.0;
            self.peak_level = -200.0;
            self.peaks = vec![f; (self.cand_run - 1) as usize];
        }
        if det {
            if !self.active {
                self.active = true;
                self.first_block_start = base;
                self.miss = 0;
                self.dets = 0;
                self.peak_snr = -200.0;
                self.peak_level = -200.0;
                self.peaks.clear();
            }
            self.miss = 0;
            self.dets += 1;
            self.peaks.push(f);
            self.peak_snr = self.peak_snr.max(snr);
            self.peak_level = self.peak_level.max(level);
        } else if self.active {
            self.miss += 1;
        }
        if self.active
            && (self.miss >= 6 || self.n128 - self.first_block_start > (1.3 * RATE) as u64)
        {
            self.finish_burst(out);
        }
        if !self.active && !det {
            let cap = 4.0 * med;
            for k in 0..BLOCK {
                let v = p[k].min(cap);
                self.bg[k] = if self.warm == 0 {
                    v
                } else {
                    self.bg[k] * 0.98 + v * 0.02
                };
                if !self.bg[k].is_finite() {
                    self.bg[k] = 0.0;
                }
            }
            if self.warm < 1000 {
                self.warm += 1;
            }
        }
        if !self.active {
            self.level_db = level;
        }
    }

    // ------------------------------------------------------------ downlink
    fn acquire(&mut self, v: Complex32) {
        self.acq_buf.push(v);
        if self.acq_buf.len() < ACQ_N {
            return;
        }
        let mut z: Vec<Complex32> = (0..ACQ_N)
            .map(|i| self.acq_buf[i] * self.acq_buf[i] * self.acq_win[i])
            .collect();
        self.acq_fft.forward(&mut z);
        for k in 0..ACQ_N {
            self.acq_mag[k] += z[k].norm_sqr();
        }
        self.acq_buf.clear();
        self.acq_count += 1;
        if self.acq_count == ACQ_AVG / 2 {
            self.acq_half.copy_from_slice(&self.acq_mag);
        }
        if self.acq_count < ACQ_AVG {
            return;
        }
        self.acq_count = 0;
        let kmax = (28_000.0 / DL * ACQ_N as f64) as i64;
        let mut sel = Vec::new();
        let (mut best, mut bm) = (0i64, 0.0f32);
        for d in -kmax..=kmax {
            let m = self.acq_mag[d.rem_euclid(ACQ_N as i64) as usize];
            sel.push(m);
            if m > bm {
                bm = m;
                best = d;
            }
        }
        let sl = sel.len() / 2;
        let med = nth(&mut sel, sl).max(1e-30);
        self.dl_cnr_db = 10.0 * (bm / med).max(1e-30).log10();
        if bm >= ACQ_THRESHOLD * med && bm.is_finite() {
            let a = self.acq_mag[(best - 1).rem_euclid(ACQ_N as i64) as usize];
            let c = self.acq_mag[(best + 1).rem_euclid(ACQ_N as i64) as usize];
            let mut f2 =
                (best as f64 + parabolic(a as f64, bm as f64, c as f64, 1.0)) * DL / ACQ_N as f64;
            // Not in the C++: the line of the first and of the second half of the average give the Doppler rate, and the
            // frequency is carried forward to now (the average is centred half a window back). Without this the loop does not
            // pull in when the Doppler moves by more than about 20 Hz/s.
            let at = |m: &dyn Fn(usize) -> f32| -> f64 {
                let (mut bk, mut bv) = (best, 0.0f32);
                for d in best - 3..=best + 3 {
                    let v = m(d.rem_euclid(ACQ_N as i64) as usize);
                    if v > bv {
                        bv = v;
                        bk = d;
                    }
                }
                let g = |d: i64| m(d.rem_euclid(ACQ_N as i64) as usize) as f64;
                (bk as f64 + parabolic(g(bk - 1), g(bk), g(bk + 1), 1.0)) * DL / ACQ_N as f64
            };
            let fa = at(&|k| self.acq_half[k]);
            let fb = at(&|k| self.acq_mag[k] - self.acq_half[k]);
            let half_sec = (ACQ_N as u32 * ACQ_AVG / 2) as f64 / DL;
            let rate2 = (fb - fa) / half_sec;
            if rate2.abs() < 2.0 * 400.0 && (fb - f2).abs() < 100.0 {
                f2 = fb + rate2 * half_sec / 2.0;
            }
            self.om = 2.0 * PI * (f2 / 2.0) / DL;
            self.th = 0.0;
            self.locked = true;
            self.blk.clear();
            self.sb.clear();
            self.sb_base = self.n64;
            self.bit_pos = -1.0;
            self.have_alpha = false;
            self.coh_sum = Cd::new(0.0, 0.0);
            self.coh_mag = 0.0;
            self.coh_n = 0;
            self.bad_win = 0;
        }
        self.acq_mag.fill(0.0);
        self.acq_half.fill(0.0);
    }

    fn data_block(&mut self, out: &mut RxOutput) {
        let n = self.blk.len() as f64;
        let m: Cd = self.blk.iter().sum::<Cd>() / n;
        let s2: Cd = self.blk.iter().map(|v| (v - m) * (v - m)).sum();
        let mut alpha = 0.5 * s2.arg();
        if self.have_alpha && (alpha - self.alpha_prev).cos() < 0.0 {
            alpha += PI;
        }
        self.alpha_prev = alpha;
        self.have_alpha = true;
        let rot = Cd::from_polar(1.0, -alpha);
        for v in self.blk.drain(..) {
            self.sb.push_back(((v - m) * rot).re as f32);
        }
        let nn = self.sb.len();
        if nn < SPB * 20 {
            return;
        }
        let mut p = vec![0.0f64; nn + 1];
        for (i, v) in self.sb.iter().enumerate() {
            p[i + 1] = p[i] + *v as f64;
        }
        let look = nn.min(SPB * 40);
        let o = nn - look;
        let mut mm = vec![0.0f64; SPB];
        let (mut best_m, mut best_tau) = (-1.0, 0usize);
        for tau in 0..SPB {
            let mut s = 0.0;
            let mut k = o + tau;
            while k + SPB <= nn {
                s += ((p[k + SPB / 2] - p[k]) - (p[k + SPB] - p[k + SPB / 2])).abs();
                k += SPB;
            }
            mm[tau] = s;
            if s > best_m {
                best_m = s;
                best_tau = tau;
            }
        }
        let second_m = mm[(best_tau + SPB / 2) % SPB];
        let target = (self.sb_base + (o + best_tau) as u64) as f64;
        if self.bit_pos < 0.0 {
            self.bit_pos = target;
            while self.bit_pos - SPB as f64 >= self.sb_base as f64 {
                self.bit_pos -= SPB as f64;
            }
        } else if best_m > 1.2 * second_m {
            let mut e = (target - self.bit_pos) % SPB as f64;
            if e > (SPB / 2) as f64 {
                e -= SPB as f64;
            } else if e < -((SPB / 2) as f64) {
                e += SPB as f64;
            }
            self.bit_pos += 0.3 * e;
        }
        while self.bit_pos + SPB as f64 <= (self.sb_base + nn as u64) as f64 {
            let Some(i0) = (self.bit_pos.round() as i64 - self.sb_base as i64)
                .try_into()
                .ok()
            else {
                self.bit_pos += SPB as f64;
                continue;
            };
            let i0: usize = i0;
            if i0 + SPB > nn {
                break;
            }
            let d = (p[i0 + SPB / 2] - p[i0]) - (p[i0 + SPB] - p[i0 + SPB / 2]);
            let bit = (d > 0.0) as u8;
            self.bit_pos += SPB as f64;
            self.dl_bits += 1;
            let inp = [bit, bit ^ 1, (bit == self.prev_bit) as u8];
            self.prev_bit = bit;
            for c in 0..3 {
                if !self.dfr[c].push(inp[c]) {
                    continue;
                }
                let f = self.dfr[c].frame().clone();
                let others = self.dfr[(c + 1) % 3].flags.max(self.dfr[(c + 2) % 3].flags);
                let steady = self.dfr[c].flags > 20 && self.dfr[c].flags > 4 * others;
                if !f.fcs_ok {
                    continue;
                }
                let _ = steady;
                const CODING: [&str; 3] = ["NRZ", "NRZ inverted", "NRZI"];
                self.blocks_ok += 1;
                self.last_text = format!("Argos downlink frame, {} bytes", f.bytes.len());
                out.decodes.push(
                    Decode::new(
                        self.mode,
                        format!(
                            "Argos downlink frame, {} bytes: {}",
                            f.bytes.len(),
                            hex(&f.bytes)
                        ),
                    )
                    .field("link", "downlink")
                    .field("coding", CODING[c])
                    .field("bytes", f.bytes.len())
                    .field("hex", hex(&f.bytes))
                    .field("fcs", "good")
                    .field("carrier_hz", format!("{:+.1}", self.om * DL / (2.0 * PI))),
                );
            }
        }
        let (mut bc, mut bf) = (-1i32, 0u64);
        for c in 0..3 {
            if self.dfr[c].flags > bf {
                bf = self.dfr[c].flags;
                bc = c as i32;
            }
        }
        let other = (0..3)
            .filter(|&c| c as i32 != bc)
            .map(|c| self.dfr[c].flags)
            .max()
            .unwrap_or(0);

        self.dl_coding = if bf > 10 && bf > 3 * other { bc } else { -1 };
        let keep_from = self.bit_pos - SPB as f64;
        while !self.sb.is_empty() && (self.sb_base as f64) < keep_from {
            self.sb.pop_front();
            self.sb_base += 1;
        }
    }

    fn sample64(&mut self, v: Complex32, out: &mut RxOutput) {
        self.n64 += 1;
        if !self.locked {
            self.acquire(v);
            return;
        }
        let y = Cd::new(v.re as f64, v.im as f64);
        let r = y * Cd::from_polar(1.0, -self.th);
        let q = r * r;
        let a = q.norm();
        let e = if a > 1e-30 { q.im / a } else { 0.0 };
        let wn = 2.0 * LOOP_HZ / (0.707 + 1.0 / (4.0 * 0.707));
        let t = 1.0 / DL;
        let k1 = 2.0 * 0.707 * wn * t;
        let k2 = (wn * t) * (wn * t);
        self.th += self.om + 0.5 * k1 * e;
        self.om += 0.5 * k2 * e;
        if self.th > PI {
            self.th -= 2.0 * PI;
        } else if self.th < -PI {
            self.th += 2.0 * PI;
        }
        if !self.th.is_finite() || !self.om.is_finite() {
            self.unlock();
            return;
        }
        self.coh_sum += q;
        self.coh_mag += a;
        self.coh_n += 1;
        if self.coh_n >= (0.25 * DL) as u32 {
            let coh = if self.coh_mag > 0.0 {
                self.coh_sum.norm() / self.coh_mag
            } else {
                0.0
            };
            self.bad_win = if coh < COH_MIN { self.bad_win + 1 } else { 0 };
            self.coh_sum = Cd::new(0.0, 0.0);
            self.coh_mag = 0.0;
            self.coh_n = 0;
            if self.bad_win >= 4 {
                self.unlock();
                return;
            }
        }
        self.cfo_hz = self.om * DL / (2.0 * PI);
        self.blk.push(r);
        if self.blk.len() >= (0.1 * DL) as usize {
            self.data_block(out);
        }
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "argos_platforms".into(),
            title: "Argos platforms".into(),
            columns: [
                "ID",
                "Bursts",
                "Last data",
                "Last carrier Hz",
                "Drift Hz/min",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .ptts
                .iter()
                .map(|p| {
                    vec![
                        p.id_hex.clone(),
                        p.count.to_string(),
                        p.last_data.clone(),
                        p.freq.last().map_or("-".into(), |f| format!("{:+.0}", f.1)),
                        format!("{:.1}", p.drift_hz_per_min),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for ArgosReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let x = if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                Complex32::default()
            };
            if self.link == 0 {
                self.ring[(self.n128 % RING as u64) as usize] = x;
                self.n128 += 1;
                if self.n128.is_multiple_of(BLOCK as u64) {
                    self.block(out);
                }
            } else if let Some(h) = self.half.take() {
                self.sample64((h + x) * 0.5, out);
            } else {
                self.half = Some(x);
            }
        }
        if self.dirty {
            self.dirty = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let text = if self.link == 1 {
            if self.locked {
                format!(
                    "Argos downlink: carrier {:+.0} Hz, {} frames",
                    self.cfo_hz, self.blocks_ok
                )
            } else {
                format!(
                    "Argos downlink: searching for the carrier ({:.0} dB)",
                    self.dl_cnr_db
                )
            }
        } else if self.last_text.is_empty() {
            format!(
                "Argos: listening ({:.0} dBFS), {} bursts",
                self.level_db, self.bursts
            )
        } else {
            self.last_text.clone()
        };
        RxStatus {
            locked: if self.link == 1 {
                self.locked
            } else {
                self.blocks_ok > 0
            },
            level_db: self.level_db,
            snr_db: if self.link == 1 {
                Some(self.dl_cnr_db)
            } else if self.bursts > 0 {
                Some(self.snr_db)
            } else {
                None
            },
            text,
            decodes: self.blocks_ok,
        }
    }

    fn reset(&mut self) {
        self.reset_state();
    }

    fn params(&self) -> Vec<Param> {
        let v = ["auto", "uplink", "downlink"][self.link_set as usize];
        vec![Param::choice(
            "link",
            "Link",
            v,
            &["auto", "uplink", "downlink"],
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "link" {
            return Err(onair_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            )));
        }
        let l = match value {
            "auto" => 0,
            "uplink" => 1,
            "downlink" => 2,
            _ => {
                return Err(onair_core::Error::Format(format!(
                    "\"{value}\": not auto, uplink or downlink"
                )));
            }
        };
        self.set_link(l);
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.dial = center + offset;
        self.choose_link();
    }
}
