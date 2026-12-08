// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat Aero P channel demodulation, one carrier near 0 Hz (port of aero_demod.cpp and aero_front.h).
//!   600 / 1200 bit/s: MSK seen as offset QPSK with half-sine pulses; the bits are the changes between successive arm decisions.
//!   10500 bit/s: offset QPSK, root raised cosine with roll-off 1; the Q arm leads, bits alternate Q, I.
//! The squared signal has two lines at 2 df +- Rb/2: they give the carrier offset (and confirm the rate) before the loops start.

use super::phy::{FrameDecoder, FrameFormat, UW, frame_format};
use crate::util::{FftF, lowpass, rrc};
use onair_core::Complex32 as C;
use std::f64::consts::PI;

#[derive(Clone, Debug, Default)]
pub struct FrameEvent {
    pub bit_rate: u32,
    pub header: u16,
    pub bytes: Vec<u8>,
    pub sus_ok: usize,
    pub sus_bad: usize,
    /// bit errors in the unique word, -1 when the frame was taken on timing alone
    pub uw_errors: i32,
    pub channel_ber: f32,
    pub ebn0_db: f32,
    /// carrier relative to the demodulator's input centre
    pub freq_hz: f64,
    pub bit_index: u64,
}

/// the 32 bits of the arm that holds bit `first` of a 64-bit window (bit 63 = oldest)
fn arm_word(w: u64, first: u32) -> u32 {
    let mut r = 0u32;
    for i in (0..32).rev() {
        r = (r << 1) | ((w >> (2 * i + first)) & 1) as u32;
    }
    r
}

/// FIR on complex samples with a doubled delay line.
#[derive(Clone, Default)]
struct Fir {
    h: Vec<f32>,
    line: Vec<C>,
    pos: usize,
}

impl Fir {
    fn new(h: Vec<f32>) -> Fir {
        let n = h.len();
        Fir {
            h,
            line: vec![C::new(0.0, 0.0); 2 * n],
            pos: 0,
        }
    }
    fn clear(&mut self) {
        self.line.iter_mut().for_each(|v| *v = C::new(0.0, 0.0));
        self.pos = 0;
    }
    fn len(&self) -> usize {
        self.h.len()
    }
    fn push(&mut self, x: C) {
        let l = self.h.len();
        if l == 0 {
            return;
        }
        self.line[self.pos] = x;
        self.line[self.pos + l] = x;
        self.pos = if self.pos + 1 == l { 0 } else { self.pos + 1 };
    }
    fn out(&self) -> C {
        let l = self.h.len();
        let d = &self.line[self.pos..self.pos + l];
        let (mut re, mut im) = (0f32, 0f32);
        for k in 0..l {
            let h = self.h[l - 1 - k];
            re += h * d[k].re;
            im += h * d[k].im;
        }
        C::new(re, im)
    }
}

fn oqpsk_rate(r: u32) -> bool {
    r == 10500 || r == 8400
}
fn rrc_alpha(r: u32) -> f64 {
    if r == 8400 { 0.6 } else { 1.0 }
}

// ======================= framer =======================
const HIST: usize = 16384;

#[derive(Clone, Copy, PartialEq, Debug)]
enum FState {
    Search,
    Collect,
    Expect,
}

/// Soft channel bits -> frames: unique-word search, a flywheel from frame to frame, header, decoding.
pub struct Framer {
    fmt: FrameFormat,
    dec: FrameDecoder,
    hist: Vec<f32>,
    idx: u64,
    hard: u64,
    st: FState,
    frame_start: u64,
    next_uw_end: u64,
    from_search: bool,
    inv: [bool; 2],
    last_uw_err: i32,
    misses: u32,
    bad_frames: u32,
    dcd: i32,
    pub frames: u64,
    pub uw_misses: u64,
    pub uw_bit_errors: u64,
    pub false_syncs: u64,
    coded: Vec<f32>,
}

impl Framer {
    pub fn new(rate: u32) -> Framer {
        let fmt = frame_format(rate).unwrap_or(frame_format(600).unwrap_or(FrameFormat {
            bit_rate: 600,
            uw_bits: 32,
            header_bits: 16,
            skip_bits: 0,
            coded_bits: 1152,
            cols: 6,
            blocks: 3,
        }));
        Framer {
            fmt,
            dec: FrameDecoder::new(fmt),
            hist: vec![0.0; HIST],
            idx: 0,
            hard: 0,
            st: FState::Search,
            frame_start: 0,
            next_uw_end: 0,
            from_search: false,
            inv: [false; 2],
            last_uw_err: 0,
            misses: 0,
            bad_frames: 0,
            dcd: 0,
            frames: 0,
            uw_misses: 0,
            uw_bit_errors: 0,
            false_syncs: 0,
            coded: vec![0.0; fmt.coded_bits],
        }
    }
    pub fn reset(&mut self) {
        *self = Framer::new(self.fmt.bit_rate);
    }
    pub fn synced(&self) -> bool {
        self.st != FState::Search
    }
    pub fn data_lock(&self) -> bool {
        self.synced() && self.dcd > 2
    }
    fn at(&self, i: u64) -> f32 {
        self.hist[(i as usize) & (HIST - 1)]
    }
    fn need(&self) -> u64 {
        (self.fmt.header_bits + self.fmt.skip_bits + self.fmt.coded_bits) as u64
    }
    fn uw_errors(&self, end: u64) -> (i32, [bool; 2]) {
        let mut w = 0u64;
        for k in (0..self.fmt.uw_bits as u64).rev() {
            w = (w << 1) | (self.at(end.wrapping_sub(k)) > 0.0) as u64;
        }
        self.uw_errors_word(w, end)
    }
    fn uw_errors_word(&self, w: u64, end: u64) -> (i32, [bool; 2]) {
        if !self.fmt.oqpsk() {
            let e = ((w as u32) ^ UW).count_ones() as i32;
            let i = e > 16;
            return (if i { 32 - e } else { e }, [i, i]);
        }
        let eb = (arm_word(w, 0) ^ UW).count_ones() as i32;
        let ea = (arm_word(w, 1) ^ UW).count_ones() as i32;
        let (ib, ia) = (eb > 16, ea > 16);
        let mut inv = [false; 2];
        inv[(end & 1) as usize] = ib;
        inv[((end + 1) & 1) as usize] = ia;
        let e = (if ia { 32 - ea } else { ea }).max(if ib { 32 - eb } else { eb });
        (e, inv)
    }

    /// One channel bit, positive = 1. A completed frame comes back.
    pub fn push(&mut self, s: f32) -> Option<FrameEvent> {
        let s = if s.is_finite() { s } else { 0.0 };
        self.hist[(self.idx as usize) & (HIST - 1)] = s;
        self.hard = (self.hard << 1) | (s > 0.0) as u64;
        let cur = self.idx;
        self.idx += 1;
        if self.st == FState::Search {
            if self.try_sync(cur) {
                self.dec.reset();
            }
            return None;
        }
        if self.st == FState::Expect {
            if cur < self.next_uw_end + 1 {
                return None;
            }
            let mut best = 99;
            let mut bi = [false; 2];
            let mut best_end = self.next_uw_end;
            for d in [-1i64, 0, 1] {
                let end = (self.next_uw_end as i64 + d) as u64;
                let (e, inv) = self.uw_errors(end);
                if e < best || (e == best && d == 0) {
                    best = e;
                    best_end = end;
                    bi = inv;
                }
            }
            if best <= 7 {
                self.inv = bi;
                self.last_uw_err = best;
                self.uw_bit_errors += best as u64;
                self.frame_start = best_end + 1;
                self.misses = 0;
            } else {
                self.last_uw_err = -1;
                self.uw_misses += 1;
                self.frame_start = self.next_uw_end + 1;
                self.misses += 1;
                if self.misses > 3 {
                    self.st = FState::Search;
                    return None;
                }
            }
            self.from_search = false;
            self.st = FState::Collect;
        }
        if self.last_uw_err < 0 && cur + 1 > self.frame_start && self.try_sync(cur) {
            return None;
        }
        if cur + 1 < self.frame_start + self.need() {
            return None;
        }
        self.frame()
    }

    fn try_sync(&mut self, cur: u64) -> bool {
        if cur + 1 < self.fmt.uw_bits as u64 {
            return false;
        }
        let w = if self.fmt.oqpsk() {
            self.hard
        } else {
            self.hard & 0xffff_ffff
        };
        let (e, inv) = self.uw_errors_word(w, cur);
        if e > 3 {
            return false;
        }
        self.inv = inv;
        self.last_uw_err = e;
        self.frame_start = cur + 1;
        self.from_search = true;
        self.misses = 0;
        self.st = FState::Collect;
        true
    }

    fn frame(&mut self) -> Option<FrameEvent> {
        let bit_at = |me: &Framer, i: u64| {
            let v = me.at(i);
            if me.inv[(i & 1) as usize] { -v } else { v }
        };
        let mut header = 0u16;
        let mut p = self.frame_start;
        for _ in 0..self.fmt.header_bits {
            header = (header << 1) | (bit_at(self, p) > 0.0) as u16;
            p += 1;
        }
        p += self.fmt.skip_bits as u64;
        for k in 0..self.fmt.coded_bits {
            self.coded[k] = bit_at(self, p);
            p += 1;
        }
        let df = self.dec.decode(&self.coded, header);
        let format_id = header >> 12;
        if self.from_search && format_id != 1 && df.sus_ok == 0 {
            self.false_syncs += 1;
            self.st = FState::Search;
            return None;
        }
        for _ in 0..df.sus_ok {
            self.dcd = (self.dcd + 2).min(12);
        }
        for _ in 0..df.sus_bad {
            self.dcd = (self.dcd - 3).max(0);
        }
        self.bad_frames = if df.sus_ok > 0 {
            0
        } else {
            self.bad_frames + 1
        };
        self.frames += 1;
        let ev = FrameEvent {
            bit_rate: self.fmt.bit_rate,
            header,
            bytes: df.bytes,
            sus_ok: df.sus_ok,
            sus_bad: df.sus_bad,
            uw_errors: self.last_uw_err,
            channel_ber: df.channel_ber,
            ebn0_db: 0.0,
            freq_hz: 0.0,
            bit_index: self.frame_start,
        };
        self.next_uw_end = self.frame_start + self.need() - 1 + self.fmt.uw_bits as u64;
        self.st = if self.bad_frames >= 4 {
            FState::Search
        } else {
            FState::Expect
        };
        Some(ev)
    }
}

// ======================= demodulator =======================
const ACQ_MIN_BLOCKS: u32 = 4;
const ACQ_MAX_BLOCKS: u32 = 32;
const MF_RING: usize = 32;

pub struct Demod {
    rate: u32,
    msk: bool,
    fs_in: f64,
    fs_d: f64,
    search_hz: f64,
    decim: usize,
    dfir: Fir,
    dec_phase: usize,
    mf: Fir,
    mix_hz: f64,
    mix_phase: f64,
    mix_moved: bool,
    acq_n: usize,
    acq_fill: usize,
    acq_done: u32,
    acq_buf: Vec<C>,
    acq_pow: Vec<f32>,
    fft: FftF,
    acq: bool,
    pub every_block: bool,
    acq_metric: f32,
    bits_since_acq: u64,
    mf_ring: [C; MF_RING],
    mf_idx: i64,
    t_next: f64,
    step: f64,
    t_rate: f64,
    theta: f64,
    omega: f64,
    pend_omega: f64,
    pend_bits: i32,
    pipe_bits: i32,
    r1: C,
    r2: C,
    prev_v: f32,
    k: u64,
    amp: f64,
    mu: f64,
    m2: f64,
    total_bits: u64,
    pub framer: Framer,
}

impl Demod {
    /// fs_in: rate of the samples handed to feed(); search_hz: how far from 0 Hz the carrier may be
    pub fn new(rate: u32, fs_in: f64, search_hz: f64) -> Demod {
        let msk = !oqpsk_rate(rate);
        let (decim, fs_d, dfir, mf) = if msk {
            let decim = ((fs_in / (8.0 * rate as f64)).floor() as usize).max(1);
            let fs_d = fs_in / decim as f64;
            let dfir = if decim > 1 {
                Fir::new(lowpass(34 * decim + 1, 0.42 / decim as f64))
            } else {
                Fir::default()
            };
            let sps = fs_d / rate as f64;
            let l = 2 * sps.floor() as usize + 1;
            let h = (0..l)
                .map(|n| {
                    let t = (n as f64 - (l - 1) as f64 / 2.0) / sps;
                    if t.abs() < 1.0 {
                        (PI * t / 2.0).cos() as f32
                    } else {
                        0.0
                    }
                })
                .collect();
            (decim, fs_d, dfir, Fir::new(h))
        } else {
            let sps = 2.0 * fs_in / rate as f64;
            let l = 2 * (4.0 * sps).floor() as usize + 1;
            let h = (0..l)
                .map(|n| rrc((n as f64 - (l - 1) as f64 / 2.0) / sps, rrc_alpha(rate)) as f32)
                .collect();
            (1, fs_in, Fir::default(), Fir::new(h))
        };
        let step = fs_d / rate as f64;
        let dl = if dfir.len() > 0 {
            (dfir.len() - 1) as f64 / 2.0
        } else {
            0.0
        };
        let pipe_bits =
            ((dl / fs_in + (mf.len() - 1) as f64 / 2.0 / fs_d) * rate as f64).round() as i32;
        let bin_wanted = if msk { 2.5 } else { 6.0 };
        let mut acq_n = 1usize;
        while acq_n < 1 << 16 && fs_d / acq_n as f64 > bin_wanted {
            acq_n <<= 1;
        }
        let total_bits = frame_format(rate)
            .map(|f| f.total_bits() as u64)
            .unwrap_or(4200);
        Demod {
            rate,
            msk,
            fs_in,
            fs_d,
            search_hz,
            decim,
            dfir,
            dec_phase: 0,
            mf,
            mix_hz: 0.0,
            mix_phase: 0.0,
            mix_moved: false,
            acq_n,
            acq_fill: 0,
            acq_done: 0,
            acq_buf: vec![C::new(0.0, 0.0); acq_n],
            acq_pow: vec![0.0; acq_n],
            fft: FftF::new(acq_n),
            acq: false,
            every_block: true,
            acq_metric: 0.0,
            bits_since_acq: 0,
            mf_ring: [C::new(0.0, 0.0); MF_RING],
            mf_idx: -1,
            t_next: 0.0,
            step,
            t_rate: 0.0,
            theta: 0.0,
            omega: 0.0,
            pend_omega: 0.0,
            pend_bits: 0,
            pipe_bits,
            r1: C::new(0.0, 0.0),
            r2: C::new(0.0, 0.0),
            prev_v: 0.0,
            k: 0,
            amp: 0.0,
            mu: 0.0,
            m2: 0.0,
            total_bits,
            framer: Framer::new(rate),
        }
    }

    pub fn bit_rate(&self) -> u32 {
        self.rate
    }
    pub fn acquired(&self) -> bool {
        self.acq
    }
    pub fn synced(&self) -> bool {
        self.acq && self.framer.synced()
    }
    pub fn data_lock(&self) -> bool {
        self.acq && self.framer.data_lock()
    }
    pub fn acq_metric(&self) -> f32 {
        self.acq_metric
    }
    pub fn freq_hz(&self) -> f64 {
        self.mix_hz + self.omega * self.rate as f64 / (2.0 * PI)
    }
    pub fn ebn0_db(&self) -> f32 {
        if !self.acq {
            return 0.0;
        }
        let var = self.m2 - self.mu * self.mu;
        if self.mu <= 0.0 || var <= 1e-20 {
            return 0.0;
        }
        (10.0 * (self.mu * self.mu / (2.0 * var)).log10()) as f32
    }

    fn start_acq(&mut self) {
        self.acq = false;
        self.mix_hz = 0.0;
        self.mix_moved = true;
        self.acq_fill = 0;
        self.acq_done = 0;
        self.acq_pow.iter_mut().for_each(|v| *v = 0.0);
    }

    pub fn reset(&mut self) {
        self.mix_phase = 0.0;
        self.dfir.clear();
        self.mf.clear();
        self.dec_phase = 0;
        self.start_acq();
        self.acq_metric = 0.0;
        self.framer.reset();
        self.reset_loops();
    }

    fn reset_loops(&mut self) {
        self.mf_idx = -1;
        self.t_next = 0.0;
        self.t_rate = 0.0;
        self.theta = 0.0;
        self.omega = 0.0;
        self.pend_omega = 0.0;
        self.pend_bits = 0;
        self.r1 = C::new(0.0, 0.0);
        self.r2 = C::new(0.0, 0.0);
        self.prev_v = 0.0;
        self.k = 0;
        self.amp = 0.0;
        self.mu = 0.0;
        self.m2 = 0.0;
        self.bits_since_acq = 0;
        self.mf_ring = [C::new(0.0, 0.0); MF_RING];
    }

    fn acq_evaluate(&mut self) {
        let n = self.acq_n as i64;
        let bin = self.fs_d / n as f64;
        let mut s = self.acq_pow.clone();
        let mid = s.len() / 2;
        s.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let med = s[mid].max(1e-30) as f64;
        let l = self.rate as f64 / 2.0 / bin;
        let cmax = ((2.0 * self.search_hz / bin) as i64).min((n as f64 / 2.0 - l - 2.0) as i64);
        let pw = &self.acq_pow;
        let p = |i: i64| pw[(((i % n) + n) % n) as usize] as f64;
        let line = |x: f64| p(x.floor() as i64).max(p(x.ceil() as i64));
        let mut best = 0.0;
        let mut bc = 0i64;
        for c in -cmax..=cmax {
            let m = line(c as f64 + l) + line(c as f64 - l);
            if m > best {
                best = m;
                bc = c;
            }
        }
        let metric = (best / (2.0 * med)) as f32;
        let thr = 2.2 + 9.8 * (ACQ_MIN_BLOCKS as f64 / self.acq_done.max(1) as f64).sqrt();
        if metric.is_nan() || (metric as f64) < thr {
            self.acq_metric = if metric.is_finite() { metric } else { 0.0 };
            if self.acq_done >= ACQ_MAX_BLOCKS {
                self.start_acq();
            }
            return;
        }
        let refine = |x: f64| {
            let mut i0 = x.floor() as i64;
            if p(i0 + 1) > p(i0) {
                i0 += 1;
            }
            let (a, b, c) = (p(i0 - 1), p(i0), p(i0 + 1));
            let d = a - 2.0 * b + c;
            let off = if d.abs() > 1e-30 {
                0.5 * (a - c) / d
            } else {
                0.0
            };
            (i0 as f64 + off.clamp(-0.5, 0.5)) * bin
        };
        let fp = refine(bc as f64 + l);
        let fm = refine(bc as f64 - l);
        let df = (fp + fm) / 4.0;
        self.acq_metric = metric;
        if !df.is_finite() {
            self.start_acq();
            return;
        }
        self.mix_hz += df;
        self.mix_moved = true;
        self.dfir.clear();
        self.mf.clear();
        self.dec_phase = 0;
        self.reset_loops();
        self.acq = true;
    }

    /// Feed samples; decoded frames are appended to `out`.
    pub fn feed(&mut self, x: &[C], out: &mut Vec<FrameEvent>) {
        let mut inc = -2.0 * PI * self.mix_hz / self.fs_in;
        for &v in x {
            let osc = C::new(self.mix_phase.cos() as f32, self.mix_phase.sin() as f32);
            self.mix_phase += inc;
            if self.mix_phase > PI {
                self.mix_phase -= 2.0 * PI;
            } else if self.mix_phase < -PI {
                self.mix_phase += 2.0 * PI;
            }
            let y = v * osc;
            if self.decim > 1 {
                self.dfir.push(y);
                self.dec_phase += 1;
                if self.dec_phase < self.decim {
                    continue;
                }
                self.dec_phase = 0;
                let z = self.dfir.out();
                self.sample_d(z, out);
            } else {
                self.sample_d(y, out);
            }
            if self.mix_moved {
                self.mix_moved = false;
                inc = -2.0 * PI * self.mix_hz / self.fs_in;
            }
        }
    }

    fn sample_d(&mut self, z: C, out: &mut Vec<FrameEvent>) {
        if !self.acq {
            self.acq_buf[self.acq_fill] = z * z;
            self.acq_fill += 1;
            if self.acq_fill == self.acq_n {
                self.fft.forward(&mut self.acq_buf);
                for i in 0..self.acq_n {
                    self.acq_pow[i] += self.acq_buf[i].norm_sqr();
                }
                self.acq_fill = 0;
                self.acq_done += 1;
                let d = self.acq_done;
                if d >= ACQ_MIN_BLOCKS && (self.every_block || d & (d - 1) == 0) {
                    self.acq_evaluate();
                }
            }
            return;
        }
        self.mf.push(z);
        let m = self.mf.out();
        self.mf_idx += 1;
        self.mf_ring[(self.mf_idx as usize) & (MF_RING - 1)] = m;
        if self.mf_idx < self.mf.len() as i64 {
            self.t_next = self.mf_idx as f64 + 1.0;
            return;
        }
        while self.t_next + 2.0 <= self.mf_idx as f64 {
            let i0 = self.t_next.floor() as i64;
            let u = (self.t_next - i0 as f64) as f32;
            let r = |i: i64| self.mf_ring[(i as usize) & (MF_RING - 1)];
            let (p0, p1, p2, p3) = (r(i0 - 1), r(i0), r(i0 + 1), r(i0 + 2));
            let c1 = -p0 / 3.0 - p1 / 2.0 + p2 - p3 / 6.0;
            let c2 = p0 / 2.0 - p1 + p2 / 2.0;
            let c3 = -p0 / 6.0 + p1 / 2.0 - p2 / 2.0 + p3 / 6.0;
            let y = ((c3 * u + c2) * u + c1) * u + p1;
            let adv = self.bit(y, out);
            self.t_next += if adv.is_finite() { adv } else { self.step };
            let lo = self.mf_idx as f64 - (MF_RING - 8) as f64;
            if self.t_next < lo {
                self.t_next = lo;
            }
            if !self.acq {
                return;
            }
        }
    }

    fn bit(&mut self, y: C, out: &mut Vec<FrameEvent>) -> f64 {
        let rot = C::new(self.theta.cos() as f32, -self.theta.sin() as f32);
        let r = y * rot;
        let q = self.k & 1 == 0;
        let v = if q { r.im } else { r.re };
        let av = v.abs();
        if self.k == 0 {
            self.amp = if av > 0.0 { av as f64 } else { 1e-6 };
        }
        self.amp += 0.01 * (av as f64 - self.amp);
        let amp_f = self.amp.max(1e-12);
        let sgn = |x: f32| if x >= 0.0 { 1.0 } else { -1.0 };
        let mut eps = if q {
            -(r.re as f64) * sgn(r.im)
        } else {
            r.im as f64 * sgn(r.re)
        };
        eps = (eps / amp_f).clamp(-1.0, 1.0);
        if !eps.is_finite() {
            eps = 0.0;
        }
        let bn = if self.bits_since_acq < 400 {
            0.03
        } else {
            0.012
        };
        let zeta = 0.707;
        let th = bn / (zeta + 0.25 / zeta);
        let den = 1.0 + 2.0 * zeta * th + th * th;
        let (kp, ki) = (4.0 * zeta * th / den, 4.0 * th * th / den);
        self.theta += self.omega + kp * eps;
        self.omega += ki * eps;
        if self.theta > PI {
            self.theta -= 2.0 * PI;
        } else if self.theta < -PI {
            self.theta += 2.0 * PI;
        }
        let mut adv = self.step;
        if self.k >= 2 {
            let m = if q { self.r1.im } else { self.r1.re };
            let pv = if q { self.r2.im } else { self.r2.re };
            let mut e = (m * (pv - v)) as f64 / (amp_f * amp_f);
            e = if e.is_finite() {
                e.clamp(-1.0, 1.0)
            } else {
                0.0
            };
            let g1 = if self.bits_since_acq < 400 {
                0.04
            } else {
                0.015
            };
            let g2 = g1 * g1 / 8.0;
            self.t_rate = (self.t_rate + g2 * e).clamp(-0.002, 0.002);
            adv = self.step * (1.0 + self.t_rate) + g1 * e * self.step / 4.0;
        }
        self.r2 = self.r1;
        self.r1 = r;
        let qa = (1.0 / (self.k + 1) as f64).max(0.002);
        self.mu += qa * (av as f64 - self.mu);
        self.m2 += qa * ((av as f64) * (av as f64) - self.m2);
        let soft = if self.msk {
            let s = if self.k == 0 {
                0.0
            } else {
                (if ((self.prev_v * v) < 0.0) == q {
                    1.0
                } else {
                    -1.0
                }) * av.min(self.prev_v.abs())
            };
            self.prev_v = v;
            s
        } else {
            v
        };
        self.k += 1;
        self.bits_since_acq += 1;
        if let Some(mut e) = self.framer.push(soft / amp_f as f32) {
            e.ebn0_db = self.ebn0_db();
            e.freq_hz = self.freq_hz();
            out.push(e);
        }
        if self.pend_bits > 0 {
            self.pend_bits -= 1;
            if self.pend_bits == 0 {
                self.omega -= self.pend_omega;
                self.pend_omega = 0.0;
            }
        } else if self.omega.abs() > 2.0 * PI * 0.004 {
            self.pend_omega = self.omega;
            self.pend_bits = self.pipe_bits.max(1);
            self.mix_hz += self.omega * self.rate as f64 / (2.0 * PI);
            self.mix_moved = true;
        }
        if !self.framer.synced() && self.bits_since_acq > 4 * self.total_bits {
            self.start_acq();
        }
        adv
    }
}

// ======================= front end =======================
/// Mixer + 4-stage CIC decimator in wrapping integers, input scaled by 2^20.
#[derive(Clone)]
pub struct Front {
    fs_in: f64,
    freq: f64,
    d: u32,
    cnt: u32,
    osc: (f32, f32),
    rot: (f32, f32),
    gain: f64,
    ii: [i64; 4],
    iq: [i64; 4],
    ci: [i64; 4],
    cq: [i64; 4],
}

impl Front {
    pub fn new(fs_in: f64, freq: f64, decim: u32) -> Front {
        let d = decim.max(1);
        let mut f = Front {
            fs_in,
            freq: 0.0,
            d,
            cnt: 0,
            osc: (1.0, 0.0),
            rot: (1.0, 0.0),
            gain: 1.0 / ((d as f64).powi(4) * 1_048_576.0),
            ii: [0; 4],
            iq: [0; 4],
            ci: [0; 4],
            cq: [0; 4],
        };
        f.set_freq(freq);
        f
    }
    pub fn set_freq(&mut self, hz: f64) {
        self.freq = hz;
        let w = -2.0 * PI * hz / self.fs_in;
        self.rot = (w.cos() as f32, w.sin() as f32);
    }
    pub fn freq(&self) -> f64 {
        self.freq
    }
    pub fn process(&mut self, x: &[C], out: &mut Vec<C>) {
        let (mut or, mut oi) = self.osc;
        let (rr, ri) = self.rot;
        const SCALE: f32 = 1_048_576.0;
        for v in x {
            let re = v.re * or - v.im * oi;
            let im = v.re * oi + v.im * or;
            let nr = or * rr - oi * ri;
            oi = or * ri + oi * rr;
            or = nr;
            let mut a = (re * SCALE) as i64;
            let mut b = (im * SCALE) as i64;
            for s in 0..4 {
                self.ii[s] = self.ii[s].wrapping_add(a);
                a = self.ii[s];
                self.iq[s] = self.iq[s].wrapping_add(b);
                b = self.iq[s];
            }
            self.cnt += 1;
            if self.cnt < self.d {
                continue;
            }
            self.cnt = 0;
            for s in 0..4 {
                let ta = a.wrapping_sub(self.ci[s]);
                self.ci[s] = a;
                a = ta;
                let tb = b.wrapping_sub(self.cq[s]);
                self.cq[s] = b;
                b = tb;
            }
            out.push(C::new(
                (a as f64 * self.gain) as f32,
                (b as f64 * self.gain) as f32,
            ));
            let g = 1.5 - 0.5 * (or * or + oi * oi);
            or *= g;
            oi *= g;
        }
        self.osc = (or, oi);
    }
}

// ======================= modulator =======================
/// Channel bits -> complex baseband at fs (unit power, carrier at 0 Hz); the bit clock may run off nominal by `ppm`.
pub struct Modulator {
    msk: bool,
    du: f64,
    u: f64,
    sym: std::collections::VecDeque<i8>,
    base: u64,
    last_a: i8,
    rrc_tab: Vec<f32>,
}

impl Modulator {
    pub fn new(rate: u32, fs: f64, ppm: f64) -> Modulator {
        let msk = !oqpsk_rate(rate);
        let rrc_tab = if msk {
            Vec::new()
        } else {
            (0..16 * 64 + 2)
                .map(|i| (rrc((i as f64 / 64.0 - 8.0) / 2.0, rrc_alpha(rate)) / 2f64.sqrt()) as f32)
                .collect()
        };
        Modulator {
            msk,
            du: rate as f64 * (1.0 + ppm * 1e-6) / fs,
            u: 0.0,
            sym: Default::default(),
            base: 0,
            last_a: 0,
            rrc_tab,
        }
    }
    fn s(&self, i: i64) -> i8 {
        if i < self.base as i64 || i >= (self.base + self.sym.len() as u64) as i64 {
            return 0;
        }
        self.sym[(i - self.base as i64) as usize]
    }
    fn rrc(&self, t: f64) -> f32 {
        let x = (t + 8.0) * 64.0;
        let i = x as i64;
        if i < 0 || i as usize + 1 >= self.rrc_tab.len() {
            return 0.0;
        }
        let f = (x - i as f64) as f32;
        let i = i as usize;
        self.rrc_tab[i] + f * (self.rrc_tab[i + 1] - self.rrc_tab[i])
    }
    pub fn push_bits(&mut self, bits: &[u8]) {
        for &b in bits {
            let idx = self.base + self.sym.len() as u64;
            if self.msk {
                let flip = (b & 1 != 0) == (idx & 1 == 0);
                if self.last_a == 0 {
                    self.last_a = 1;
                }
                if flip {
                    self.last_a = -self.last_a;
                }
                self.sym.push_back(self.last_a);
            } else {
                self.sym.push_back(if b & 1 != 0 { 1 } else { -1 });
            }
        }
    }
    pub fn queued_bits(&self) -> usize {
        let end = (self.base + self.sym.len() as u64) as f64;
        if end > self.u {
            (end - self.u) as usize
        } else {
            0
        }
    }
    pub fn generate(&mut self, out: &mut [C]) {
        for o in out.iter_mut() {
            let u = self.u;
            let (mut i_, mut q_) = (0f32, 0f32);
            if self.msk {
                let ke = 2 * (u / 2.0).round() as i64;
                let te = u - ke as f64;
                if te.abs() < 1.0 {
                    q_ = self.s(ke) as f32 * (PI * te / 2.0).cos() as f32;
                }
                let ko = 2 * (u / 2.0).floor() as i64 + 1;
                let to = u - ko as f64;
                i_ = self.s(ko) as f32 * (PI * to / 2.0).cos() as f32;
            } else {
                let lo = (u - 8.0).ceil() as i64;
                let hi = (u + 8.0).floor() as i64;
                for i in lo..=hi {
                    let v = self.s(i);
                    if v == 0 {
                        continue;
                    }
                    let h = v as f32 * self.rrc(u - i as f64);
                    if i & 1 != 0 {
                        i_ += h;
                    } else {
                        q_ += h;
                    }
                }
            }
            *o = C::new(i_, q_);
            self.u += self.du;
        }
        let keep_from = self.u.floor() as i64 - 10;
        if keep_from > self.base as i64 + 4096 {
            let drop = ((keep_from - self.base as i64) as usize).min(self.sym.len());
            self.sym.drain(..drop);
            self.base += drop as u64;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::phy::{FrameEncoder, header, su_set_crc};
    use super::*;
    use crate::util::Noise;

    fn run(rate: u32, cfo: f64, ppm: f64, ebn0: f64, frames: usize) -> (usize, usize) {
        let fs = 48000.0;
        let f = frame_format(rate).unwrap();
        let mut enc = FrameEncoder::new(f);
        let mut m = Modulator::new(rate, fs, ppm);
        let mut sent = Vec::new();
        for k in 0..frames {
            let mut info: Vec<u8> = (0..f.info_bytes())
                .map(|i| (i * 31 + k * 7) as u8)
                .collect();
            for su in info.chunks_exact_mut(12) {
                su_set_crc(su);
            }
            let bits = enc.frame(&info, header(1, 0, 0, k as u16));
            m.push_bits(&bits);
            sent.push(info);
        }
        let n = (m.queued_bits() as f64 * fs / rate as f64) as usize;
        let mut x = vec![C::new(0.0, 0.0); n];
        m.generate(&mut x);
        let mut nz = Noise::new(5);
        let w = 2.0 * PI * cfo / fs;
        for (i, v) in x.iter_mut().enumerate() {
            let ph = w * i as f64;
            *v *= C::new(ph.cos() as f32, ph.sin() as f32);
        }
        // N0 = 2 sigma^2 / fs; Eb = 1 / rate  =>  sigma^2 = fs / (2 rate Eb/N0)
        let s2 = fs / (2.0 * rate as f64 * 10f64.powf(ebn0 / 10.0));
        nz.add_sigma(&mut x, s2.sqrt());
        let mut d = Demod::new(rate, fs, if rate == 10500 { 1500.0 } else { 700.0 });
        let mut ev = Vec::new();
        for c in x.chunks(1000) {
            d.feed(c, &mut ev);
        }
        let good = ev
            .iter()
            .filter(|e| e.sus_bad == 0 && sent.contains(&e.bytes))
            .count();
        (good, ev.len())
    }

    #[test]
    fn demod_each_rate() {
        for (rate, frames) in [(600u32, 8), (1200, 12), (10500, 30)] {
            let (good, all) = run(rate, 230.0, 30.0, 9.0, frames);
            assert!(
                good + 5 >= frames,
                "rate {rate}: {good} good of {all}, {frames} sent"
            );
        }
    }
}
