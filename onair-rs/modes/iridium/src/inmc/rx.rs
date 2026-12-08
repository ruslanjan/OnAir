// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One Inmarsat-C channel, samples to messages (port of the channel part of inmc_rx.cpp).
//! Chain: mix the channel to 0 Hz, 3-stage CIC decimator to about 96 ksps (r1), carrier search by squaring and an FFT (the squared
//! BPSK signal has a line at twice the carrier offset), carrier mixer driven by a Costas loop, root raised cosine matched filter that
//! also decimates to about 9.6 ksps (r2), Gardner timing with a cubic interpolator, soft symbols. Frames are found by their 128
//! unique-word symbols, which also give the polarity (and repair one carrier slip inside a frame); then deinterleave, Viterbi,
//! descramble and the packet parser.

use super::code::{self, COLS, FRAME_SYMS, ROWS, SYMBOL_RATE, UW};
use super::pkt::{FrameParser, Message};
use crate::util::FftF;
use onair_core::Complex32 as C;
use std::f64::consts::PI;

const ACQ_N: usize = 32768;
const UW_TOLERANCE: usize = 30;
const RING: usize = 16384;
const CARRIER_BN_HZ: f64 = 15.0;
pub const MAX_CFO_HZ: f64 = 20000.0;
const TIMING_KP: f64 = 0.012;
const TIMING_KI: f64 = 0.00002;

struct Search {
    n: usize,
    fft: FftF,
    win: Vec<f32>,
    pw: Vec<f32>,
    blocks: u32,
}

impl Search {
    fn new(n: usize) -> Search {
        Search {
            n,
            fft: FftF::new(n),
            win: (0..n)
                .map(|i| 0.5 - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / n as f32).cos())
                .collect(),
            pw: vec![0.0; n],
            blocks: 0,
        }
    }
    fn clear(&mut self) {
        self.pw.iter_mut().for_each(|v| *v = 0.0);
        self.blocks = 0;
    }
    fn accumulate(&mut self, x: &[C], count: usize, z: &mut Vec<C>) {
        z.resize(self.n, C::new(0.0, 0.0));
        for blk in 0..count {
            for i in 0..self.n {
                let v = x[blk * self.n + i];
                z[i] = v * v * self.win[i];
            }
            self.fft.forward(z);
            for i in 0..self.n {
                let p = z[i].norm_sqr();
                self.pw[i] += if p.is_finite() { p } else { 0.0 };
            }
            self.blocks += 1;
        }
    }
}

/// What the channel reports.
#[derive(Clone, Debug, Default)]
pub struct ChanStats {
    pub frames_found: u64,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub uw_errors_avg: f32,
    pub symbol_error_rate: f32,
    pub polarity_slips: u64,
    pub frame_number: u32,
}

pub struct Chan {
    pub rate: f64,
    pub offset_hz: f64,
    pub age_sec: f64,
    pub since_good: f64,
    pub parser: FrameParser,
    pub stats: ChanStats,
    d1: usize,
    m: usize,
    r1: f64,
    sps_r1: f64,
    ts_nom: f64,
    nco: (f64, f64),
    nco_step: (f64, f64),
    nco_count: u32,
    ci: [[u64; 2]; 3],
    cz: [[u64; 2]; 3],
    cic_count: usize,
    cic_scale: f32,
    taps: Vec<f32>,
    hist: Vec<C>,
    hpos: usize,
    mcount: usize,
    pub acquired: bool,
    pub carrier_lock: bool,
    phase: f64,
    w_sym: f64,
    lock_ema: f64,
    since_lock: f64,
    acq: Vec<C>,
    acq_n: usize,
    long_search: Search,
    short_search: Search,
    ztmp: Vec<C>,
    ybuf: [C; 32],
    n2: i64,
    next_pos: f64,
    ts: f64,
    prev_sym: C,
    agc_pow: f32,
    soft: Vec<f32>,
    hard: Vec<u8>,
    sc: i64,
    m2: f64,
    m4: f64,
    tracking: bool,
    last_end: i64,
    misses: u32,
    best_err: usize,
    best_end: i64,
    best_rev: bool,
    best_slip: usize,
    esn0: f64,
    have_snr: bool,
    pub frame_lock: bool,
    consec_bad: u32,
    frame_buf: Vec<f32>,
    /// messages completed since the last call of take_done
    done: Vec<Message>,
}

impl Chan {
    pub fn new(rate: f64, offset_hz: f64) -> Chan {
        let d1 = ((rate / 96000.0).floor() as usize).max(1);
        let r1 = rate / d1 as f64;
        let m = ((r1 / 9600.0).floor() as usize).max(1);
        let r2 = r1 / m as f64;
        let sps_r1 = r1 / SYMBOL_RATE;
        let half = (3.0 * sps_r1).ceil() as i64;
        let mut taps = Vec::with_capacity((2 * half + 1) as usize);
        let mut sum = 0.0;
        for i in -half..=half {
            let v = crate::util::rrc(i as f64 / sps_r1, 1.0)
                * (0.5 + 0.5 * (PI * i as f64 / (half + 1) as f64).cos());
            taps.push(v);
            sum += v;
        }
        let taps: Vec<f32> = taps.iter().map(|&v| (v / sum) as f32).collect();
        let mut c = Chan {
            rate,
            offset_hz,
            age_sec: 0.0,
            since_good: 0.0,
            parser: FrameParser::default(),
            stats: ChanStats::default(),
            d1,
            m,
            r1,
            sps_r1,
            ts_nom: r2 / SYMBOL_RATE,
            nco: (1.0, 0.0),
            nco_step: (1.0, 0.0),
            nco_count: 0,
            ci: [[0; 2]; 3],
            cz: [[0; 2]; 3],
            cic_count: 0,
            cic_scale: (1.0 / ((d1 as f64).powi(3) * 8192.0)) as f32,
            hist: vec![C::new(0.0, 0.0); taps.len()],
            taps,
            hpos: 0,
            mcount: 0,
            acquired: false,
            carrier_lock: false,
            phase: 0.0,
            w_sym: 0.0,
            lock_ema: 0.0,
            since_lock: 0.0,
            acq: vec![C::new(0.0, 0.0); ACQ_N],
            acq_n: 0,
            long_search: Search::new(ACQ_N),
            short_search: Search::new(ACQ_N / 4),
            ztmp: Vec::new(),
            ybuf: [C::new(0.0, 0.0); 32],
            n2: 0,
            next_pos: 0.0,
            ts: 0.0,
            prev_sym: C::new(0.0, 0.0),
            agc_pow: 1.0,
            soft: vec![0.0; RING],
            hard: vec![0; RING],
            sc: 0,
            m2: 1.0,
            m4: 1.0,
            tracking: false,
            last_end: 0,
            misses: 0,
            best_err: 999,
            best_end: 0,
            best_rev: false,
            best_slip: ROWS,
            esn0: 0.0,
            have_snr: false,
            frame_lock: false,
            consec_bad: 0,
            frame_buf: vec![0.0; FRAME_SYMS],
            done: Vec::new(),
        };
        c.ts = c.ts_nom;
        c.next_pos = 3.0 * c.ts_nom;
        c.set_offset(offset_hz);
        c
    }

    pub fn set_offset(&mut self, hz: f64) {
        self.offset_hz = hz;
        let w = -2.0 * PI * hz / self.rate;
        self.nco_step = (w.cos(), w.sin());
    }

    /// carrier relative to 0 Hz of the input
    pub fn carrier_hz(&self) -> f64 {
        self.offset_hz + if self.acquired { self.cfo_hz() } else { 0.0 }
    }
    pub fn cfo_hz(&self) -> f64 {
        self.w_sym * SYMBOL_RATE / (2.0 * PI)
    }
    pub fn ebn0_db(&self) -> Option<f32> {
        (self.have_snr && self.carrier_lock)
            .then(|| (10.0 * self.esn0.max(1e-3).log10() + 3.01) as f32)
    }
    /// 0 searching, 1 carrier locked, 2 frames decoding
    pub fn state(&self) -> u8 {
        if self.tracking && self.frame_lock {
            2
        } else if self.carrier_lock {
            1
        } else {
            0
        }
    }

    pub fn take_done(&mut self) -> Vec<Message> {
        std::mem::take(&mut self.done)
    }

    pub fn feed(&mut self, x: &[C]) {
        for &s in x {
            let (nr, ni) = self.nco;
            let re = s.re as f64 * nr - s.im as f64 * ni;
            let im = s.re as f64 * ni + s.im as f64 * nr;
            let (sr, si) = self.nco_step;
            self.nco = (nr * sr - ni * si, nr * si + ni * sr);
            self.nco_count += 1;
            if self.nco_count == 4096 {
                self.nco_count = 0;
                let mag = (self.nco.0 * self.nco.0 + self.nco.1 * self.nco.1).sqrt();
                self.nco = if mag.is_finite() && mag > 0.0 {
                    (self.nco.0 / mag, self.nco.1 / mag)
                } else {
                    (1.0, 0.0)
                };
            }
            let fr = ((re as f32) * 8192.0).clamp(-200000.0, 200000.0);
            let fi = ((im as f32) * 8192.0).clamp(-200000.0, 200000.0);
            let v = [fr.round() as i64 as u64, fi.round() as i64 as u64];
            for c in 0..2 {
                self.ci[0][c] = self.ci[0][c].wrapping_add(v[c]);
                self.ci[1][c] = self.ci[1][c].wrapping_add(self.ci[0][c]);
                self.ci[2][c] = self.ci[2][c].wrapping_add(self.ci[1][c]);
            }
            self.cic_count += 1;
            if self.cic_count == self.d1 {
                self.cic_count = 0;
                let mut o = [0i64; 2];
                for c in 0..2 {
                    let y = self.ci[2][c];
                    let d1 = y.wrapping_sub(self.cz[0][c]);
                    self.cz[0][c] = y;
                    let d2 = d1.wrapping_sub(self.cz[1][c]);
                    self.cz[1][c] = d1;
                    let d3 = d2.wrapping_sub(self.cz[2][c]);
                    self.cz[2][c] = d2;
                    o[c] = d3 as i64;
                }
                self.on_r1(C::new(
                    o[0] as f32 * self.cic_scale,
                    o[1] as f32 * self.cic_scale,
                ));
            }
        }
    }

    fn on_r1(&mut self, x: C) {
        if !self.acquired {
            self.acq[self.acq_n] = x;
            self.acq_n += 1;
            if self.acq_n == ACQ_N {
                self.acquire();
                self.acq_n = 0;
            }
        }
        let y = x * C::new(self.phase.cos() as f32, -self.phase.sin() as f32);
        self.phase += self.w_sym / self.sps_r1;
        if self.phase > PI {
            self.phase -= 2.0 * PI;
        } else if self.phase < -PI {
            self.phase += 2.0 * PI;
        }
        let l = self.hist.len();
        self.hist[self.hpos] = y;
        self.hpos = if self.hpos + 1 == l { 0 } else { self.hpos + 1 };
        self.mcount += 1;
        if self.mcount == self.m {
            self.mcount = 0;
            let (mut re, mut im) = (0f32, 0f32);
            let mut p = self.hpos;
            for k in 0..l {
                let h = self.hist[p];
                re += self.taps[k] * h.re;
                im += self.taps[k] * h.im;
                p = if p + 1 == l { 0 } else { p + 1 };
            }
            self.on_r2(C::new(re, im));
        }
    }

    fn detect(&self, long: bool, need: &[u32], thr: &[f64]) -> Option<f64> {
        let sr = if long {
            &self.long_search
        } else {
            &self.short_search
        };
        let lvl = need.iter().position(|&k| k == sr.blocks)?;
        let n = sr.n;
        let bin = self.r1 / n as f64;
        let pw = &sr.pw;
        let p3: Vec<f32> = (0..n)
            .map(|i| pw[(i + n - 1) % n] + pw[i] + pw[(i + 1) % n])
            .collect();
        let mut best = None;
        let mut bv = 0f32;
        for i in 0..n {
            let k = if i < n / 2 {
                i as i64
            } else {
                i as i64 - n as i64
            };
            if (k as f64 * bin).abs() > 2.0 * MAX_CFO_HZ {
                continue;
            }
            if p3[i] > bv {
                bv = p3[i];
                best = Some(i);
            }
        }
        let best = best?;
        let (mut fs, mut fnn) = (0f64, 0f64);
        for d in 12..=400 {
            fs += (p3[(best + d) % n] + p3[(best + n - d % n) % n]) as f64;
            fnn += 2.0;
        }
        let floor = thr[lvl] * (fs / fnn);
        if bv.is_nan() || (bv as f64) < floor || floor.is_nan() {
            return None;
        }
        let a = (pw[(best + n - 1) % n] + 1e-20).ln();
        let b = (pw[best] + 1e-20).ln();
        let c = (pw[(best + 1) % n] + 1e-20).ln();
        let den = (a - 2.0 * b + c) as f64;
        let d = if den < -1e-9 {
            (0.5 * (a - c) as f64 / den).clamp(-1.0, 1.0)
        } else {
            0.0
        };
        let k = if best < n / 2 {
            best as f64
        } else {
            best as f64 - n as f64
        };
        let f = (k + d) * bin / 2.0;
        f.is_finite().then_some(f)
    }

    fn acquire(&mut self) {
        let mut z = std::mem::take(&mut self.ztmp);
        self.long_search.accumulate(&self.acq, 1, &mut z);
        self.short_search.accumulate(&self.acq, 4, &mut z);
        self.ztmp = z;
        const NEED_L: [u32; 5] = [2, 4, 8, 16, 32];
        const THR_L: [f64; 5] = [9.0, 5.3, 3.8, 2.9, 2.2];
        const NEED_S: [u32; 4] = [8, 16, 32, 64];
        const THR_S: [f64; 4] = [4.2, 3.5, 2.6, 2.2];
        let found = self
            .detect(true, &NEED_L, &THR_L)
            .or_else(|| self.detect(false, &NEED_S, &THR_S));
        if self.long_search.blocks >= 48 {
            self.long_search.clear();
        }
        if self.short_search.blocks >= 96 {
            self.short_search.clear();
        }
        let Some(f) = found else { return };
        self.w_sym = 2.0 * PI * f / SYMBOL_RATE;
        self.acquired = true;
        self.carrier_lock = false;
        self.lock_ema = 0.0;
        self.since_lock = 0.0;
        self.long_search.clear();
        self.short_search.clear();
    }

    fn interp(&self, pos: f64) -> C {
        let i0 = pos.floor() as i64;
        let mu = (pos - i0 as f64) as f32;
        let y = |k: i64| self.ybuf[(k & 31) as usize];
        let c0 = -mu * (mu - 1.0) * (mu - 2.0) / 6.0;
        let c1 = (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0;
        let c2 = -(mu + 1.0) * mu * (mu - 2.0) / 2.0;
        let c3 = (mu + 1.0) * mu * (mu - 1.0) / 6.0;
        y(i0 - 1) * c0 + y(i0) * c1 + y(i0 + 1) * c2 + y(i0 + 2) * c3
    }

    fn on_r2(&mut self, y: C) {
        let p = y.norm_sqr();
        if p.is_finite() {
            self.agc_pow += 0.0005 * (p - self.agc_pow);
        }
        let g = 1.0 / (self.agc_pow + 1e-12).sqrt();
        self.ybuf[(self.n2 & 31) as usize] = y * g;
        self.n2 += 1;
        while (self.n2 - 1) as f64 >= self.next_pos.floor() + 2.0 {
            let cur = self.interp(self.next_pos);
            let mid = self.interp(self.next_pos - 0.5 * self.ts);
            let e = (mid.conj() * (cur - self.prev_sym)).re;
            self.prev_sym = cur;
            let ee = if self.acquired && e.is_finite() {
                (e as f64).clamp(-2.0, 2.0)
            } else {
                0.0
            };
            self.next_pos += self.ts - TIMING_KP * ee;
            self.ts = (self.ts - TIMING_KI * ee).clamp(self.ts_nom * 0.997, self.ts_nom * 1.003);
            // never fall behind by more than the buffer holds
            let lo = (self.n2 - 24) as f64;
            if self.next_pos < lo {
                self.next_pos = lo;
            }
            self.on_symbol(cur);
        }
    }

    fn on_symbol(&mut self, z: C) {
        let (i, q) = (z.re, z.im);
        let (i, q) = if i.is_finite() && q.is_finite() {
            (i, q)
        } else {
            (0.0, 0.0)
        };
        if self.acquired {
            let bnt = CARRIER_BN_HZ / SYMBOL_RATE;
            let zeta = 0.707;
            let th = bnt / (zeta + 1.0 / (4.0 * zeta));
            let den = 1.0 + 2.0 * zeta * th + th * th;
            let (kp, ki) = (4.0 * zeta * th / den, 4.0 * th * th / den);
            let e = i as f64 * q as f64;
            self.phase += kp * e;
            self.w_sym += ki * e;
            let lim = 2.0 * PI * (MAX_CFO_HZ + 500.0) / SYMBOL_RATE;
            self.w_sym = self.w_sym.clamp(-lim, lim);
            let nrm = (i * i + q * q) as f64 + 1e-9;
            self.lock_ema += 0.01 * ((i * i - q * q) as f64 / nrm - self.lock_ema);
            if !self.carrier_lock && self.lock_ema > 0.25 {
                self.carrier_lock = true;
                self.since_lock = 0.0;
                self.m2 = nrm;
                self.m4 = nrm * nrm;
            } else if self.carrier_lock && self.lock_ema < 0.10 {
                self.carrier_lock = false;
            }
        }
        let k = (self.sc as usize) & (RING - 1);
        self.soft[k] = i;
        self.hard[k] = (i > 0.0) as u8;
        self.sc += 1;
        let p2 = (i * i + q * q) as f64;
        self.m2 += (p2 - self.m2) / 1024.0;
        self.m4 += (p2 * p2 - self.m4) / 1024.0;
        if self.carrier_lock {
            let a = 2.0 * self.m2 * self.m2 - self.m4;
            let sig2 = 0.5 * (self.m2 - a.max(0.0).sqrt());
            let amp2 = self.m2 - 2.0 * sig2;
            if sig2 > 1e-6 && amp2 > 0.0 {
                self.esn0 = amp2 / (2.0 * sig2);
                self.have_snr = true;
            }
        }
        self.frame_sync();
    }

    fn uw_rows(&self, end: i64) -> [u8; ROWS] {
        let start = end - (FRAME_SYMS as i64 - 1);
        let mut d = [0u8; ROWS];
        for r in 0..ROWS {
            let p = start + (r * COLS) as i64;
            let h0 = self.hard[(p as usize) & (RING - 1)];
            let h1 = self.hard[((p + 1) as usize) & (RING - 1)];
            d[r] = (h0 != UW[r]) as u8 + (h1 != UW[r]) as u8;
        }
        d
    }

    fn uw_count(&self, end: i64, slip_ok: bool) -> (usize, bool, usize) {
        let d = self.uw_rows(end);
        if slip_ok {
            return code::uw_fit(&d);
        }
        let e: usize = d.iter().map(|&v| v as usize).sum();
        let rev = e > 64;
        (if rev { 128 - e } else { e }, rev, ROWS)
    }

    fn frame_sync(&mut self) {
        if self.sc < FRAME_SYMS as i64 {
            return;
        }
        let end = self.sc - 1;
        if !self.tracking {
            if !self.carrier_lock {
                return;
            }
            let (e, rev, slip) = self.uw_count(end, false);
            if e <= UW_TOLERANCE {
                self.tracking = true;
                self.misses = 0;
                self.decode_at(end, rev, slip, e);
                self.last_end = end;
                self.best_err = 999;
            }
            return;
        }
        let expect = self.last_end + FRAME_SYMS as i64;
        if end < expect - 4 {
            return;
        }
        if end <= expect + 4 {
            let (e, rev, slip) = self.uw_count(end, true);
            if e < self.best_err {
                self.best_err = e;
                self.best_end = end;
                self.best_rev = rev;
                self.best_slip = slip;
            }
            if end < expect + 4 {
                return;
            }
        }
        if self.best_err <= UW_TOLERANCE {
            let (be, br, bs, bv) = (self.best_end, self.best_rev, self.best_slip, self.best_err);
            self.decode_at(be, br, bs, bv);
            self.last_end = be;
            self.misses = 0;
        } else {
            self.last_end = expect;
            self.misses += 1;
            if self.misses >= 3 {
                self.tracking = false;
                self.frame_lock = false;
            }
        }
        self.best_err = 999;
    }

    fn decode_at(&mut self, end: i64, rev: bool, slip_row: usize, uw_err: usize) {
        let start = end - (FRAME_SYMS as i64 - 1);
        for i in 0..FRAME_SYMS {
            let flip = rev != (i / COLS >= slip_row);
            let v = self.soft[((start + i as i64) as usize) & (RING - 1)];
            self.frame_buf[i] = if flip { -v } else { v };
        }
        if slip_row < ROWS {
            self.stats.polarity_slips += 1;
        }
        let d = code::decode_frame(&self.frame_buf);
        self.stats.frames_found += 1;
        let n = self.stats.frames_found as f32;
        self.stats.uw_errors_avg = if n <= 1.0 {
            uw_err as f32
        } else {
            self.stats.uw_errors_avg + 0.2 * (uw_err as f32 - self.stats.uw_errors_avg)
        };
        self.stats.symbol_error_rate = d.symbol_errors as f32 / code::CODED_SYMS as f32;
        let (ok, done) = self.parser.parse_frame(&d.bytes);
        self.done.extend(done);
        if ok {
            self.stats.frames_ok += 1;
            self.consec_bad = 0;
            self.stats.frame_number = self.parser.ncs.frame_no;
            self.frame_lock = true;
        } else {
            self.stats.frames_bad += 1;
            self.consec_bad += 1;
            if self.consec_bad >= 3 {
                self.frame_lock = false;
            }
        }
    }

    /// Every quarter second of input: search again when the carrier never locked or was lost for good.
    pub fn tick(&mut self, dt: f64) {
        self.age_sec += dt;
        if self.acquired && !self.carrier_lock {
            self.since_lock += dt;
            if self.since_lock > 3.0 {
                self.acquired = false;
                self.w_sym = 0.0;
                self.phase = 0.0;
                self.acq_n = 0;
                self.long_search.clear();
                self.short_search.clear();
                self.tracking = false;
                self.frame_lock = false;
            }
        }
        if self.state() == 2 {
            self.since_good = 0.0;
        } else {
            self.since_good += dt;
        }
    }
}
