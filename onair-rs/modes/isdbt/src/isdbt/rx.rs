// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ISDB-T / ISDB-TSB receiver front end (port of `core/src/isdbt/isdbt_rx.cpp`): resampling to the IFFT rate
//! (with the clock tracking in its step), blind detection of the mode and guard interval from the cyclic prefix,
//! symbol timing and fractional carrier tracking, the TMCC search (whole-carrier offset, frame start and the layer
//! parameters, checked over every segment), the TMCC check of every frame, and the demodulator core.

use super::core::*;
use super::demod::{Demod, LayerPacket, LayerStats};
use super::resample::TrackingResampler;
use onair_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

type Cd = (f64, f64);

fn cmul_conj(a: Complex32, b: Complex32) -> Cd {
    let (ar, ai, br, bi) = (a.re as f64, a.im as f64, b.re as f64, b.im as f64);
    (ar * br + ai * bi, ai * br - ar * bi)
}

fn wrap(v: f64) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    v - v.round()
}

/// Search state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Searching,
    Hunting,
    Locked,
}

/// The receiver.
pub struct IsdbtRx {
    in_rate: f64,
    bw_set: u32,
    bw: u32,
    fs: f64,
    tsb: u8,
    tsb_auto: bool,
    want_tsb: u8,
    tried3: bool,
    resampler: TrackingResampler,
    rate_ok: bool,
    buf: Vec<Complex32>,
    base: i64,
    rs_out: Vec<Complex32>,
    searched_since: i64,
    width_fails: u32,
    state: State,
    gi: u8,
    mode: u8,
    n: usize,
    g: usize,
    k: usize,
    kc: usize,
    sym_start: f64,
    timing_acc: f64,
    eps_frac: f64,
    cum_step: i64,
    clock_mark_sym: u64,
    clock_mark_tau: f64,
    sro_ppm: f64,
    cfo_phase: f64,
    cfo_phase_w: i64,
    cfo_phase_valid: bool,
    int_shift: i64,
    back: usize,
    fft: Option<Arc<dyn Fft<f32>>>,
    scratch: Vec<Complex32>,
    fbuf: Vec<Complex32>,
    agree: (u32, u8, u8),
    abs_sym: u64,
    symbols: u64,
    r: i64,
    spec: Vec<Vec<Complex32>>,
    spec_base: u64,
    hunt_fails: u32,
    since_hunt: u32,
    tmcc_ok: bool,
    prm: Params,
    tmcc: Tmcc,
    tmcc_k: Vec<usize>,
    frame_start_abs: u64,
    prev_tmcc: Vec<Complex32>,
    tmcc_soft: Vec<f32>,
    tmcc_failures: u32,
    demod: Demod,
    y: Vec<Complex32>,
    /// Decoded packets (all layers, merged), taken by the caller.
    pub packets: Vec<LayerPacket>,
    /// Stream time covered by the symbols processed since the last `take_time`.
    stream_secs: f64,
    pub detect: u8,
    pub lock_events: u64,
}

impl IsdbtRx {
    /// `bw_mhz`: 6, 7, 8 or 0 (automatic: the widths are tried in turn). `tsb`: 0 ISDB-T, 1 or 3 segments of
    /// ISDB-TSB, 255 ISDB-TSB automatic (one segment first, three when the TMCC says so).
    pub fn new(in_rate: f64, bw_mhz: u32, tsb: u8) -> IsdbtRx {
        let mut r = IsdbtRx {
            in_rate,
            bw_set: 0,
            bw: 6,
            fs: SAMPLE_RATE,
            tsb: 0,
            tsb_auto: false,
            want_tsb: 0,
            tried3: false,
            resampler: TrackingResampler::default(),
            rate_ok: false,
            buf: Vec::new(),
            base: 0,
            rs_out: Vec::new(),
            searched_since: 0,
            width_fails: 0,
            state: State::Searching,
            gi: 0,
            mode: 0,
            n: 0,
            g: 0,
            k: 0,
            kc: 0,
            sym_start: 0.0,
            timing_acc: 0.0,
            eps_frac: 0.0,
            cum_step: 0,
            clock_mark_sym: 0,
            clock_mark_tau: 0.0,
            sro_ppm: 0.0,
            cfo_phase: 0.0,
            cfo_phase_w: 0,
            cfo_phase_valid: false,
            int_shift: 0,
            back: 0,
            fft: None,
            scratch: Vec::new(),
            fbuf: Vec::new(),
            agree: (0, 0, 0),
            abs_sym: 0,
            symbols: 0,
            r: 12,
            spec: Vec::new(),
            spec_base: 0,
            hunt_fails: 0,
            since_hunt: 0,
            tmcc_ok: false,
            prm: Params::default(),
            tmcc: Tmcc::default(),
            tmcc_k: Vec::new(),
            frame_start_abs: 0,
            prev_tmcc: Vec::new(),
            tmcc_soft: Vec::new(),
            tmcc_failures: 0,
            demod: Demod::new(),
            y: Vec::new(),
            packets: Vec::new(),
            stream_secs: 0.0,
            detect: 0,
            lock_events: 0,
        };
        r.configure(in_rate, bw_mhz, tsb);
        r
    }

    pub fn configure(&mut self, in_rate: f64, bw_mhz: u32, tsb: u8) {
        self.in_rate = in_rate;
        self.bw_set = if matches!(bw_mhz, 6..=8) { bw_mhz } else { 0 };
        self.tsb_auto = tsb == 255;
        self.tsb = match tsb {
            1 | 3 => tsb,
            255 => 1,
            _ => 0,
        };
        self.reset();
    }

    pub fn reset(&mut self) {
        self.state = State::Searching;
        self.agree = (0, 0, 0);
        self.abs_sym = 0;
        self.symbols = 0;
        self.spec.clear();
        self.hunt_fails = 0;
        self.since_hunt = 0;
        self.tmcc_ok = false;
        self.prev_tmcc.clear();
        self.tmcc_soft.clear();
        self.tmcc_failures = 0;
        self.sro_ppm = 0.0;
        self.want_tsb = 0;
        self.tried3 = false;
        self.detect = 0;
        self.searched_since = 0;
        self.width_fails = 0;
        if self.tsb_auto {
            self.tsb = 1;
        }
        let w = if self.bw_set != 0 { self.bw_set } else { 6 };
        self.set_width(w);
    }

    fn dec(&self) -> usize {
        tsb_decimation(self.tsb)
    }

    fn width_fits(&self, w: u32) -> bool {
        if self.tsb != 0 {
            self.in_rate >= occupied_hz(self.tsb, w) * 1.05
        } else {
            self.in_rate >= 6.0e6 * w as f64 / 6.0 * 0.95
        }
    }

    fn set_width(&mut self, w: u32) {
        self.bw = w;
        self.fs = sample_rate_for(w) / self.dec() as f64;
        self.rate_ok = self.width_fits(w) && self.resampler.configure(self.in_rate, self.fs);
        self.buf.clear();
        self.base = 0;
        self.spec.clear();
        self.restart_search();
    }

    fn restart_search(&mut self) {
        self.state = State::Searching;
        self.agree = (0, 0, 0);
        self.tmcc_ok = false;
        self.sym_start = 0.0;
        self.searched_since = 0;
        if self.detect > 1 {
            self.detect = 1;
        }
    }

    fn set_tsb(&mut self, t: u8) {
        self.tsb = t;
        let w = self.bw;
        self.set_width(w);
    }

    fn next_candidate(&mut self) {
        if self.tsb_auto && self.tsb == 3 {
            self.set_tsb(1);
            return;
        }
        if self.bw_set == 0 {
            let mut w = self.bw;
            for _ in 0..3 {
                w = match w {
                    6 => 8,
                    8 => 7,
                    _ => 6,
                };
                if self.width_fits(w) {
                    break;
                }
            }
            let w = if self.width_fits(w) { w } else { 6 };
            self.set_width(w);
            return;
        }
        self.restart_search();
    }

    pub fn state(&self) -> State {
        self.state
    }
    pub fn tmcc_ok(&self) -> bool {
        self.tmcc_ok
    }
    pub fn params(&self) -> &Params {
        &self.prm
    }
    pub fn tmcc(&self) -> &Tmcc {
        &self.tmcc
    }
    pub fn channel_width(&self) -> u32 {
        self.bw
    }
    pub fn tsb_segments(&self) -> u8 {
        self.tsb
    }
    pub fn mode_guard(&self) -> (u8, u8) {
        (self.mode, self.gi)
    }
    pub fn cfo_hz(&self) -> f64 {
        if self.n == 0 {
            return 0.0;
        }
        (self.eps_frac + self.int_shift as f64) * self.fs / self.n as f64
    }
    pub fn sro_ppm(&self) -> f64 {
        self.sro_ppm
    }
    pub fn snr_db(&self) -> f64 {
        self.demod.snr_db()
    }
    pub fn layer_stats(&self, i: usize) -> LayerStats {
        self.demod.layer_stats(i)
    }
    pub fn rate_ok(&self) -> bool {
        self.rate_ok
    }
    /// Stream seconds of the symbols processed since the last call.
    pub fn take_time(&mut self) -> f64 {
        std::mem::take(&mut self.stream_secs)
    }

    fn at(&self, i: i64) -> Complex32 {
        let k = i - self.base;
        if k >= 0 && (k as usize) < self.buf.len() {
            self.buf[k as usize]
        } else {
            Complex32::new(0.0, 0.0)
        }
    }

    fn end(&self) -> i64 {
        self.base + self.buf.len() as i64
    }

    /// Feeds input samples (at the rate given to `new`).
    pub fn feed(&mut self, x: &[Complex32]) {
        if !self.rate_ok || x.is_empty() {
            return;
        }
        let clean: Vec<Complex32>;
        let mut src = x;
        if x.iter().any(|v| !(v.re.is_finite() && v.im.is_finite())) {
            clean = x
                .iter()
                .map(|v| {
                    if v.re.is_finite() && v.im.is_finite() {
                        *v
                    } else {
                        Complex32::new(0.0, 0.0)
                    }
                })
                .collect();
            src = &clean[..];
        }
        self.rs_out.clear();
        self.resampler.process(src, &mut self.rs_out);
        self.buf.extend_from_slice(&self.rs_out);
        for _ in 0..100_000 {
            if self.state == State::Searching {
                let need = (6 * (8192 + 2048) + 8192 + 2048) / self.dec();
                if self.buf.len() < need {
                    break;
                }
                if !self.acquire() {
                    // the analysis window is the start of the buffer: move on by half of what it needs
                    let drop = (need / 2).min(self.buf.len());
                    self.buf.drain(..drop);
                    self.base += drop as i64;
                }
            } else {
                if !self.step() {
                    break;
                }
                if self.state == State::Searching {
                    continue;
                }
                let keep = self.sym_start.round() as i64 - 2 * (self.n + self.g) as i64 - 64;
                if keep - self.base > (1 << 20) {
                    let drop = (keep - self.base) as usize;
                    self.buf.drain(..drop);
                    self.base += drop as i64;
                }
            }
        }
        if !self.tmcc_ok {
            self.searched_since += x.len() as i64;
            if self.searched_since > (3.0 * self.in_rate) as i64 {
                self.next_candidate();
            }
        }
        // bounded memory whatever happens
        if self.buf.len() > (1 << 23) {
            let drop = self.buf.len() - (1 << 22);
            self.buf.drain(..drop);
            self.base += drop as i64;
        }
    }

    // ---- acquisition: mode and guard from the cyclic prefix
    fn acquire(&mut self) -> bool {
        struct Best {
            score: f64,
            m: u8,
            g: u8,
            pos: i64,
            corr: Cd,
        }
        let mut best = Best {
            score: 0.0,
            m: 0,
            g: 0,
            pos: 0,
            corr: (0.0, 0.0),
        };
        let dec = self.dec();
        let avail = self.buf.len();
        for m in 1..=3u8 {
            let n = fft_n(m) / dec;
            if (avail as f64) < 6.0 * (n + n / 4) as f64 + (n + n / 4) as f64 {
                continue;
            }
            let b = avail.min((if self.tsb != 0 { 32 } else { 8 }) * (n + n / 4) + n);
            let dn = b - n;
            let off = 0;
            let mut cum = vec![(0.0f64, 0.0f64); dn + 1];
            let mut en = vec![0.0f64; dn + 1];
            let (mut ar, mut ai, mut ea) = (0.0, 0.0, 0.0);
            for i in 0..dn {
                let a = self.buf[off + i];
                let c = self.buf[off + i + n];
                let (r, im) = cmul_conj(a, c);
                ar += r;
                ai += im;
                ea += 0.5 * (a.norm_sqr() + c.norm_sqr()) as f64;
                cum[i + 1] = (ar, ai);
                en[i + 1] = ea;
            }
            for g in 0..4u8 {
                let gg = guard_samples(m, g) / dec;
                let p = n + gg;
                if dn < gg || dn - gg < 3 * p {
                    continue;
                }
                let d = dn - gg;
                let mut f = vec![0.0f64; p];
                let mut fc = vec![(0.0f64, 0.0f64); p];
                let mut fe = vec![0.0f64; p];
                let mut cnt = vec![0u32; p];
                for i in 0..d {
                    let c = (cum[i + gg].0 - cum[i].0, cum[i + gg].1 - cum[i].1);
                    let e = en[i + gg] - en[i];
                    let r = if e > 1e-12 {
                        (c.0 * c.0 + c.1 * c.1).sqrt() / e
                    } else {
                        0.0
                    };
                    let j = i % p;
                    f[j] += r;
                    fc[j].0 += c.0;
                    fc[j].1 += c.1;
                    fe[j] += e;
                    cnt[j] += 1;
                }
                if self.tsb != 0 {
                    for j in 0..p {
                        f[j] = if fe[j] > 1e-12 {
                            (fc[j].0 * fc[j].0 + fc[j].1 * fc[j].1).sqrt() / fe[j] * cnt[j] as f64
                        } else {
                            0.0
                        };
                    }
                }
                let (mut mx, mut mean, mut arg) = (0.0, 0.0, 0);
                for j in 0..p {
                    if cnt[j] > 0 {
                        f[j] /= cnt[j] as f64;
                    }
                    mean += f[j];
                    if f[j] > mx {
                        mx = f[j];
                        arg = j;
                    }
                }
                mean /= p as f64;
                let ratio = if mean > 0.0 { mx / mean } else { 0.0 };
                let score = mx * ratio.min(12.0) / 12.0;
                if mx > 0.12 && ratio > 3.0 && score > best.score {
                    let c = cnt[arg].max(1) as f64;
                    best = Best {
                        score,
                        m,
                        g,
                        pos: self.base + off as i64 + arg as i64,
                        corr: (fc[arg].0 / c, fc[arg].1 / c),
                    };
                }
            }
        }
        if best.m == 0 {
            self.agree.0 = 0;
            return false;
        }
        self.detect = self.detect.max(1);
        if (best.m, best.g) == (self.agree.1, self.agree.2) {
            self.agree.0 += 1;
        } else {
            self.agree = (1, best.m, best.g);
        }
        if self.agree.0 < 2 {
            return false;
        }
        self.mode = best.m;
        self.gi = best.g;
        self.n = fft_n(self.mode) / dec;
        self.g = guard_samples(self.mode, self.gi) / dec;
        self.k = total_carriers(self.mode);
        self.kc = center_carrier(self.mode);
        let p = (self.n + self.g) as i64;
        let mut s = best.pos;
        while s < self.end() - 6 * p {
            s += p;
        }
        while s - p >= self.base + 16 {
            s -= p;
        }
        self.sym_start = s as f64;
        self.timing_acc = 0.0;
        self.cum_step = 0;
        self.clock_mark_sym = 0;
        self.cfo_phase = 0.0;
        self.cfo_phase_valid = false;
        self.eps_frac = -best.corr.1.atan2(best.corr.0) / (2.0 * PI);
        self.int_shift = 0;
        self.back = (self.g / 4).min(24);
        let fft = FftPlanner::new().plan_fft_forward(self.n);
        self.scratch = vec![Complex32::new(0.0, 0.0); fft.get_inplace_scratch_len()];
        self.fft = Some(fft);
        self.fbuf = vec![Complex32::new(0.0, 0.0); self.n];
        let spacing = self.fs / self.n as f64;
        self.r = ((60e3 / spacing).ceil() as i64).clamp(8, 80);
        self.spec.clear();
        self.spec_base = 0;
        self.hunt_fails = 0;
        self.since_hunt = 0;
        self.tmcc_ok = false;
        self.prev_tmcc.clear();
        self.tmcc_soft.clear();
        self.tmcc_failures = 0;
        self.abs_sym = 0;
        self.state = State::Hunting;
        true
    }

    fn transform(&mut self, s: i64) {
        let w = s + self.g as i64 - self.back as i64;
        let n = self.n;
        let eps = self.eps_frac
            + if self.state == State::Locked {
                self.int_shift as f64
            } else {
                0.0
            };
        if self.cfo_phase_valid {
            self.cfo_phase -= 2.0 * PI * eps * (w - self.cfo_phase_w) as f64 / n as f64;
        }
        self.cfo_phase_w = w;
        self.cfo_phase_valid = true;
        self.cfo_phase %= 2.0 * PI;
        let k = w - self.base;
        for i in 0..n {
            let j = k + i as i64;
            self.fbuf[i] = if j >= 0 && (j as usize) < self.buf.len() {
                self.buf[j as usize]
            } else {
                Complex32::new(0.0, 0.0)
            };
        }
        super::ofdm::rotate(&mut self.fbuf, self.cfo_phase, -2.0 * PI * eps / n as f64);
        if let Some(f) = &self.fft {
            f.process_with_scratch(&mut self.fbuf, &mut self.scratch);
        }
        // take the timing loop's whole-sample steps back out (a phase ramp across the carriers)
        if self.cum_step != 0 {
            let st = -2.0 * PI * (self.cum_step.rem_euclid(n as i64)) as f64 / n as f64;
            super::ofdm::rotate(&mut self.fbuf[..n / 2], 0.0, st);
            super::ofdm::rotate(&mut self.fbuf[n / 2..], -st * (n / 2) as f64, st);
        }
    }

    fn cp_track(&self, s: i64) -> (f64, f64) {
        let mut ms = [0f64; 13];
        let mut best = (-1.0, 0i64, (0.0, 0.0));
        let k0 = s - self.base;
        for d in -6i64..=6 {
            let (mut cr, mut ci) = (0.0, 0.0);
            let a0 = k0 + d;
            if a0 >= 0 && (a0 as usize) + self.g + self.n <= self.buf.len() {
                let a = &self.buf[a0 as usize..a0 as usize + self.g];
                let b = &self.buf[a0 as usize + self.n..a0 as usize + self.n + self.g];
                for (x, y) in a.iter().zip(b.iter()) {
                    cr += (x.re * y.re + x.im * y.im) as f64;
                    ci += (x.im * y.re - x.re * y.im) as f64;
                }
            } else {
                for i in 0..self.g as i64 {
                    let (r, im) = cmul_conj(self.at(s + d + i), self.at(s + d + i + self.n as i64));
                    cr += r;
                    ci += im;
                }
            }
            let m = (cr * cr + ci * ci).sqrt();
            ms[(d + 6) as usize] = m;
            if m > best.0 {
                best = (m, d, (cr, ci));
            }
        }
        let mut frac = 0.0;
        let bd = best.1;
        if bd > -6 && bd < 6 {
            let a = ms[(bd + 5) as usize];
            let b = ms[(bd + 6) as usize];
            let c = ms[(bd + 7) as usize];
            let den = a - 2.0 * b + c;
            if den < 0.0 {
                frac = 0.5 * (a - c) / den;
            }
        }
        (bd as f64 + frac, -best.2.1.atan2(best.2.0) / (2.0 * PI))
    }

    fn track_clock(&mut self) {
        let tau = self.cum_step as f64 + self.timing_acc;
        if self.clock_mark_sym == 0 || self.symbols < self.clock_mark_sym {
            self.clock_mark_sym = self.symbols + 1;
            self.clock_mark_tau = tau;
            return;
        }
        let span = self.symbols - (self.clock_mark_sym - 1);
        if span < 200 || (tau - self.clock_mark_tau).abs() < 8.0 {
            return;
        }
        let eps = (tau - self.clock_mark_tau) / (span as f64 * (self.n + self.g) as f64);
        let adj = eps.clamp(-2e-4, 2e-4) * 0.8;
        self.resampler.scale_step(1.0 + adj);
        self.sro_ppm += adj * 1e6;
        self.clock_mark_sym = self.symbols + 1;
        self.clock_mark_tau = tau;
    }

    fn step(&mut self) -> bool {
        let p = (self.n + self.g) as i64;
        let s = self.sym_start.round() as i64;
        if s + p + self.n as i64 + 32 > self.end() {
            return false;
        }
        if s - 16 < self.base {
            self.sym_start += p as f64;
            return true;
        }
        let (terr, eraw) = self.cp_track(s);
        self.timing_acc += 0.08 * terr;
        let mut step_now = 0;
        if self.timing_acc.abs() >= 1.0 {
            let st = self.timing_acc.round();
            self.sym_start += st;
            self.timing_acc -= st;
            step_now = st as i64;
        }
        let d = wrap(eraw - self.eps_frac);
        self.eps_frac += 0.15 * d;
        if self.eps_frac > 0.5 || self.eps_frac < -0.5 {
            let st = if self.eps_frac > 0.0 { 1.0 } else { -1.0 };
            self.eps_frac -= st;
            if self.state == State::Locked {
                self.int_shift += st as i64;
            }
        }
        self.transform(s);
        self.cum_step += step_now;
        self.track_clock();
        self.sym_start += p as f64;
        if self.state == State::Hunting {
            self.hunt_store();
        } else {
            self.process_locked();
        }
        self.abs_sym += 1;
        self.symbols += 1;
        true
    }

    fn bin_of(&self, k: i64) -> usize {
        (k - self.kc as i64).rem_euclid(self.n as i64) as usize
    }

    // ---- TMCC search
    fn hunt_store(&mut self) {
        let r = self.r;
        let w: Vec<Complex32> = (0..self.k as i64 + 2 * r)
            .map(|j| self.fbuf[self.bin_of(j - r)])
            .collect();
        if self.spec.is_empty() {
            self.spec_base = self.abs_sym;
        }
        self.spec.push(w);
        self.since_hunt += 1;
        if self.spec.len() >= 2 * SYMBOLS_PER_FRAME + 16 && self.since_hunt >= 100 {
            self.since_hunt = 0;
            if self.hunt() {
                self.state = State::Locked;
                self.lock_events += 1;
                self.spec = Vec::new();
            } else if self.want_tsb != 0 {
                let w = self.want_tsb;
                self.want_tsb = 0;
                self.tried3 = true;
                self.spec.clear();
                self.set_tsb(w);
            } else {
                self.hunt_fails += 1;
                if self.hunt_fails >= 8 {
                    self.spec.clear();
                    self.detect = 1;
                    self.next_candidate();
                    return;
                }
                self.spec.drain(..100);
                self.spec_base += 100;
            }
        }
    }

    fn unturn(&self, s: i64) -> Complex32 {
        let th = 2.0 * PI * s as f64 * self.g as f64 / self.n as f64;
        Complex32::new(th.cos() as f32, -th.sin() as f32)
    }

    fn hunt(&mut self) -> bool {
        let h = self.spec.len();
        let r = self.r;
        let mut b = vec![0f32; h];
        for s in -r..=r {
            let un = self.unturn(s);
            for pos in first_position(self.tsb)..=last_position(self.tsb) {
                for diff in [true, false] {
                    let ks = tmcc_carriers(self.mode, pos, diff);
                    b[0] = 0.0;
                    for nn in 1..h {
                        let (mut num, mut den) = (0.0f64, 0.0f64);
                        for &k in &ks {
                            let j = (k as i64 + s + r) as usize;
                            let a = self.spec[nn][j];
                            let c = self.spec[nn - 1][j];
                            num += (a * c.conj() * un).re as f64;
                            den += (a.norm() * c.norm()) as f64;
                        }
                        b[nn] = if den > 0.0 { (-num / den) as f32 } else { 0.0 };
                    }
                    if self.try_decode(&b, s, pos, diff) {
                        return true;
                    }
                    if self.want_tsb != 0 {
                        return false;
                    }
                }
            }
        }
        false
    }

    fn all_segments_agree(
        &self,
        s: i64,
        f: usize,
        info: &[u8; TMCC_INFO_BITS],
        even: bool,
        q: &Params,
    ) -> bool {
        let Some(seg) = segment_layout(q) else {
            return false;
        };
        let un = self.unturn(s);
        let exp = [
            tmcc_frame_bits(info, even, true),
            tmcc_frame_bits(info, even, false),
        ];
        let r = self.r;
        let (mut used, mut c, mut mag) = (0, 0.0f64, 0.0f64);
        for pos in 0..SEGMENTS {
            let sn = SEGMENT_AT_POSITION[pos];
            if seg[sn].layer.is_none() {
                continue;
            }
            used += 1;
            let ks = tmcc_carriers(self.mode, pos, seg[sn].diff);
            let e = &exp[if seg[sn].diff { 0 } else { 1 }];
            for i in 1..SYMBOLS_PER_FRAME {
                let nn = f + i;
                if nn >= self.spec.len() {
                    break;
                }
                for &k in &ks {
                    let j = k as i64 + s + r;
                    if j < 0 || j as usize >= self.spec[nn].len() {
                        continue;
                    }
                    let a = self.spec[nn][j as usize];
                    let cc = self.spec[nn - 1][j as usize];
                    let num = (a * cc.conj() * un).re as f64;
                    c += -num * if e[i] != 0 { 1.0 } else { -1.0 };
                    mag += (a.norm() * cc.norm()) as f64;
                }
            }
        }
        used > 0 && mag > 0.0 && c / mag > 0.3
    }

    fn base_params(&self) -> Params {
        Params {
            mode: self.mode,
            guard: self.gi,
            bw_mhz: self.bw,
            tsb: self.tsb,
            ..Params::default()
        }
    }

    fn try_decode(&mut self, b: &[f32], s: i64, pos: usize, diff: bool) -> bool {
        let h = b.len();
        for f in 0..SYMBOLS_PER_FRAME {
            if f + SYMBOLS_PER_FRAME > h {
                break;
            }
            let (mut c, mut mag) = (0.0f64, 0.0f64);
            for i in 0..16 {
                let v = b[f + 1 + i] as f64;
                c += v * if TMCC_SYNC0[i] != 0 { 1.0 } else { -1.0 };
                mag += v.abs();
            }
            if mag < 1e-6 || c.abs() / mag < 0.55 {
                continue;
            }
            let even = c > 0.0;
            let ty: f32 = b[f + 17..f + 20].iter().sum();
            if (ty > 0.0) != diff {
                continue;
            }
            let mut w = [0u8; 184];
            let mut rel = [0f32; 184];
            for i in 0..184 {
                let v = b[f + 20 + i];
                w[i] = (v > 0.0) as u8;
                rel[i] = v.abs();
            }
            if !tmcc_correct(&mut w, &rel) {
                continue;
            }
            let t = tmcc_unpack(&w[..TMCC_INFO_BITS]);
            let Some(q) = params_from_tmcc(&t, &self.base_params()) else {
                continue;
            };
            if self.tsb_auto
                && self.tsb == 1
                && !self.tried3
                && t.sys_id == 1
                && self.in_rate >= occupied_hz(3, self.bw) * 1.05
            {
                let total: u32 = t
                    .cur
                    .iter()
                    .filter(|l| (1..=13).contains(&l.segments))
                    .map(|l| l.segments as u32)
                    .sum();
                if total == 3 {
                    self.want_tsb = 3;
                    return false;
                }
            }
            let mut info = [0u8; TMCC_INFO_BITS];
            info.copy_from_slice(&w[..TMCC_INFO_BITS]);
            if !self.all_segments_agree(s, f, &info, even, &q) {
                continue;
            }
            self.int_shift = s;
            self.tmcc_k = tmcc_carriers(self.mode, pos, diff);
            self.tmcc = t;
            self.prm = q;
            self.tmcc_ok = true;
            self.frame_start_abs = self.spec_base + f as u64;
            self.tmcc_failures = 0;
            self.demod.configure(&q);
            self.demod
                .set_delay_centre(self.back as f64 + self.g as f64 / 2.0);
            self.demod.set_tmcc_info(&info);
            self.prev_tmcc.clear();
            self.tmcc_soft.clear();
            self.detect = 2;
            return true;
        }
        false
    }

    // ---- locked
    fn process_locked(&mut self) {
        self.y.clear();
        self.y.resize(self.k, Complex32::new(0.0, 0.0));
        let (k0, k1) = if self.tsb != 0 {
            (
                first_position(self.tsb) * carriers_per_segment(self.mode),
                edge_carrier(self.mode, self.tsb),
            )
        } else {
            (0, self.k - 1)
        };
        for k in k0..=k1.min(self.k - 1) {
            self.y[k] = self.fbuf[self.bin_of(k as i64)];
        }
        let sym = ((self.abs_sym - self.frame_start_abs) % SYMBOLS_PER_FRAME as u64) as usize;
        let y = std::mem::take(&mut self.y);
        self.demod.push_symbol(&y, sym);
        self.y = y;
        let yc = self.demod.corrected();
        let mut soft = 0f32;
        if !self.prev_tmcc.is_empty() && yc.len() == self.k {
            let (mut num, mut den) = (0.0f64, 0.0f64);
            for (j, &k) in self.tmcc_k.iter().enumerate() {
                let a = yc[k];
                let c = self.prev_tmcc[j];
                num += (a * c.conj()).re as f64;
                den += (a.norm() * c.norm()) as f64;
            }
            soft = if den > 0.0 { (-num / den) as f32 } else { 0.0 };
        }
        if yc.len() == self.k {
            self.prev_tmcc = self.tmcc_k.iter().map(|&k| yc[k]).collect();
        }
        if sym == 0 {
            self.tmcc_soft.clear();
        }
        self.tmcc_soft.push(soft);
        self.stream_secs += (self.n + self.g) as f64 / self.fs;
        let before = self.packets.len();
        self.demod.take_merged(&mut self.packets);
        if self.packets.len() > before {
            self.detect = 3;
        }
        if self.packets.len() > 200_000 {
            let cut = self.packets.len() - 100_000;
            self.packets.drain(..cut);
        }
        if sym == SYMBOLS_PER_FRAME - 1 {
            self.verify_frame();
        }
    }

    fn verify_frame(&mut self) {
        if self.tmcc_soft.len() != SYMBOLS_PER_FRAME {
            return;
        }
        let b = &self.tmcc_soft;
        let (mut c, mut mag) = (0.0f64, 0.0f64);
        for i in 0..16 {
            let v = b[1 + i] as f64;
            c += v * if TMCC_SYNC0[i] != 0 { 1.0 } else { -1.0 };
            mag += v.abs();
        }
        let mut ok = false;
        if mag > 1e-6 && c.abs() / mag > 0.4 {
            let mut w = [0u8; 184];
            let mut rel = [0f32; 184];
            for i in 0..184 {
                let v = b[20 + i];
                w[i] = (v > 0.0) as u8;
                rel[i] = v.abs();
            }
            if tmcc_correct(&mut w, &rel) {
                let t = tmcc_unpack(&w[..TMCC_INFO_BITS]);
                if let Some(q) = params_from_tmcc(&t, &self.base_params()) {
                    ok = true;
                    self.tmcc = t;
                    if !q.same(&self.prm) {
                        self.prm = q;
                        self.demod.configure(&q);
                        self.demod
                            .set_delay_centre(self.back as f64 + self.g as f64 / 2.0);
                    }
                    let mut info = [0u8; TMCC_INFO_BITS];
                    info.copy_from_slice(&w[..TMCC_INFO_BITS]);
                    self.demod.set_tmcc_info(&info);
                }
            }
        }
        if ok {
            self.tmcc_failures = 0;
        } else {
            self.tmcc_failures += 1;
            if self.tmcc_failures >= 4 {
                self.state = State::Searching;
                self.detect = 1;
                self.agree = (0, 0, 0);
                self.tmcc_ok = false;
            }
        }
    }
}
