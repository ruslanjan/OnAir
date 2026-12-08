// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The 8-VSB demodulator: pilot search in an averaged spectrum, matched filter and resampler to 2 samples per symbol,
//! pilot carrier loop, DC and gain, segment sync search and symbol clock, field sync, the per-field equaliser and the
//! field decoder. It turns complex samples (the 6 MHz channel centred on 0 Hz) into transport packets.

use crate::eq::{self, Taps, View};
use crate::fec::{
    DATA_SEGS, FIELD_SEGS, FIELD_SYMS, FieldDecoder, FieldStats, PN63, PN511, SEG_SYMS,
    SYMBOL_RATE, TS_BYTES, field_sync_levels, level_of,
};
use crate::modulator::rrc_value;
use onair_core::Complex32;
use rustfft::{FftPlanner, num_complex::Complex};
use std::f64::consts::PI;

/// The pilot relative to the channel centre.
pub const PILOT_HZ: f64 = -(3.0e6 - 0.309_440_559e6);
const SEG_SAMPLES: usize = 2 * SEG_SYMS;
const NPH: usize = 128;
const INTERP_J: usize = 8;
const INTERP_PH: usize = 64;
/// Segments of the wide symbol clock loop after the segment sync is found.
const FAST_SEGS: u64 = 300;

/// Receiver figures (what the C++ screen shows).
#[derive(Clone, Debug, Default)]
pub struct Telemetry {
    pub pilot: bool,
    pub seg_sync: bool,
    pub field_sync: bool,
    pub eq_trained: bool,
    pub ts_ok: bool,
    pub field_parity: u8,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub snr_db: f64,
    pub data_snr_db: f64,
    pub pilot_db: f64,
    pub sync_quality: f64,
    pub fields: u64,
    pub segments: u64,
    pub rs_clean: u64,
    pub rs_corrected: u64,
    pub rs_failed: u64,
    pub field_sync_misses: u64,
    pub lock_losses: u64,
    pub seg_error_rate: f64,
    pub mirrored: bool,
    pub eq_taps: Vec<f32>,
    pub eq_cursor: usize,
    pub dfe: bool,
    pub levels: Vec<f32>,
}

pub struct Demod {
    fin: f64,
    fs2: f64,
    ok: bool,
    // pilot search
    acq_done: bool,
    acq_pilot: bool,
    mirror: bool,
    acq_buf: Vec<Complex32>,
    shift_hz: f64,
    mix_phase: f64,
    no_lock_samples: u64,
    weak_scale: f32,
    // matched filter + resampler
    j: usize,
    taps: Vec<f32>,
    in_re: Vec<f32>,
    in_im: Vec<f32>,
    in_base: i64,
    pos: f64,
    step: f64,
    // pilot loop
    omega: f64,
    omega0: f64,
    ph: Complex32,
    rot: Complex32,
    pf: Complex32,
    pfa_acq: f32,
    pfa_trk: f32,
    tracking: bool,
    good_run: u64,
    bad_run: u64,
    pll_cnt: u32,
    renorm: u32,
    dc: f64,
    pw: f64,
    dc_init: bool,
    pilot_rel: f32,
    pilot_lock: bool,
    // symbol clock
    d: Vec<f32>,
    d_base: u64,
    acc_idx: u64,
    acc: Vec<f32>,
    last_search: u64,
    last_peak: i64,
    peak_run: u32,
    seg: bool,
    tau: f64,
    rate: f64,
    rr: f64,
    tau_sync: [f64; 4],
    seg_pos: usize,
    seg_syms: Vec<f32>,
    low_q: u32,
    sync_q: f64,
    interp: Vec<f32>,
    search_mags: Vec<f32>,
    // fields
    raw: Vec<f32>,
    raw_base: u64,
    seg_abs: u64,
    field_lock: bool,
    fs_misses: u32,
    last_fs_seg: i64,
    last_fs_parity: u8,
    pending_start: i64,
    pending_parity: u8,
    next_fs: i64,
    next_parity: u8,
    // field decoding
    dec: FieldDecoder,
    eq_last: Taps,
    clean_fields: u32,
    reuse_tick: u32,
    prev_s: Vec<f32>,
    prev_base: i64,
    prev_f0: i64,
    prev_lv: Vec<f32>,
    prev_y: Vec<f32>,
    have_prev: bool,
    gain_corr: f64,
    snr_avg: f64,
    data_snr_avg: f64,
    ts_flow: u32,
    /// Telemetry, updated as the signal goes.
    pub tel: Telemetry,
}

impl Demod {
    /// `rate`: complex input rate, at least 6.5 Msps.
    pub fn new(rate: f64) -> Self {
        let fs2 = 2.0 * SYMBOL_RATE;
        let fin = if rate.is_finite() { rate } else { 0.0 };
        let ok = (6.5e6..=4.0 * fs2).contains(&fin);
        let mut d = Demod {
            fin,
            fs2,
            ok,
            acq_done: false,
            acq_pilot: false,
            mirror: false,
            acq_buf: Vec::new(),
            shift_hz: 0.0,
            mix_phase: 0.0,
            no_lock_samples: 0,
            weak_scale: 1.0,
            j: 0,
            taps: Vec::new(),
            in_re: Vec::new(),
            in_im: Vec::new(),
            in_base: 0,
            pos: 0.0,
            step: if ok { fin / fs2 } else { 1.0 },
            omega: 0.0,
            omega0: 0.0,
            ph: Complex32::new(1.0, 0.0),
            rot: Complex32::new(1.0, 0.0),
            pf: Complex32::new(0.0, 0.0),
            pfa_acq: (1.0 - (-1.0 / (fs2 * 5e-6)).exp()) as f32,
            pfa_trk: (1.0 - (-1.0 / (fs2 * 40e-6)).exp()) as f32,
            tracking: false,
            good_run: 0,
            bad_run: 0,
            pll_cnt: 0,
            renorm: 0,
            dc: 0.0,
            pw: 0.0,
            dc_init: false,
            pilot_rel: 0.0,
            pilot_lock: false,
            d: Vec::new(),
            d_base: 0,
            acc_idx: 0,
            acc: vec![0.0; SEG_SAMPLES],
            last_search: 0,
            last_peak: -1,
            peak_run: 0,
            seg: false,
            tau: 0.0,
            rate: 2.0,
            rr: 0.0,
            tau_sync: [0.0; 4],
            seg_pos: 0,
            seg_syms: Vec::with_capacity(SEG_SYMS),
            low_q: 0,
            sync_q: 0.0,
            interp: Vec::new(),
            search_mags: Vec::new(),
            raw: Vec::new(),
            raw_base: 0,
            seg_abs: 0,
            field_lock: false,
            fs_misses: 0,
            last_fs_seg: -1,
            last_fs_parity: 0,
            pending_start: -1,
            pending_parity: 1,
            next_fs: -1,
            next_parity: 1,
            dec: FieldDecoder::new(),
            eq_last: Taps::default(),
            clean_fields: 0,
            reuse_tick: 0,
            prev_s: Vec::new(),
            prev_base: 0,
            prev_f0: 0,
            prev_lv: Vec::new(),
            prev_y: Vec::new(),
            have_prev: false,
            gain_corr: 1.0,
            snr_avg: 0.0,
            data_snr_avg: 0.0,
            ts_flow: 0,
            tel: Telemetry::default(),
        };
        if ok {
            d.configure();
        }
        d
    }

    pub fn rate_ok(&self) -> bool {
        self.ok
    }

    fn configure(&mut self) {
        let fin = self.fin;
        self.j = (2.4e-6 * fin).ceil() as usize + 2;
        let j = self.j;
        self.taps = vec![0.0; NPH * 2 * j];
        let rb = SYMBOL_RATE / 2.0;
        for p in 0..NPH {
            let mu = p as f64 / NPH as f64;
            for jj in 0..2 * j {
                let x = mu - (jj as f64 - (j as f64 - 1.0));
                let win = (0.5 * PI * x / (j as f64 + 0.5)).cos();
                self.taps[p * 2 * j + jj] = (rb / fin * rrc_value(x / fin) * win * win) as f32;
            }
        }
        self.interp = vec![0.0; INTERP_PH * 2 * INTERP_J];
        for p in 0..INTERP_PH {
            let mu = p as f64 / INTERP_PH as f64;
            let row = &mut self.interp[p * 2 * INTERP_J..(p + 1) * 2 * INTERP_J];
            let mut sum = 0.0;
            for (jj, r) in row.iter_mut().enumerate() {
                let x = jj as f64 - (INTERP_J as f64 - 1.0) - mu;
                let s = if x == 0.0 {
                    1.0
                } else {
                    (PI * x * 0.92).sin() / (PI * x * 0.92)
                };
                let w = 0.5 + 0.5 * (PI * x / (INTERP_J as f64 + 0.5)).cos();
                *r = (s * w) as f32;
                sum += s * w;
            }
            for r in row.iter_mut() {
                *r /= sum as f32;
            }
        }
        self.reset_acq();
        self.reset();
    }

    fn reset_acq(&mut self) {
        self.weak_scale = 1.0;
        self.acq_done = false;
        self.acq_pilot = false;
        self.mirror = false;
        self.acq_buf.clear();
        self.shift_hz = 0.0;
        self.mix_phase = 0.0;
        self.no_lock_samples = 0;
    }

    /// Forget everything (a retune).
    pub fn full_reset(&mut self) {
        if self.ok {
            self.reset_acq();
            self.reset();
            self.eq_last = Taps::default();
            self.snr_avg = 0.0;
            self.data_snr_avg = 0.0;
            self.tel = Telemetry::default();
        }
    }

    fn reset(&mut self) {
        self.in_re.clear();
        self.in_im.clear();
        self.in_base = 0;
        self.pos = self.j as f64;
        self.omega0 = 2.0 * PI * PILOT_HZ / self.fs2;
        self.omega = self.omega0;
        self.ph = Complex32::new(1.0, 0.0);
        self.rot = expj(-self.omega);
        self.pf = Complex32::new(0.0, 0.0);
        self.tracking = false;
        self.good_run = 0;
        self.bad_run = 0;
        self.pll_cnt = 0;
        self.dc_init = false;
        self.dc = 0.0;
        self.pw = 0.0;
        self.pilot_lock = false;
        self.pilot_rel = 0.0;
        self.d.clear();
        self.d_base = 0;
        self.acc_idx = 0;
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.last_search = 0;
        self.last_peak = -1;
        self.peak_run = 0;
        self.seg = false;
        self.tau = 0.0;
        self.rate = 2.0;
        self.rr = 0.0;
        self.seg_pos = 0;
        self.seg_syms.clear();
        self.low_q = 0;
        self.sync_q = 0.0;
        self.raw.clear();
        self.raw_base = 0;
        self.seg_abs = 0;
        self.gain_corr = 1.0;
        self.field_lock = false;
        self.fs_misses = 0;
        self.last_fs_seg = -1;
        self.pending_start = -1;
        self.decoder_reset();
    }

    fn decoder_reset(&mut self) {
        self.dec.reset();
        self.clean_fields = 0;
        self.have_prev = false;
        self.ts_flow = 0;
    }

    /// Pilot search: the pilot line in an averaged spectrum of the whole band (also mirrored, for swapped I and Q).
    fn acquire_pilot(&mut self) {
        let fin = self.fin;
        let mut lg = 8;
        while ((1usize << lg) as f64) < fin / 1000.0 {
            lg += 1;
        }
        let n = 1usize << lg;
        let m = self.acq_buf.len() / n;
        let fft = FftPlanner::<f32>::new().plan_fft_forward(n);
        let win: Vec<f32> = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        let mut p = vec![0f64; n];
        let mut buf = vec![Complex::new(0f32, 0.0); n];
        for b in 0..m {
            for i in 0..n {
                let v = self.acq_buf[b * n + i];
                buf[i] = Complex::new(v.re * win[i], v.im * win[i]);
            }
            fft.process(&mut buf);
            for k in 0..n {
                p[(k + n / 2) % n] += buf[k].norm_sqr() as f64;
            }
        }
        self.acq_buf = Vec::new();
        self.acq_done = true;
        let pm: Vec<f64> = (0..n).map(|i| p[(n - i) % n]).collect();
        let bin = fin / n as f64;
        let idx = |f: f64| (f / bin).round() as i64 + n as i64 / 2;
        let mut best: Option<(usize, bool, f64)> = None;
        let mut nb: Vec<f64> = Vec::new();
        for mirror in [false, true] {
            if best.is_some() {
                break;
            }
            let q = if mirror { &pm } else { &p };
            let mut cum = vec![0f64; n + 1];
            for i in 0..n {
                cum[i + 1] = cum[i] + q[i];
            }
            let mean_p = |a: i64, b: i64| {
                let (a, b) = (a.max(0), b.min(n as i64));
                if b > a {
                    (cum[b as usize] - cum[a as usize]) / (b - a) as f64
                } else {
                    -1.0
                }
            };
            let lo = idx(-fin / 2.0 + 0.1e6).max(3);
            let hi = idx(fin / 2.0 - 5.45e6).min(n as i64 - 45);
            let mut i = lo;
            while i <= hi {
                let iu = i as usize;
                let skip = (i - n as i64 / 2).abs() <= 3 || q[iu] < q[iu - 1] || q[iu] < q[iu + 1];
                if !skip {
                    nb.clear();
                    nb.extend_from_slice(&q[iu + 6..iu + 41]);
                    nb.sort_by(f64::total_cmp);
                    let med = nb[nb.len() / 2];
                    let score = if med > 0.0 { q[iu] / med } else { 0.0 };
                    if score >= 4.0 && best.is_none_or(|b| score > b.2) {
                        let f = (i - n as i64 / 2) as f64 * bin;
                        let inside = mean_p(idx(f + 0.5e6), idx(f + 5.0e6));
                        let below = mean_p(idx(f - 0.6e6), idx(f - 0.35e6));
                        if inside > 0.0
                            && !(below >= 0.0 && inside < 2.0 * below)
                            && q[iu] >= 3.0 * inside
                        {
                            best = Some((iu, mirror, score));
                        }
                    }
                }
                i += 1;
            }
        }
        let Some((b, mirror, _)) = best else {
            return;
        };
        let q = if mirror { &pm } else { &p };
        let (a, bb, c) = (
            q[b - 1].max(1e-30).ln(),
            q[b].max(1e-30).ln(),
            q[b + 1].max(1e-30).ln(),
        );
        let den = a - 2.0 * bb + c;
        let delta = if den < 0.0 {
            (0.5 * (a - c) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let fp = ((b as f64 - (n / 2) as f64) + delta) * bin;
        let mut line: f64 = (-2..=2).map(|k: i64| q[(b as i64 + k) as usize]).sum();
        nb.clear();
        nb.extend_from_slice(&q[b + 6..b + 41]);
        nb.sort_by(f64::total_cmp);
        line -= 5.0 * nb[nb.len() / 2];
        let total: f64 = q.iter().sum();
        let level = (line.max(0.0) / total.max(1e-30)).sqrt();
        let new_shift = fp - PILOT_HZ;
        self.weak_scale = (level / 0.25).powi(2).clamp(0.08, 1.0) as f32;
        let restart =
            !self.acq_pilot || (new_shift - self.shift_hz).abs() > 1000.0 || mirror != self.mirror;
        self.acq_pilot = true;
        if restart {
            self.shift_hz = new_shift;
            self.mix_phase = 0.0;
            self.mirror = mirror;
            self.reset();
            self.tracking = true; // known to a fraction of a kHz: start with the narrow loop
        }
    }

    /// Feed samples; decoded packets (with their Reed-Solomon result) are appended to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<([u8; TS_BYTES], bool)>) {
        if !self.ok || x.is_empty() {
            return;
        }
        let mut input: Vec<Complex32>;
        if !self.acq_done {
            self.acq_buf.extend_from_slice(x);
            let mut lg = 8;
            while ((1usize << lg) as f64) < self.fin / 1000.0 {
                lg += 1;
            }
            if self.acq_buf.len() < (1usize << lg) * 24 {
                return;
            }
            input = std::mem::take(&mut self.acq_buf);
            let keep = input.clone();
            self.acq_buf = keep;
            self.acquire_pilot();
        } else {
            input = x.to_vec();
        }
        if self.field_lock || self.pilot_lock {
            self.no_lock_samples = 0;
        } else {
            self.no_lock_samples += input.len() as u64;
            if self.no_lock_samples as f64 > 0.5 * self.fin {
                self.no_lock_samples = 0;
                self.acq_done = false;
            }
        }
        // mirror and mix to the channel centre, into split rows
        let sgn = if self.mirror { -1.0 } else { 1.0 };
        let w = -2.0 * PI * self.shift_hz / self.fin;
        self.in_re.reserve(input.len());
        self.in_im.reserve(input.len());
        for (i, v) in input.iter_mut().enumerate() {
            let mut z = Complex32::new(v.re, sgn * v.im);
            if self.shift_hz != 0.0 {
                if i % 1024 == 0 {
                    self.mix_phase %= 2.0 * PI;
                }
                z *= expj(self.mix_phase);
                self.mix_phase += w;
            }
            self.in_re.push(z.re);
            self.in_im.push(z.im);
        }
        // matched filter and resampler to 2 samples per symbol
        let j = self.j as i64;
        let room = (self.in_base + self.in_re.len() as i64) as f64 - j as f64 - 2.0 - self.pos;
        let n_out = if room > 0.0 {
            (room / self.step).ceil() as usize
        } else {
            0
        };
        let mut dchunk = Vec::with_capacity(n_out);
        let t2 = 2 * self.j;
        for _ in 0..n_out {
            let mut i0 = self.pos.floor() as i64;
            let mut phi = ((self.pos - i0 as f64) * NPH as f64 + 0.5) as usize;
            if phi >= NPH {
                phi = 0;
                i0 += 1;
            }
            let tp = &self.taps[phi * t2..(phi + 1) * t2];
            let b0 = (i0 - self.in_base - j + 1).max(0) as usize;
            let (mut sr, mut si) = ([0f32; 8], [0f32; 8]);
            if b0 + t2 <= self.in_re.len() {
                let pr = &self.in_re[b0..b0 + t2];
                let pi = &self.in_im[b0..b0 + t2];
                let mut it = tp
                    .chunks_exact(8)
                    .zip(pr.chunks_exact(8).zip(pi.chunks_exact(8)));
                for (t, (r, m)) in &mut it {
                    for u in 0..8 {
                        sr[u] += r[u] * t[u];
                        si[u] += m[u] * t[u];
                    }
                }
                let rest = t2 / 8 * 8;
                for k in rest..t2 {
                    sr[0] += pr[k] * tp[k];
                    si[0] += pi[k] * tp[k];
                }
            }
            let hs =
                |a: [f32; 8]| ((a[0] + a[4]) + (a[1] + a[5])) + ((a[2] + a[6]) + (a[3] + a[7]));
            let z = Complex32::new(hs(sr), hs(si));
            self.pos += self.step;
            dchunk.push(self.pll_step(z));
        }
        let keep_from = self.pos.floor() as i64 - j - 1;
        if keep_from > self.in_base {
            let drop = ((keep_from - self.in_base) as usize).min(self.in_re.len());
            self.in_re.drain(..drop);
            self.in_im.drain(..drop);
            self.in_base += drop as i64;
        }
        if dchunk.is_empty() {
            return;
        }
        // DC (the pilot) and gain
        if !self.dc_init {
            let m = dchunk.iter().map(|&v| v as f64).sum::<f64>() / dchunk.len() as f64;
            let p =
                dchunk.iter().map(|&v| (v as f64 - m).powi(2)).sum::<f64>() / dchunk.len() as f64;
            self.dc = m;
            self.pw = p;
            self.dc_init = true;
        }
        let a = 4e-7;
        for ch in dchunk.chunks_mut(64) {
            let dcf = self.dc as f32;
            let g = (4.58 / self.pw.max(1e-12).sqrt()) as f32;
            let (mut sum, mut sumsq) = (0f64, 0f64);
            for v in ch.iter_mut() {
                let c = *v - dcf;
                sum += *v as f64;
                sumsq += (c * c) as f64;
                *v = c * g;
            }
            let n = ch.len() as f64;
            self.dc += a * (sum - n * self.dc);
            self.pw += a * (sumsq - n * self.pw);
        }
        // pilot lock: the filtered carrier on the real axis and strong enough; the loop is narrowed once it holds
        {
            let lvl = self.pw.max(1e-12).sqrt();
            self.pilot_rel = (self.pf.re as f64 / lvl) as f32;
            let lim = if self.tracking { 0.35 } else { 0.5 };
            let good = self.pf.im.abs() < lim * self.pf.re.abs()
                && self.pf.re as f64 > 0.06 * (self.weak_scale as f64).sqrt() * lvl;
            let n_upd = (dchunk.len() / 4) as u64;
            if good {
                self.good_run += n_upd;
                self.bad_run = 0;
            } else {
                self.bad_run += n_upd;
                self.good_run = 0;
            }
            if !self.tracking && self.good_run > 60000 {
                self.tracking = true;
            }
            if self.tracking && self.bad_run > 120000 && !self.acq_pilot {
                self.tracking = false;
            }
            self.pilot_lock = self.tracking && self.good_run > 20000;
        }
        self.d.extend_from_slice(&dchunk);
        self.stage_c(out);
        self.update_tel();
    }

    #[inline]
    fn pll_step(&mut self, x: Complex32) -> f32 {
        let z = x * self.ph;
        self.ph *= self.rot;
        let pfa = if self.tracking {
            self.pfa_trk
        } else {
            self.pfa_acq
        };
        self.pf += (z - self.pf) * pfa;
        self.pll_cnt += 1;
        if self.pll_cnt >= 4 {
            self.pll_cnt = 0;
            let e = self.pf.im.atan2(self.pf.re);
            let e = if e.is_finite() {
                e.clamp(-1.2, 1.2)
            } else {
                0.0
            };
            let alpha = if self.tracking {
                (if self.good_run > 600_000 {
                    0.0015
                } else {
                    0.0035
                }) * self.weak_scale
            } else {
                0.035
            };
            let beta = alpha * alpha / 4.0 / if self.tracking { 1.0 } else { 4.0 };
            let xa = alpha * e;
            self.ph *= Complex32::new(1.0 - 0.5 * xa * xa, -xa);
            let xb = beta * e;
            self.omega += xb as f64;
            self.rot *= Complex32::new(1.0 - 0.5 * xb * xb, -xb);
            self.renorm += 1;
            if self.renorm >= 16 {
                self.renorm = 0;
                let n = self.ph.norm();
                self.ph = if n > 0.0 && n.is_finite() {
                    self.ph / n
                } else {
                    Complex32::new(1.0, 0.0)
                };
                let lim = 2.0 * PI * 60e3 / self.fs2;
                self.omega = self.omega.clamp(self.omega0 - lim, self.omega0 + lim);
                if !self.omega.is_finite() {
                    self.omega = self.omega0;
                }
                self.rot = expj(-self.omega);
                if !(self.pf.re.is_finite() && self.pf.im.is_finite()) {
                    self.pf = Complex32::new(0.0, 0.0);
                }
            }
        }
        z.re
    }

    // ------------------------------------------------------------ symbol clock
    #[inline]
    fn interp_at(&self, t: f64) -> f32 {
        let i0 = t.floor() as i64;
        let ph = (((t - i0 as f64) * INTERP_PH as f64) as usize).min(INTERP_PH - 1);
        let tp = &self.interp[ph * 2 * INTERP_J..(ph + 1) * 2 * INTERP_J];
        let b = i0 - self.d_base as i64 - INTERP_J as i64 + 1;
        if b < 0 || b as usize + 2 * INTERP_J > self.d.len() {
            return 0.0;
        }
        let base = &self.d[b as usize..b as usize + 2 * INTERP_J];
        let mut s = [0f32; 4];
        for k in (0..2 * INTERP_J).step_by(4) {
            for l in 0..4 {
                s[l] += base[k + l] * tp[k + l];
            }
        }
        (s[0] + s[2]) + (s[1] + s[3])
    }

    fn d_end(&self) -> u64 {
        self.d_base + self.d.len() as u64
    }

    fn stage_c(&mut self, out: &mut Vec<([u8; TS_BYTES], bool)>) {
        if !self.seg {
            while self.acc_idx + 8 < self.d_end() {
                let k = (self.acc_idx - self.d_base) as usize;
                let c = self.d[k] - self.d[k + 2] - self.d[k + 4] + self.d[k + 6];
                let a = &mut self.acc[(self.acc_idx % SEG_SAMPLES as u64) as usize];
                *a += (c - *a) / 12.0;
                if !a.is_finite() {
                    *a = 0.0;
                }
                self.acc_idx += 1;
                if self.acc_idx - self.last_search >= SEG_SAMPLES as u64 {
                    self.last_search = self.acc_idx;
                    let mut m = 0;
                    for i in 1..SEG_SAMPLES {
                        if self.acc[i] > self.acc[m] {
                            m = i;
                        }
                    }
                    let mut strong = false;
                    if self.acc[m] > 8.0 {
                        self.search_mags.clear();
                        for i in 0..SEG_SAMPLES {
                            let dd = (i as i64 - m as i64).unsigned_abs() as usize;
                            if dd.min(SEG_SAMPLES - dd) > 8 {
                                self.search_mags.push(self.acc[i].abs());
                            }
                        }
                        let mid = self.search_mags.len() / 2;
                        self.search_mags.select_nth_unstable_by(mid, f32::total_cmp);
                        let rms = 1.4826 * self.search_mags[mid];
                        strong = self.acc[m] > 5.0 * rms;
                    }
                    let near = self.last_peak >= 0 && {
                        let dd = (m as i64 - self.last_peak).unsigned_abs() as usize;
                        dd.min(SEG_SAMPLES - dd) <= 1
                    };
                    if strong && near {
                        self.peak_run += 1;
                    } else {
                        self.peak_run = strong as u32;
                    }
                    self.last_peak = if strong { m as i64 } else { -1 };
                    if self.peak_run >= 6 {
                        let a0 = self.acc[(m + SEG_SAMPLES - 1) % SEG_SAMPLES];
                        let a1 = self.acc[m];
                        let a2 = self.acc[(m + 1) % SEG_SAMPLES];
                        let den = a0 - 2.0 * a1 + a2;
                        let delta = if den != 0.0 {
                            0.5 * (a0 - a2) / den
                        } else {
                            0.0
                        };
                        let mut idx = self.acc_idx - 40;
                        let s = SEG_SAMPLES as u64;
                        idx -= (idx % s + s - m as u64) % s;
                        self.tau = idx as f64 + delta.clamp(-1.0, 1.0) as f64;
                        self.rate = 2.0;
                        self.rr = 0.0;
                        self.seg_pos = 0;
                        self.seg_syms.clear();
                        self.low_q = 0;
                        self.seg = true;
                        self.seg_abs = 0;
                        self.raw.clear();
                        self.raw_base = 0;
                        self.field_lock = false;
                        self.fs_misses = 0;
                        self.last_fs_seg = -1;
                        self.pending_start = -1;
                        self.decoder_reset();
                        break;
                    }
                }
            }
            self.trim_d(self.acc_idx.saturating_sub(12000));
        }
        if self.seg {
            let de = self.d_end() as f64;
            let db = self.d_base as f64;
            while self.tau + INTERP_J as f64 + 2.0 < de && self.tau - INTERP_J as f64 - 1.0 >= db {
                if self.seg_pos < 4 {
                    self.tau_sync[self.seg_pos] = self.tau;
                }
                let v = self.interp_at(self.tau);
                self.seg_syms.push(v);
                self.seg_pos += 1;
                self.tau += self.rate;
                if self.seg_pos == SEG_SYMS {
                    self.on_segment(out);
                    self.seg_pos = 0;
                    self.seg_syms.clear();
                    if !self.seg {
                        return;
                    }
                }
            }
            self.trim_d((self.tau.floor() - 1900.0).max(0.0) as u64);
        }
    }

    fn trim_d(&mut self, keep_from: u64) {
        if keep_from > self.d_base + 8192 {
            let drop = ((keep_from - self.d_base) as usize).min(self.d.len());
            self.d.drain(..drop);
            self.d_base += drop as u64;
        }
    }

    fn on_segment(&mut self, out: &mut Vec<([u8; TS_BYTES], bool)>) {
        const PAT: [f32; 4] = [1.0, -1.0, -1.0, 1.0];
        let mut e = 0f64;
        let mut q = 0f64;
        for jj in 0..4 {
            let ts = self.tau_sync[jj];
            if ts - 0.5 - INTERP_J as f64 - 1.0 < self.d_base as f64 {
                continue;
            }
            e += (PAT[jj] * (self.interp_at(ts + 0.5) - self.interp_at(ts - 0.5))) as f64;
            q += (PAT[jj] * self.seg_syms[jj]) as f64;
        }
        if !e.is_finite() {
            e = 0.0;
        }
        q /= 20.0;
        if q.is_finite() {
            self.sync_q += 0.1 * (q - self.sync_q);
        }
        // a wide loop while the clock offset is found, narrowed step by step (geometrically) over FAST_SEGS segments: the
        // data next to the sync pattern make each measurement noisy, and with a strong echo a wide integrator ends up
        // several ppm off when it is switched to the narrow loop at once
        let g = (self.seg_abs as f64 / FAST_SEGS as f64).min(1.0);
        let kp = 0.12f64.powf(1.0 - g) * 0.003f64.powf(g);
        let ki = 0.01f64.powf(1.0 - g) * 1e-5f64.powf(g);
        self.tau += kp * (e / 16.8);
        self.rr = (self.rr + ki * (e / 16.8) / SEG_SYMS as f64).clamp(-0.01, 0.01);
        self.rate = 2.0 + self.rr;
        // a run of segments with a poor sync pattern loses the lock, unless the field sync still comes on time
        if !(q >= 0.3) && !(self.field_lock && self.fs_misses == 0) {
            self.low_q += 1;
            if self.low_q > 12 {
                self.seg = false;
                self.acc_idx = self.d_end();
                self.last_search = self.acc_idx;
                self.acc.iter_mut().for_each(|v| *v = 0.0);
                self.last_peak = -1;
                self.peak_run = 0;
                self.field_lock = false;
                self.decoder_reset();
                self.tel.lock_losses += 1;
                return;
            }
        } else {
            self.low_q = 0;
        }
        self.raw.extend_from_slice(&self.seg_syms);
        self.seg_abs += 1;
        self.check_field_sync(out);
    }

    fn field_sync_at(s: &[f32]) -> Option<u8> {
        let m = s.iter().map(|&v| v as f64).sum::<f64>() / SEG_SYMS as f64;
        let mut err = 0;
        for j in 0..511 {
            err += (((s[4 + j] as f64 - m) >= 0.0) != (PN511[j] != 0)) as u32;
            if err >= 175 {
                return None; // random data gives about 255 +- 11
            }
        }
        let mut e2 = 0;
        for j in 0..63 {
            e2 += (((s[4 + 511 + 63 + j] as f64 - m) >= 0.0) != (PN63[j] != 0)) as u32;
        }
        Some(if e2 < 32 { 1 } else { 2 })
    }

    fn check_field_sync(&mut self, out: &mut Vec<([u8; TS_BYTES], bool)>) {
        let n = self.raw.len();
        let this_seg = self.seg_abs as i64 - 1;
        let par = Self::field_sync_at(&self.raw[n - SEG_SYMS..]);
        if !self.field_lock {
            if let Some(par) = par {
                if self.last_fs_seg >= 0 && this_seg - self.last_fs_seg == FIELD_SEGS as i64 {
                    self.field_lock = true;
                    self.fs_misses = 0;
                    self.pending_start = self.last_fs_seg;
                    self.pending_parity = self.last_fs_parity;
                    self.next_parity = par;
                    self.tel.field_parity = par;
                    self.finish_field_at(this_seg, out);
                } else {
                    self.last_fs_seg = this_seg;
                    self.last_fs_parity = par;
                }
            } else if self.last_fs_seg >= 0 && this_seg - self.last_fs_seg > 2 * FIELD_SEGS as i64 {
                self.last_fs_seg = -1;
            }
        } else if this_seg == self.next_fs {
            if let Some(par) = par {
                self.fs_misses = 0;
                self.next_parity = par;
                self.tel.field_parity = par;
            } else {
                self.tel.field_sync_misses += 1;
                self.fs_misses += 1;
                self.next_parity = 3 - self.pending_parity;
            }
            if self.fs_misses > 8 {
                // the field timing is gone: look for it again
                self.field_lock = false;
                self.last_fs_seg = -1;
                self.pending_start = -1;
                self.decoder_reset();
                self.tel.lock_losses += 1;
            } else {
                self.finish_field_at(this_seg, out);
            }
        }
        // keep the previous field's tail and everything not yet decoded
        let keep_seg = if self.pending_start >= 0 {
            self.pending_start
        } else {
            self.seg_abs as i64
        } - 2;
        let drop_segs = keep_seg - (self.raw_base / SEG_SYMS as u64) as i64;
        if drop_segs > 40 {
            let drop = (drop_segs as usize * SEG_SYMS).min(self.raw.len());
            self.raw.drain(..drop);
            self.raw_base += drop as u64;
        }
    }

    fn finish_field_at(&mut self, this_seg: i64, out: &mut Vec<([u8; TS_BYTES], bool)>) {
        let f0 = self.pending_start * SEG_SYMS as i64;
        let from = (f0 - 2 * SEG_SYMS as i64).max(self.raw_base as i64);
        let a = (from - self.raw_base as i64) as usize;
        let s = self.raw[a.min(self.raw.len())..].to_vec();
        let parity = self.pending_parity;
        self.decode_field(s, from, f0, parity, out);
        self.pending_start = this_seg;
        self.pending_parity = self.next_parity;
        self.next_fs = this_seg + FIELD_SEGS as i64;
    }

    /// Symbol levels of a decoded field: the known field sync and segment syncs, the trellis path elsewhere.
    fn levels_from_path(fs_lv: &[f32], psym: &[u8], hv: &[f32], b: usize) -> Vec<f32> {
        const SYNC: [f32; 4] = [5.0, -5.0, -5.0, 5.0];
        let mut o = vec![0f32; FIELD_SYMS];
        for i in 0..SEG_SYMS {
            o[i] = if i < eq::FS_KNOWN {
                fs_lv[i]
            } else {
                hv[b + i]
            };
        }
        for i in SEG_SYMS..FIELD_SYMS {
            o[i] = if i % SEG_SYMS < 4 {
                SYNC[i % SEG_SYMS]
            } else {
                level_of(psym[i])
            };
        }
        o
    }

    fn decode_field(
        &mut self,
        s: Vec<f32>,
        base: i64,
        f0: i64,
        parity: u8,
        out: &mut Vec<([u8; TS_BYTES], bool)>,
    ) {
        let view = View { s: &s, base, f0 };
        let fs_lv = field_sync_levels(parity == 2);
        let use_prev = self.have_prev && self.clean_fields >= 2;
        let mut tp: Option<Taps> = None;
        if use_prev {
            let pview = View {
                s: &self.prev_s,
                base: self.prev_base,
                f0: self.prev_f0,
            };
            self.reuse_tick += 1;
            if self.clean_fields >= 6
                && !self.reuse_tick.is_multiple_of(4)
                && self.eq_last.ok
                && self.eq_last.b > 0
                && self.snr_avg >= 20.0
            {
                tp = Some(self.eq_last.clone());
            } else {
                self.reuse_tick = 0;
                tp = eq::train_dfe(&view, &pview, &fs_lv, &self.prev_lv, &self.prev_y, 1e-5);
            }
        }
        if tp.is_none() {
            tp = eq::train_ff(&view, &fs_lv);
        }
        let mut lv = Vec::new();
        let mut hv = Vec::new();
        let mut snr = 0.0;
        let hist_of =
            |t: &Taps, prev: &[f32]| -> bool { use_prev && t.b > 0 && prev.len() >= FIELD_SYMS };
        if let Some(t) = &tp {
            let h = hist_of(t, &self.prev_lv).then_some(&self.prev_lv[..]);
            snr = eq::equalize(&view, &fs_lv, t, h, &mut lv, &mut hv);
        }
        if tp.is_none() || snr < 9.0 {
            // the plain equaliser does not fit: a decision feedback one on the sync symbols alone (strong echoes)
            if let Some(tf) = eq::train_dfe(&view, &view, &fs_lv, &[], &[], 1e-3) {
                let (mut lv2, mut hv2) = (Vec::new(), Vec::new());
                let s2 = eq::equalize(&view, &fs_lv, &tf, None, &mut lv2, &mut hv2);
                if tp.is_none() || s2 > snr {
                    tp = Some(tf);
                    lv = lv2;
                    hv = hv2;
                    snr = s2;
                }
            }
        }
        self.tel.fields += 1;
        let Some(mut tp) = tp.filter(|_| snr >= 9.0) else {
            self.decoder_reset();
            self.tel.eq_trained = false;
            return;
        };
        self.snr_avg = if self.snr_avg == 0.0 {
            snr
        } else {
            self.snr_avg + 0.3 * (snr - self.snr_avg)
        };
        self.eq_last = tp.clone();
        let backup = self.dec.save();
        let scaled =
            |v: &[f32], g: f64| -> Vec<f32> { v.iter().map(|&x| (x as f64 * g) as f32).collect() };
        let mut st = FieldStats::default();
        let mut pk = Vec::with_capacity(DATA_SEGS);
        let mut psym = vec![0u8; FIELD_SYMS];
        self.dec.decode(
            &scaled(&lv, self.gain_corr),
            &mut pk,
            &mut st,
            Some(&mut psym),
        );
        // a badly decoded field gets other tries: up to three rounds of a decision feedback equaliser trained on its
        // own decisions (each on the better result so far), then the plain one; a try that loses fewer segments
        // replaces the result
        let mut kinds = vec![0u8, 0, 0, 1];
        kinds.reverse();
        let mut self_fail = 0;
        while let Some(kind) = kinds.pop() {
            if st.segments == 0 || st.rs_failed * 10 <= st.segments {
                break;
            }
            if kind == 0 && self_fail >= 1 {
                continue;
            }
            let alt = if kind == 0 {
                let self_lv = Self::levels_from_path(&fs_lv, &psym, &hv, tp.b);
                eq::train_dfe(&view, &view, &fs_lv, &self_lv, &lv, 1e-4)
            } else {
                eq::train_ff(&view, &fs_lv)
            };
            let Some(alt) = alt else { continue };
            let (mut lv2, mut hv2) = (Vec::new(), Vec::new());
            let h = hist_of(&alt, &self.prev_lv).then_some(&self.prev_lv[..]);
            let snr2 = eq::equalize(&view, &fs_lv, &alt, h, &mut lv2, &mut hv2);
            if snr2 < 9.0 {
                continue;
            }
            let keep = self.dec.save();
            self.dec.restore(backup.clone());
            let mut st2 = FieldStats::default();
            let mut pk2 = Vec::with_capacity(DATA_SEGS);
            let mut psym2 = vec![0u8; FIELD_SYMS];
            self.dec.decode(
                &scaled(&lv2, self.gain_corr),
                &mut pk2,
                &mut st2,
                Some(&mut psym2),
            );
            if st2.rs_failed < st.rs_failed {
                st = st2;
                pk = pk2;
                psym = psym2;
                lv = lv2;
                hv = hv2;
                tp = alt;
                self.eq_last = tp.clone();
                self.snr_avg = snr2;
            } else {
                self.dec.restore(keep);
                if kind == 0 {
                    self_fail += 1;
                }
            }
        }
        // gain of the equalised levels against the decoded path, and the noise around it
        let (mut sll, mut slt, mut stt, mut cnt) = (0f64, 0f64, 0f64, 0usize);
        if st.segments > 0 {
            for i in SEG_SYMS..FIELD_SYMS {
                if i % SEG_SYMS < 4 {
                    continue;
                }
                let (x, t) = (lv[i] as f64, level_of(psym[i]) as f64);
                sll += x * x;
                slt += x * t;
                stt += t * t;
                cnt += 1;
            }
        }
        if st.segments > 0 && st.rs_failed * 2 <= st.segments && stt > 0.0 && slt > 0.0 {
            let g = slt * self.gain_corr / stt;
            self.gain_corr = (self.gain_corr / g.powf(0.7)).clamp(0.95, 1.15);
        }
        let mut path_mse = 1e9;
        if cnt > 0 {
            let g = self.gain_corr;
            path_mse = ((g * g * sll - 2.0 * g * slt + stt) / cnt as f64).max(0.0);
            if st.rs_failed * 4 <= st.segments {
                let dsnr = 10.0 * (21.0 / path_mse.max(1e-6)).log10();
                self.data_snr_avg = if self.data_snr_avg == 0.0 {
                    dsnr
                } else {
                    self.data_snr_avg + 0.3 * (dsnr - self.data_snr_avg)
                };
            }
        }
        if st.segments == DATA_SEGS as u32 && path_mse < 1.6 && st.rs_failed * 4 <= st.segments {
            self.clean_fields += 1;
        } else {
            self.clean_fields = 0;
        }
        // this field's decisions train the next one
        self.prev_lv = Self::levels_from_path(&fs_lv, &psym, &hv, tp.b);
        self.prev_y = lv;
        self.prev_s = s;
        self.prev_base = base;
        self.prev_f0 = f0;
        self.have_prev = true;
        // telemetry
        self.tel.eq_trained = true;
        self.tel.dfe = tp.b > 0;
        self.tel.eq_taps = tp.ff.clone();
        self.tel.eq_cursor = tp.nf;
        self.tel.levels = (0..FIELD_SYMS)
            .filter(|&i| {
                i >= SEG_SYMS
                    && i % SEG_SYMS >= 4
                    && (i as u32).wrapping_mul(2_654_435_761) >> 7 & 127 == 0
            })
            .map(|i| self.prev_y[i])
            .collect();
        self.tel.segments += st.segments as u64;
        self.tel.rs_clean += st.rs_clean as u64;
        self.tel.rs_corrected += st.rs_corrected as u64;
        self.tel.rs_failed += st.rs_failed as u64;
        if st.segments > 0 {
            let r = st.rs_failed as f64 / st.segments as f64;
            self.tel.seg_error_rate += 0.3 * (r - self.tel.seg_error_rate);
        }
        if !pk.is_empty() {
            self.ts_flow = 6;
        } else {
            self.ts_flow = self.ts_flow.saturating_sub(1);
        }
        out.extend(pk);
    }

    fn update_tel(&mut self) {
        let t = &mut self.tel;
        t.pilot = self.pilot_lock;
        t.seg_sync = self.seg;
        t.field_sync = self.field_lock;
        t.ts_ok = self.ts_flow > 0 && self.field_lock;
        t.cfo_hz = (self.omega - self.omega0) * self.fs2 / (2.0 * PI) + self.shift_hz;
        t.sro_ppm = self.rr / 2.0 * 1e6;
        t.pilot_db = if self.pilot_rel > 0.0 {
            20.0 * (self.pilot_rel as f64).log10()
        } else {
            -99.0
        };
        t.sync_quality = self.sync_q;
        t.snr_db = self.snr_avg;
        t.data_snr_db = self.data_snr_avg;
        t.mirrored = self.mirror;
    }
}

fn expj(a: f64) -> Complex32 {
    Complex32::new(a.cos() as f32, a.sin() as f32)
}
