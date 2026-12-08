// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRa demodulator of one spreading factor on one channel: preamble search on de-chirped FFTs, sync word and SFD alignment,
//! fractional carrier and timing estimates from the preamble and the down-chirps, symbol demodulation with a timing loop for clock
//! drift, soft-decision decoding, and a second pass with the measured drift when the CRC fails. The method follows gr-lora_sdr's
//! frame_sync_impl.cc and fft_demod_impl.cc (Tapparel et al.); port of core/src/mesh/mesh_lora_demod.cpp (the satellite Doppler
//! loop and the sample-jump recovery are not ported).

use super::code::{FrameDecoder, Header, Params, SoftSym, sfd_extra_symbols, sync_symbol};
use onair_core::Complex32;
use onair_dsp::fir::{Window, lowpass_taps_with};
use onair_dsp::{Fir, FirDecimator, Mixer};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

type Cd = rustfft::num_complex::Complex<f64>;

fn kaiser_beta(a: f64) -> f64 {
    if a > 50.0 {
        0.1102 * (a - 8.7)
    } else if a > 21.0 {
        0.5842 * (a - 21.0).powf(0.4) + 0.07886 * (a - 21.0)
    } else {
        0.0
    }
}

fn bessel_i0(x: f64) -> f64 {
    let (mut s, mut t) = (1.0, 1.0);
    let y = x * x / 4.0;
    for k in 1..60 {
        t *= y / (k * k) as f64;
        s += t;
        if t < s * 1e-17 {
            break;
        }
    }
    s
}

/// ln I0(x): the log-likelihood of a noncoherently detected bin (Abramowitz & Stegun 9.8.1, 9.8.2).
fn ln_i0(x: f32) -> f32 {
    if x < 3.75 {
        let t = x / 3.75;
        let t2 = t * t;
        return (1.0
            + t2 * (3.5156229
                + t2 * (3.0899424
                    + t2 * (1.2067492 + t2 * (0.2659732 + t2 * (0.0360768 + t2 * 0.0045813))))))
            .ln();
    }
    x - 0.5 * (std::f32::consts::TAU * x).ln() + 0.125 / x
}

// ------------------------------------------------------------------ channel buffer and channelizer

/// History of a channel's samples with absolute indices.
#[derive(Default)]
pub struct ChanBuf {
    x: Vec<Complex32>,
    base: i64,
}

impl ChanBuf {
    pub fn clear(&mut self) {
        self.x.clear();
        self.base = 0;
    }
    pub fn begin(&self) -> i64 {
        self.base
    }
    pub fn end(&self) -> i64 {
        self.base + self.x.len() as i64
    }
    pub fn at(&self, i: i64) -> &[Complex32] {
        &self.x[(i - self.base) as usize..]
    }
    pub fn append(&mut self, x: &[Complex32]) {
        self.x.extend_from_slice(x);
    }
    /// Forgets the samples before `keep` (moves only when the dead part is large).
    pub fn trim(&mut self, keep: i64) {
        if keep <= self.base {
            return;
        }
        let drop = (keep - self.base).min(self.x.len() as i64);
        if drop < (1 << 15) && drop * 4 < self.x.len() as i64 {
            return;
        }
        self.x.drain(..drop as usize);
        self.base += drop;
    }
}

/// Mixes a channel to 0 Hz and decimates it (two FIR stages) to `in_rate / decim`, at least twice the bandwidth.
pub struct Channelizer {
    mix: Mixer,
    st1: Option<FirDecimator<Complex32>>,
    st2: Fir<Complex32>,
    decim: usize,
    out_rate: f64,
    delay_in: f64,
    t1: Vec<Complex32>,
    t2: Vec<Complex32>,
    t3: Vec<Complex32>,
}

impl Channelizer {
    pub fn decim_for(in_rate: f64, bw: f64) -> usize {
        ((in_rate / (2.0 * bw) + 1e-9).floor() as usize).max(1)
    }

    pub fn new(in_rate: f64, offset_hz: f64, bw: f64) -> Self {
        let decim = Self::decim_for(in_rate, bw);
        let out_rate = in_rate / decim as f64;
        // the second stage passes the LoRa band plus room for a carrier error; the first only keeps the decimation from folding
        // anything onto the second's band
        let margin = (25e3f64).min(0.4 * bw);
        let fp = 0.5 * bw + margin;
        let fs2 = (fp + 0.3 * bw).min(0.499 * out_rate);
        let design = |fp: f64, fs: f64, rate: f64, att: f32| {
            let fs = fs.min(0.499 * rate).max(fp + 1e-4 * rate);
            lowpass_taps_with(
                (0.5 * (fp + fs) / rate) as f32,
                ((fs - fp) / rate) as f32,
                Window::Kaiser { atten_db: att },
            )
        };
        let taps2 = design(fp, fs2, out_rate, 50.0);
        let st1 = if decim > 1 {
            let taps1 = design(fp, fs2.max(out_rate - fs2), in_rate, 60.0);
            Some(FirDecimator::with_taps(decim, taps1))
        } else {
            None
        };
        let d1 = st1
            .as_ref()
            .map(|s| 0.5 * (s.len() as f64 - 1.0))
            .unwrap_or(0.0);
        let delay_in = d1 + 0.5 * (taps2.len() as f64 - 1.0) * decim as f64;
        Channelizer {
            mix: Mixer::new(in_rate, -offset_hz),
            st1,
            st2: Fir::new(taps2),
            decim,
            out_rate,
            delay_in,
            t1: Vec::new(),
            t2: Vec::new(),
            t3: Vec::new(),
        }
    }
    pub fn out_rate(&self) -> f64 {
        self.out_rate
    }
    pub fn decim(&self) -> usize {
        self.decim
    }
    /// Filter delay, input samples.
    pub fn delay_in(&self) -> f64 {
        self.delay_in
    }
    pub fn process(&mut self, x: &[Complex32], buf: &mut ChanBuf) {
        self.mix.process(x, &mut self.t1);
        let s = match &mut self.st1 {
            Some(d) => {
                d.process(&self.t1, &mut self.t2);
                &self.t2
            }
            None => &self.t1,
        };
        self.st2.process(s, &mut self.t3);
        buf.append(&self.t3);
    }
}

// ------------------------------------------------------------------ chip stream

fn cubic_weights(f: f32) -> [f32; 4] {
    [
        -f * (f - 1.0) * (f - 2.0) / 6.0,
        (f + 1.0) * (f - 1.0) * (f - 2.0) / 2.0,
        -(f + 1.0) * f * (f - 2.0) / 2.0,
        (f + 1.0) * f * (f - 1.0) / 6.0,
    ]
}

/// The channel resampled at the chip rate (chip m at channel sample m x rho; cubic interpolation), read by the preamble search.
struct ChipStream {
    rho: f64,
    base: i64,
    x: Vec<Complex32>,
}

impl ChipStream {
    fn end(&self) -> i64 {
        self.base + self.x.len() as i64
    }
    fn extend(&mut self, b: &ChanBuf) {
        let mut m = self.end();
        if self.x.is_empty() {
            let first = ((b.begin() as f64 + 2.0) / self.rho).ceil() as i64;
            if first > m {
                self.base = first;
                m = first;
            }
        } else if (m as f64) * self.rho - 2.0 < b.begin() as f64 {
            self.x.clear();
            m = ((b.begin() as f64 + 2.0) / self.rho).ceil() as i64;
            self.base = m;
        }
        let last = b.end() as f64 - 4.0;
        if m as f64 * self.rho > last {
            return;
        }
        let m_end = (last / self.rho).floor() as i64;
        for mm in m..=m_end {
            let p = mm as f64 * self.rho;
            let n0 = p as i64;
            let w = cubic_weights((p - n0 as f64) as f32);
            let x = b.at(n0 - 1);
            self.x
                .push(x[0] * w[0] + x[1] * w[1] + x[2] * w[2] + x[3] * w[3]);
        }
    }
    fn trim_to_sample(&mut self, keep: i64) {
        let keep_chip = (keep as f64 / self.rho).floor() as i64;
        if keep_chip <= self.base {
            return;
        }
        let drop = (keep_chip - self.base).min(self.x.len() as i64);
        if drop < (1 << 14) && drop * 4 < self.x.len() as i64 {
            return;
        }
        self.x.drain(..drop as usize);
        self.base += drop;
    }
}

// ------------------------------------------------------------------ demodulator

/// A demodulated frame.
#[derive(Clone, Debug, Default)]
pub struct RxFrame {
    pub payload: Vec<u8>,
    pub hdr: Header,
    pub crc_ok: bool,
    pub corrected: u32,
    /// Carrier offset from the channel centre, Hz; clock offset, ppm; SNR in the LoRa bandwidth, dB; level, dBFS of the channel.
    pub cfo_hz: f64,
    pub sfo_ppm: f64,
    pub snr_db: f64,
    pub level_db: f64,
    pub soft_fixed: bool,
    /// The preamble's first sample and the frame's end, channel samples.
    pub start_sample: f64,
    pub end_sample: f64,
    pub sync_word: u8,
}

/// Events of the demodulator.
#[derive(Clone, Copy, Debug, Default)]
pub struct DemodStats {
    pub preambles: u64,
    pub sync_bad: u64,
    pub header_bad: u64,
    pub frames: u64,
    pub crc_bad: u64,
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum State {
    Search,
    Preamble,
    Data,
}

const KP: usize = 64;
const MIN_PRE_WINS: i64 = 4;

/// Demodulator of one spreading factor on one channel (channel samples at `fs` >= 2 x bandwidth, the channel at 0 Hz).
pub struct Demod {
    p: Params,
    sf: u32,
    n: usize,
    rho: f64,
    dn: Vec<Complex32>,
    buf: Vec<Complex32>,
    pw: Vec<f32>,
    y: Vec<Complex32>,
    fft: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
    k: usize,
    sinc: Vec<f32>,
    mixed: Vec<Complex32>,
    cs: ChipStream,
    ochip: i64,
    st: DemodStats,
    state: State,
    origin: f64,
    win: i64,
    hist: [Vec<f32>; 3],
    s3: Vec<f32>,
    pre_acc: Vec<f32>,
    hist_n: i64,
    k_up: usize,
    pre_level: f32,
    pre_first: i64,
    pre_end: i64,
    pos_s: f64,
    per_s: f64,
    chip_s: f64,
    cfo_bins: f64,
    drift: f64,
    loop_int: f64,
    pos_s0: f64,
    retried: u32,
    snr_lin: f64,
    level_lin: f64,
    sig_pw: f64,
    frame_start: f64,
    sync_seen: u8,
    fd: FrameDecoder,
}

impl Demod {
    pub fn new(p: Params, fs: f64) -> Self {
        let mut p = p;
        p.sf = p.sf.clamp(5, 12);
        p.cr = p.cr.clamp(5, 8);
        let sf = p.sf;
        let n = 1usize << sf;
        let rho = (fs / p.bw_hz).max(1.0);
        let dn: Vec<Complex32> = (0..n)
            .map(|i| {
                let ph = 2.0 * PI * ((i * i) as f64 / (2.0 * n as f64) - 0.5 * i as f64);
                Complex32::new(ph.cos() as f32, -ph.sin() as f32)
            })
            .collect();
        // interpolator: windowed sinc, -6 dB at bw / 2, transition +-0.1 bw, 50 dB
        let fc = 0.5 / rho;
        let df = 0.2 / rho;
        let mut k = ((50.0 - 7.95) / (14.36 * df)).ceil() as usize + 1;
        k = ((k + 1) & !1).max(8);
        let mut sinc = vec![0f32; (KP + 1) * k];
        let beta = kaiser_beta(50.0);
        let half = k as f64 / 2.0;
        for r in 0..=KP {
            let f = r as f64 / KP as f64;
            let mut v = vec![0f64; k];
            for (kk, e) in v.iter_mut().enumerate() {
                let d = f + half - 1.0 - kk as f64;
                let s = if d.abs() < 1e-12 {
                    2.0 * fc
                } else {
                    (2.0 * PI * fc * d).sin() / (PI * d)
                };
                let rr = d / (half + 0.5);
                *e = s * bessel_i0(beta * (1.0 - rr * rr).max(0.0).sqrt()) / bessel_i0(beta);
            }
            let sum: f64 = v.iter().sum();
            for kk in 0..k {
                sinc[r * k + kk] = (v[kk] / sum) as f32;
            }
        }
        let fft = FftPlanner::new().plan_fft_forward(n);
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        let mut d = Demod {
            p,
            sf,
            n,
            rho,
            dn,
            buf: vec![Complex32::default(); n],
            pw: vec![0.0; n],
            y: vec![Complex32::default(); n],
            fft,
            scratch,
            k,
            sinc,
            mixed: Vec::new(),
            cs: ChipStream {
                rho,
                base: 0,
                x: Vec::new(),
            },
            ochip: 0,
            st: DemodStats::default(),
            state: State::Search,
            origin: 0.0,
            win: 0,
            hist: [vec![0.0; n], vec![0.0; n], vec![0.0; n]],
            s3: vec![0.0; n],
            pre_acc: vec![0.0; n],
            hist_n: 0,
            k_up: 0,
            pre_level: 0.0,
            pre_first: 0,
            pre_end: -1,
            pos_s: 0.0,
            per_s: 0.0,
            chip_s: 0.0,
            cfo_bins: 0.0,
            drift: 0.0,
            loop_int: 0.0,
            pos_s0: 0.0,
            retried: 0,
            snr_lin: 0.0,
            level_lin: 0.0,
            sig_pw: 0.0,
            frame_start: 0.0,
            sync_seen: 0,
            fd: FrameDecoder::default(),
        };
        d.go_search(0.0);
        d
    }

    pub fn params(&self) -> &Params {
        &self.p
    }
    pub fn stats(&self) -> DemodStats {
        self.st
    }
    /// In a frame (preamble found).
    pub fn busy(&self) -> bool {
        self.state != State::Search
    }

    pub fn reset(&mut self, from: i64) {
        self.cs.x.clear();
        self.cs.base = 0;
        self.st = DemodStats::default();
        self.go_search(from as f64);
    }

    /// The buffer must keep samples from here on.
    pub fn oldest_needed(&self) -> i64 {
        let kk = self.k as i64;
        if self.state == State::Data {
            let p = if self.retried >= 2 {
                self.pos_s
            } else {
                self.pos_s.min(self.pos_s0 - 4.0 * self.rho)
            };
            return p.floor() as i64 - kk - 8;
        }
        let back = self.win_start(self.win - 14);
        back.max(self.origin - 8.0).floor() as i64 - kk - 8
    }

    fn start_fd(&mut self) {
        self.fd.start(self.sf, self.p.ldro);
    }

    fn wrap(&self, k: i64) -> usize {
        k.rem_euclid(self.n as i64) as usize
    }

    fn near3(&self, v: &[f32], k: i64) -> f32 {
        v[self.wrap(k)]
            .max(v[self.wrap(k - 1)])
            .max(v[self.wrap(k + 1)])
    }

    fn go_search(&mut self, from: f64) {
        self.state = State::Search;
        self.ochip = (from / self.rho - 1e-6).ceil() as i64;
        self.origin = self.ochip as f64 * self.rho;
        self.win = 0;
        self.hist_n = 0;
        self.pre_end = -1;
        self.s3.iter_mut().for_each(|v| *v = 0.0);
        for h in self.hist.iter_mut() {
            h.iter_mut().for_each(|v| *v = 0.0);
        }
    }

    fn win_start(&self, w: i64) -> f64 {
        self.origin + (w * self.n as i64) as f64 * self.rho
    }
    fn win_chip(&self, w: i64) -> i64 {
        self.ochip + w * self.n as i64
    }

    fn last_sample(&self, t0: f64, step: f64) -> f64 {
        t0 + (self.n - 1) as f64 * step + (self.k / 2) as f64 + 3.0
    }
    fn first_sample(&self, t0: f64) -> f64 {
        t0 - (self.k / 2) as f64 - 2.0
    }

    /// The N chips from chip c0 of the chip stream into `buf`.
    fn fetch(&mut self, c0: i64) -> bool {
        if c0 < self.cs.base || c0 + self.n as i64 > self.cs.end() {
            return false;
        }
        let o = (c0 - self.cs.base) as usize;
        self.buf.copy_from_slice(&self.cs.x[o..o + self.n]);
        true
    }

    /// Mixes out `cfo` (bins), low-passes to the LoRa band and resamples at t0 + i step into `buf`.
    fn extract(&mut self, b: &ChanBuf, t0: f64, step: f64, cfo: f64) -> bool {
        if !t0.is_finite() || !step.is_finite() {
            return false;
        }
        let lo = self.first_sample(t0).floor() as i64;
        let hi = self.last_sample(t0, step).ceil() as i64;
        if lo < b.begin() || hi >= b.end() {
            return false;
        }
        let len = (hi - lo + 1) as usize;
        let w = -2.0 * PI * cfo / (self.n as f64 * self.rho);
        let x = b.at(lo);
        self.mixed.clear();
        let mut k0 = 0;
        while k0 < len {
            let g = (w * (lo + k0 as i64) as f64) % (2.0 * PI);
            let mut z = Cd::new(g.cos(), g.sin());
            let stp = Cd::new(w.cos(), w.sin());
            for xi in x.iter().take(len.min(k0 + 64)).skip(k0) {
                let zf = Complex32::new(z.re as f32, z.im as f32);
                self.mixed.push(*xi * zf);
                z *= stp;
            }
            k0 += 64;
        }
        let kk = self.k;
        for i in 0..self.n {
            let t = t0 + i as f64 * step - lo as f64;
            let n0 = t.floor();
            let r = ((t - n0) * KP as f64).round() as usize;
            let h = &self.sinc[r * kk..r * kk + kk];
            let o = (n0 as i64 - (kk / 2) as i64 + 1) as usize;
            let m = &self.mixed[o..o + kk];
            let (mut re, mut im) = (0f32, 0f32);
            for (a, c) in h.iter().zip(m) {
                re += a * c.re;
                im += a * c.im;
            }
            self.buf[i] = Complex32::new(re, im);
        }
        true
    }

    /// De-chirp (up: remove an up-chirp; else a down-chirp) and FFT; fills `pw`, returns the mean power.
    fn spectrum(&mut self, up: bool, keep: bool) -> f32 {
        for (x, d) in self.buf.iter_mut().zip(&self.dn) {
            *x *= if up { *d } else { d.conj() };
        }
        if keep {
            self.y.copy_from_slice(&self.buf);
        }
        self.fft
            .process_with_scratch(&mut self.buf, &mut self.scratch);
        let mut s = 0f64;
        for (p, x) in self.pw.iter_mut().zip(&self.buf) {
            *p = x.norm_sqr();
            s += *p as f64;
        }
        (s / self.n as f64 + 1e-30) as f32
    }

    fn argmax(v: &[f32]) -> usize {
        let mut best = 0;
        for (i, &x) in v.iter().enumerate() {
            if x > v[best] {
                best = i;
            }
        }
        best
    }

    /// Fractional peak position around bin k (Candan's bias-corrected Jacobsen estimator).
    fn frac(&self, k: i64) -> f64 {
        let c = |i: i64| {
            let v = self.buf[self.wrap(i)];
            Cd::new(v.re as f64, v.im as f64)
        };
        let (a, b, cc) = (c(k - 1), c(k), c(k + 1));
        let den = b * 2.0 - a - cc;
        if den.norm() < 1e-20 {
            return 0.0;
        }
        let n = self.n as f64;
        let d = ((a - cc) / den).re * (PI / n).tan() / (PI / n);
        if d.is_finite() {
            d.clamp(-0.5, 0.5)
        } else {
            0.0
        }
    }

    /// Runs on the samples the channel buffer holds; appends finished frames.
    pub fn process(&mut self, b: &ChanBuf, out: &mut Vec<RxFrame>) {
        self.cs.extend(b);
        self.run(b, out);
        let keep = self.oldest_needed();
        self.cs.trim_to_sample(keep);
    }

    fn run(&mut self, b: &ChanBuf, out: &mut Vec<RxFrame>) {
        let n = self.n;
        for _guard in 0..100_000 {
            if self.state == State::Data {
                if self.last_sample(self.pos_s, self.chip_s).ceil() + 1.0 >= b.end() as f64 {
                    return;
                }
                self.data_symbol(b, out);
                continue;
            }
            if self.state == State::Preamble && self.pre_end >= 0 {
                if self.win_start(self.pre_end + 6) + self.k as f64 + 4.0 >= b.end() as f64 {
                    return;
                }
                if !self.sfd(b) {
                    self.st.sync_bad += 1;
                    let w = self.win_start(self.pre_end);
                    self.go_search(w);
                }
                continue;
            }
            let wc = self.win_chip(self.win);
            if wc + n as i64 > self.cs.end() {
                return;
            }
            if wc < self.cs.base {
                self.win += 1;
                continue;
            }
            self.fetch(wc);
            let mean = self.spectrum(true, false);
            {
                let inv = 1.0 / mean;
                let hi = (self.win % 3) as usize;
                for k in 0..n {
                    self.hist[hi][k] = self.pw[k] * inv;
                }
                for k in 0..n {
                    self.s3[k] = self.hist[0][k] + self.hist[1][k] + self.hist[2][k];
                }
            }
            self.hist_n += 1;
            if self.state == State::Search {
                if self.hist_n >= 3 {
                    // three windows in a row with their energy in the same pair of bins
                    let sp = &self.s3;
                    let mut mq = 0f32;
                    for k in 0..n {
                        let q = sp[k] + sp[(k + 1) & (n - 1)];
                        if q > mq {
                            mq = q;
                        }
                    }
                    let best_q = mq / 3.0;
                    let mut best = 0usize;
                    if best_q > 7.5 {
                        for k in 0..n {
                            if (sp[k] + sp[(k + 1) & (n - 1)]) / 3.0 >= mq / 3.0 {
                                best = k;
                                break;
                            }
                        }
                    }
                    let mut each = true;
                    for v in &self.hist {
                        let b0 = v[best];
                        let b1 = v[(best + 1) & (n - 1)];
                        let bm = v[(best + n - 1) & (n - 1)];
                        let b2 = v[(best + 2) & (n - 1)];
                        each &= (b0 + b1).max((bm + b0).max(b1 + b2)) > 4.0;
                    }
                    if best_q > 7.5 && each {
                        self.state = State::Preamble;
                        self.st.preambles += 1;
                        for k in 0..n {
                            self.pre_acc[k] = self.hist[0][k] + self.hist[1][k] + self.hist[2][k];
                        }
                        self.k_up = Self::argmax(&self.pre_acc);
                        self.pre_level = best_q;
                        self.pre_first = self.win - 2;
                        self.pre_end = -1;
                    }
                }
            } else {
                // still the preamble while the energy stays near k_up, above a quarter of the preamble's level so far
                let h = &self.hist[(self.win % 3) as usize];
                let mut v = 0f32;
                for d in -2i64..=2 {
                    let k = self.wrap(self.k_up as i64 + d);
                    let q = h[k] + h[self.wrap(k as i64 - 1)].max(h[self.wrap(k as i64 + 1)]);
                    v = v.max(q);
                }
                if v > (0.25 * self.pre_level).max(5.0) && self.win - self.pre_first < 80 {
                    for k in 0..n {
                        self.pre_acc[k] = 0.7 * self.pre_acc[k] + h[k];
                    }
                    self.k_up = Self::argmax(&self.pre_acc);
                    self.pre_level = 0.8 * self.pre_level + 0.2 * v;
                } else if self.win - self.pre_first >= 80
                    || self.win - self.pre_first < MIN_PRE_WINS
                {
                    // a steady carrier, or three windows with nothing after them
                    let w = self.win_start(self.win);
                    self.go_search(w);
                    continue;
                } else {
                    self.pre_end = self.win;
                }
            }
            self.win += 1;
        }
    }

    fn norm_into(&mut self, b: &ChanBuf, up: bool, t0: f64, cfo: f64, o: &mut [f32]) -> bool {
        if !self.extract(b, t0, self.rho, cfo) {
            return false;
        }
        let m = self.spectrum(up, false);
        for (x, p) in o.iter_mut().zip(&self.pw) {
            *x = p / m;
        }
        true
    }

    /// Finds the first down-chirp after the preamble, checks the sync word and measures the carrier and timing offsets.
    fn sfd(&mut self, b: &ChanBuf) -> bool {
        let n = self.n;
        let ni = n as i64;
        let e = self.pre_end;
        // the down-chirp's bin on the (unaligned) grid
        let mut dacc = vec![0f32; n];
        for v in e..=e + 3 {
            if !self.fetch(self.win_chip(v)) {
                return false;
            }
            let mean = self.spectrum(false, false);
            for k in 0..n {
                dacc[k] += self.pw[k] / mean;
            }
        }
        let (mut k_dn, mut best_dn) = (0usize, 0f32);
        for k in 0..n {
            let l = dacc[self.wrap(k as i64 - 1)];
            let r = dacc[self.wrap(k as i64 + 1)];
            let q = dacc[k] + l.max(r);
            if q > best_dn {
                best_dn = q;
                k_dn = if l > r && l > dacc[k] {
                    self.wrap(k as i64 - 1)
                } else {
                    k
                };
            }
        }
        if best_dn < 10.0 + self.sf as f32 {
            return false;
        }
        // up-chirp bin = cfo - tau, down-chirp bin = cfo + tau; both may be one off, and the sum fixes cfo only modulo N / 2
        let diff = self.wrap(k_dn as i64 - self.k_up as i64) as i64;
        let mut taus = Vec::with_capacity(10);
        for d in -2..=2 {
            taus.push(self.wrap(diff / 2 + d) as i64);
            taus.push(self.wrap(diff / 2 + d + ni / 2) as i64);
        }
        let mut syncs = vec![self.p.sync_word];
        for &s in &self.p.more_sync {
            if !syncs.contains(&s) {
                syncs.push(s);
            }
        }
        struct Cand {
            score: f32,
            tau: i64,
            m: i64,
            cfo_c: i64,
            si: usize,
        }
        let mut cands: Vec<Cand> = Vec::new();
        let mut up_w = vec![vec![0f32; n]; 9];
        let mut dn_w = vec![vec![0f32; n]; 6];
        let mut up_ok = [false; 9];
        let mut dn_ok = [false; 6];
        for &tau in &taus {
            let cfo_c = self.wrap(self.k_up as i64 + tau) as i64;
            for j in -4i64..=4 {
                let idx = (j + 4) as usize;
                up_ok[idx] = self.fetch(self.ochip + (e + j) * ni + tau);
                if !up_ok[idx] {
                    continue;
                }
                let m = self.spectrum(true, false);
                for k in 0..n {
                    up_w[idx][k] = self.pw[k] / m;
                }
            }
            for j in -1i64..=4 {
                let idx = (j + 1) as usize;
                dn_ok[idx] = self.fetch(self.ochip + (e + j) * ni + tau);
                if !dn_ok[idx] {
                    continue;
                }
                let m = self.spectrum(false, false);
                for k in 0..n {
                    dn_w[idx][k] = self.pw[k] / m;
                }
            }
            for m in -1i64..=3 {
                let (a, bb, c) = ((m + 1) as usize, (m + 2) as usize, (m + 3) as usize);
                if !up_ok[a] || !up_ok[bb] || !up_ok[c] || !dn_ok[a] || !dn_ok[bb] {
                    continue;
                }
                for (si, &sw) in syncs.iter().enumerate() {
                    let sw1 = sync_symbol(sw, 0, self.sf) as i64;
                    let sw2 = sync_symbol(sw, 1, self.sf) as i64;
                    let sc = self.near3(&up_w[a], cfo_c)
                        + self.near3(&up_w[bb], cfo_c + sw1)
                        + self.near3(&up_w[c], cfo_c + sw2)
                        + self.near3(&dn_w[a], cfo_c)
                        + self.near3(&dn_w[bb], cfo_c);
                    cands.push(Cand {
                        score: sc,
                        tau,
                        m,
                        cfo_c,
                        si,
                    });
                }
            }
        }
        cands.sort_by(|x, y| y.score.total_cmp(&x.score));
        cands.truncate(2 + syncs.len());
        let mut w = [
            vec![0f32; n],
            vec![0f32; n],
            vec![0f32; n],
            vec![0f32; n],
            vec![0f32; n],
        ];
        let (
            mut best_score,
            mut best_s,
            mut best_cfo,
            mut best_v1,
            mut best_v2,
            mut bsw1,
            mut bsw2,
        ) = (0f32, 0i64, 0i64, 0usize, 0usize, 0i64, 0i64);
        for c in &cands {
            let cw1 = sync_symbol(syncs[c.si], 0, self.sf) as i64;
            let cw2 = sync_symbol(syncs[c.si], 1, self.sf) as i64;
            let cfo_mix = if c.cfo_c >= ni / 2 {
                c.cfo_c - ni
            } else {
                c.cfo_c
            } as f64;
            let s = (e + c.m) * ni + c.tau;
            let t = self.origin;
            let rho = self.rho;
            let [w0, w1, w2, w3, w4] = &mut w;
            if !self.norm_into(b, true, t + (s - 3 * ni) as f64 * rho, cfo_mix, w0)
                || !self.norm_into(b, true, t + (s - 2 * ni) as f64 * rho, cfo_mix, w1)
                || !self.norm_into(b, true, t + (s - ni) as f64 * rho, cfo_mix, w2)
                || !self.norm_into(b, false, t + s as f64 * rho, cfo_mix, w3)
                || !self.norm_into(b, false, t + (s + ni) as f64 * rho, cfo_mix, w4)
            {
                continue;
            }
            let score = self.near3(w0, 0)
                + self.near3(w1, cw1)
                + self.near3(w2, cw2)
                + self.near3(w3, 0)
                + self.near3(w4, 0);
            if score > best_score {
                best_score = score;
                best_s = s;
                best_cfo = c.cfo_c;
                bsw1 = cw1;
                bsw2 = cw2;
                best_v1 = Self::argmax(w1);
                best_v2 = Self::argmax(w2);
            }
        }
        if best_score < 15.0 {
            return false;
        }
        let close = |v: usize, want: i64| {
            let d = (v as i64 - want).rem_euclid(ni);
            d <= 2 || d >= ni - 2
        };
        if !close(best_v1, bsw1) || !close(best_v2, bsw2) {
            return false;
        }
        self.sync_seen = ((((best_v1 + 4) >> 3) << 4) | (((best_v2 + 4) >> 3) & 0xF)) as u8;

        // fine estimates on accurately resampled windows, twice
        let mut s = best_s as f64;
        let mut cfo = if best_cfo >= ni / 2 {
            (best_cfo - ni) as f64
        } else {
            best_cfo as f64
        };
        let pre_wins = e - self.pre_first;
        let jn = (pre_wins - 2).clamp(1, 12) as usize;
        let mut slope = 0.0;
        for _it in 0..2 {
            let (mut w_up, mut eps_dn, mut w_dn) = (0.0f64, 0.0f64, 0.0f64);
            let mut acc = Cd::new(0.0, 0.0);
            let mut ej = vec![0f64; jn + 1];
            let mut okj = vec![false; jn + 1];
            let mut wj = vec![0f64; jn + 1];
            let mut xs = vec![Cd::new(0.0, 0.0); (jn + 1) * 5];
            let (mut sig, mut noi, mut ns) = (0f64, 0f64, 0u32);
            for j in (1..=jn).rev() {
                let t0 = self.origin + (s - (2 + j) as f64 * n as f64) * self.rho;
                if !self.extract(b, t0, self.rho, cfo) {
                    continue;
                }
                let mean = self.spectrum(true, false);
                let (mut k, mut bp) = (0i64, 0f32);
                for d in -2i64..=2 {
                    let v = self.pw[self.wrap(d)];
                    if v > bp {
                        bp = v;
                        k = d;
                    }
                }
                let f = k as f64 + self.frac(k);
                w_up += bp as f64;
                ej[j] = f;
                okj[j] = true;
                wj[j] = bp as f64;
                for d in -2i64..=2 {
                    let v = self.buf[self.wrap(d)];
                    xs[j * 5 + (d + 2) as usize] = Cd::new(v.re as f64, v.im as f64);
                }
                let (mut nf, mut nn) = (0f64, 0u32);
                for d in (n / 8)..=(n - n / 8) {
                    nf += self.pw[self.wrap(k + d as i64)] as f64;
                    nn += 1;
                }
                nf /= nn.max(1) as f64;
                sig += (mean as f64 * n as f64 - nf * n as f64).max(0.0);
                noi += nf;
                ns += 1;
            }
            {
                // the phase of one bin advances by 2 pi times the carrier offset from window to window
                let (mut kb, mut bp) = (0usize, -1f64);
                for d in 0..5 {
                    let en: f64 = (1..=jn).map(|j| xs[j * 5 + d].norm_sqr()).sum();
                    if en > bp {
                        bp = en;
                        kb = d;
                    }
                }
                for j in (2..=jn).rev() {
                    if okj[j] && okj[j - 1] {
                        acc += xs[(j - 1) * 5 + kb] * xs[j * 5 + kb].conj();
                    }
                }
            }
            for d in 0..2 {
                let t0 = self.origin + (s + (d * n) as f64) * self.rho;
                if !self.extract(b, t0, self.rho, cfo) {
                    return false;
                }
                self.spectrum(false, false);
                let (mut k, mut bp) = (0i64, 0f32);
                for dd in -2i64..=2 {
                    let v = self.pw[self.wrap(dd)];
                    if v > bp {
                        bp = v;
                        k = dd;
                    }
                }
                eps_dn += (k as f64 + self.frac(k)) * bp as f64;
                w_dn += bp as f64;
            }
            if w_up <= 0.0 || w_dn <= 0.0 {
                return false;
            }
            eps_dn /= w_dn;
            let eps_up = {
                // the up-chirps' peak against the window index (a clock error moves it), taken where the down-chirps are (j = -2.5)
                let (mut sw, mut sx, mut sy, mut sxx, mut sxy, mut cnt) =
                    (0f64, 0f64, 0f64, 0f64, 0f64, 0);
                for j in 1..=jn {
                    if okj[j] {
                        let ww = wj[j];
                        let jf = j as f64;
                        sw += ww;
                        sx += ww * jf;
                        sy += ww * ej[j];
                        sxx += ww * jf * jf;
                        sxy += ww * jf * ej[j];
                        cnt += 1;
                    }
                }
                slope = 0.0;
                if cnt >= 4 {
                    let den = sw * sxx - sx * sx;
                    if den > 0.0 {
                        slope = (sw * sxy - sx * sy) / den;
                    }
                }
                let lim = 2.5e-4 * n as f64;
                slope = slope.clamp(-lim, lim);
                (sy - slope * sx) / sw + slope * -2.5
            };
            let mut dres = 0.5 * (eps_up + eps_dn);
            let tres = 0.5 * (eps_dn - eps_up) - 0.5 * slope;
            if acc.norm() > 0.0 {
                let ph = acc.arg() / (2.0 * PI);
                let mut dd = ph - dres;
                dd -= dd.round();
                dres += dd;
            }
            if !dres.is_finite() || !tres.is_finite() {
                return false;
            }
            cfo += dres;
            s += tres;
            if ns > 0 {
                let s_mean = sig / ns as f64;
                let n_mean = noi / ns as f64;
                self.snr_lin = (s_mean / (n as f64 * n_mean.max(1e-30))).max(1e-4);
                self.level_lin = s_mean / (n as f64 * n as f64);
                self.sig_pw = s_mean;
            }
        }
        self.cfo_bins = cfo;
        self.drift = slope;
        self.chip_s = self.rho * (1.0 + self.drift / n as f64);
        self.per_s = n as f64 * self.chip_s;
        self.pos_s = self.origin
            + (s + (2.25 + sfd_extra_symbols(self.sf) as f64) * (n as f64 + self.drift)) * self.rho;
        self.frame_start = self.origin + (s - (2.0 + self.p.preamble as f64) * n as f64) * self.rho;
        self.loop_int = 0.0;
        self.pos_s0 = self.pos_s;
        self.retried = 0;
        self.start_fd();
        self.state = State::Data;
        true
    }

    fn data_symbol(&mut self, b: &ChanBuf, out: &mut Vec<RxFrame>) {
        let n = self.n;
        if !self.extract(b, self.pos_s, self.chip_s, self.cfo_bins) {
            let p = self.pos_s;
            self.go_search(p);
            return;
        }
        let mean = self.spectrum(true, true);
        let mut ss = SoftSym::default();
        {
            // the four strongest bins and their noncoherent log-likelihoods
            let mut tv = [0f32; SoftSym::M];
            let mut ti = [0usize; SoftSym::M];
            let mut cnt = 0;
            for (i, &v) in self.pw.iter().enumerate() {
                if cnt == SoftSym::M && v <= tv[SoftSym::M - 1] {
                    continue;
                }
                let mut pos = if cnt < SoftSym::M {
                    cnt += 1;
                    cnt - 1
                } else {
                    SoftSym::M - 1
                };
                while pos > 0 && tv[pos - 1] < v {
                    tv[pos] = tv[pos - 1];
                    ti[pos] = ti[pos - 1];
                    pos -= 1;
                }
                tv[pos] = v;
                ti[pos] = i;
            }
            let nz = ((mean as f64 * n as f64 - tv[0] as f64) / (n - 1) as f64).max(1e-30);
            let amp = self.sig_pw.max(1e-30).sqrt();
            let sc = 2.0 * amp / nz;
            for c in 0..cnt {
                ss.bin[c] = ti[c] as u16;
                let m = ln_i0((sc * (tv[c] as f64).sqrt()) as f32);
                ss.m[c] = if m.is_finite() { m } else { 0.0 };
            }
            ss.n = cnt;
            ss.floor_m = ss.m[cnt.max(1) - 1];
        }
        let k = ss.bin[0] as usize;
        let q = self.pw[k] / mean;
        if self.sig_pw > 0.0 {
            self.fd.push_soft(ss);
        } else {
            self.fd.push(k as u16);
        }
        // Timing loop: the de-chirped symbol's two parts (before and after the wrap at chip N - k) differ in phase by pi tau
        const KI0: f64 = 0.3;
        const KP0: f64 = 0.8;
        const ACQ: usize = 40;
        let acq = self.fd.pushed() <= ACQ;
        let (ki, kp) = if acq { (KI0, KP0) } else { (0.02, 0.3) };
        let fold = (n - k) % n;
        let w = 4.0 * fold as f64 * (n - fold) as f64 / (n as f64 * n as f64);
        let adj;
        if q > 8.0 && w > 0.25 {
            let (mut s1, mut s2) = (Cd::new(0.0, 0.0), Cd::new(0.0, 0.0));
            let mut rot = Cd::new(1.0, 0.0);
            let a = -2.0 * PI * k as f64 / n as f64;
            let stp = Cd::new(a.cos(), a.sin());
            for (i, y) in self.y.iter().enumerate() {
                let v = Cd::new(y.re as f64, y.im as f64) * rot;
                if i < fold {
                    s1 += v;
                } else {
                    s2 += v;
                }
                rot *= stp;
            }
            let tau = (s2 * s1.conj()).arg() / PI;
            let e = tau.clamp(-0.5, 0.5) * w;
            if e.is_finite() {
                self.loop_int += ki * e;
                adj = kp * e + self.loop_int;
            } else {
                adj = self.loop_int;
            }
        } else {
            adj = self.loop_int;
        }
        self.pos_s += self.per_s + adj * self.chip_s;
        if self.fd.pushed() == 8 && !self.fd.header().ok {
            self.st.header_bad += 1;
            let p = self.pos_s;
            self.go_search(p);
            return;
        }
        if self.fd.done() || self.fd.pushed() > 2048 {
            let fin = self.fd.finish().unwrap_or_default();
            let hdr = self.fd.header();
            if hdr.crc && !fin.crc_ok && self.retried < 3 {
                // the loop's integral holds the rest of the clock drift: demodulate the frame again from its start with it
                self.retried += 1;
                let dd = self.loop_int;
                self.drift += dd;
                self.chip_s = self.rho * (1.0 + self.drift / n as f64);
                self.per_s = n as f64 * self.chip_s;
                self.pos_s0 += 1.75 * dd * self.rho;
                self.pos_s = self.pos_s0;
                self.loop_int = 0.0;
                self.start_fd();
                return;
            }
            let bw = self.p.bw_hz;
            let f = RxFrame {
                payload: fin.payload,
                hdr,
                crc_ok: fin.crc_ok,
                corrected: fin.corrected,
                cfo_hz: self.cfo_bins * bw / n as f64,
                sfo_ppm: (self.drift + self.loop_int) / n as f64 * 1e6,
                snr_db: 10.0 * self.snr_lin.max(1e-10).log10(),
                level_db: 10.0 * self.level_lin.max(1e-20).log10(),
                soft_fixed: fin.soft_fixed,
                start_sample: self.frame_start,
                end_sample: self.pos_s,
                sync_word: self.sync_seen,
            };
            self.st.frames += 1;
            if f.hdr.crc && !f.crc_ok {
                self.st.crc_bad += 1;
            }
            out.push(f);
            let p = self.pos_s;
            self.go_search(p);
        }
    }
}
