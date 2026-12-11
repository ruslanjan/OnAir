// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The receiver a definition describes. Mixer and decimating channel filter, demodulator
//! (envelope, frequency discriminator or carrier loop), matched filter, Gardner symbol clock with
//! cubic interpolation, adaptive level slicer (FSK / ASK) or decision-directed PSK carrier loop,
//! then the frame engine: every polarity / PSK rotation and line-code phase is searched for the
//! sync word, and the frame after it is decoded. Port of core/src/modebuilder/rx.cpp. The
//! Signal view is in `sigview.rs`.

use std::collections::VecDeque;
use std::f64::consts::PI;

use num_complex::Complex64;
use rusty_air_sdr_core::Complex32;

use crate::def::{Definition, LenMode, Mod, Polarity, Pulse};
use crate::frames::{Frame, decode_frame_bits};
use crate::signal::level_values;
use crate::stage;

type Cf = Complex32;

fn wrap(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

/// Counters of the receiver.
#[derive(Debug, Clone, Copy, Default)]
pub struct RxStats {
    pub symbols: u64,
    pub sync_hits: u64,
    pub frames: u64,
    pub bad_frames: u64,
    /// Of the last frame.
    pub snr_db: f64,
    /// Squelch open.
    pub open: bool,
    /// The working rate after decimation.
    pub fs1: f64,
}

/// Most frames kept between two `take()` calls.
const MAX_OUT: usize = 2000;
/// Most symbols kept for the frame engine (bounded memory whatever the definition).
const MAX_SYMBOLS: usize = 1 << 20;

/// The streaming receiver of one definition.
pub struct Core {
    pub d: Definition,
    fs_in: f64,
    m: usize,
    bps: usize,
    fsk: bool,
    psk: bool,
    envelope: bool,
    rs: f64,
    dev: f64,
    // mixer
    rot: Complex64,
    rot_step: Complex64,
    // decimator
    dec: usize,
    taps: Vec<f32>,
    hist: Vec<Cf>,
    hpos: usize,
    dec_count: usize,
    fs1: f64,
    sps: f64,
    // demodulator and matched filter
    prev_z: Cf,
    mf_len: usize,
    mf_ring: Vec<Cf>,
    mf_pos: usize,
    mf_sum: Complex64,
    rrc: Vec<f32>,
    rrc_hist: Vec<Cf>,
    rrc_pos: usize,
    pw: f64,
    apw: f64,
    pw_s: f64,
    apw_s: f64,
    noise: f64,
    rise_s: f64,
    thr_lin: f64,
    hang_s: f64,
    hang_left: f64,
    open: bool,
    was_open: bool,
    acquiring: bool,
    acq_start: i64,
    mf_delay: i64,
    acq_len: f64,
    acq_pw: f64,
    warmup: f64,
    peak_decay: f64,
    // timing
    buf: VecDeque<Cf>,
    buf_base: i64,
    n1: i64,
    t_next: f64,
    loop_int: f64,
    y_prev: Cf,
    since_open: u32,
    /// The last symbols, for the Signal view.
    sig: sigview::SigBuf,
    // slicer
    lo: f64,
    hi: f64,
    // PSK
    cph: f64,
    cfreq: f64,
    agc: f64,
    prev_idx: usize,
    // symbols
    s: Vec<u8>,
    s_open: Vec<bool>,
    s_snr: Vec<f32>,
    t_pos: Vec<f64>,
    sym_base: i64,
    search_from: i64,
    lock_sym: i64,
    lock_miss: u32,
    // frame engine
    need_syms: i64,
    sync_syms: i64,
    chunk: i64,
    value_of: Vec<u32>,
    out: Vec<Frame>,
    st: RxStats,
}

impl Core {
    /// A receiver for complex input at `rate`, the signal `extra_offset` Hz from the centre
    /// (added to the definition's offset).
    pub fn new(d: Definition, rate: f64, extra_offset: f64) -> Core {
        let mut c = Core {
            d,
            fs_in: 0.0,
            m: 2,
            bps: 1,
            fsk: false,
            psk: false,
            envelope: false,
            rs: 1.0,
            dev: 1.0,
            rot: Complex64::new(1.0, 0.0),
            rot_step: Complex64::new(1.0, 0.0),
            dec: 1,
            taps: Vec::new(),
            hist: Vec::new(),
            hpos: 0,
            dec_count: 0,
            fs1: 0.0,
            sps: 1.0,
            prev_z: Cf::default(),
            mf_len: 1,
            mf_ring: Vec::new(),
            mf_pos: 0,
            mf_sum: Complex64::default(),
            rrc: Vec::new(),
            rrc_hist: Vec::new(),
            rrc_pos: 0,
            pw: 0.0,
            apw: 0.1,
            pw_s: 0.0,
            apw_s: 0.1,
            noise: -1.0,
            rise_s: 1.0,
            thr_lin: 4.0,
            hang_s: 0.0,
            hang_left: 0.0,
            open: false,
            was_open: false,
            acquiring: false,
            acq_start: 0,
            mf_delay: 0,
            acq_len: 64.0,
            acq_pw: 1e300,
            warmup: 0.0,
            peak_decay: 1.0,
            buf: VecDeque::new(),
            buf_base: 0,
            n1: 0,
            t_next: 4.0,
            loop_int: 0.0,
            y_prev: Cf::default(),
            since_open: 0,
            sig: sigview::SigBuf::default(),
            lo: -1.0,
            hi: 1.0,
            cph: 0.0,
            cfreq: 0.0,
            agc: 1.0,
            prev_idx: 0,
            s: Vec::new(),
            s_open: Vec::new(),
            s_snr: Vec::new(),
            t_pos: Vec::new(),
            sym_base: 0,
            search_from: 0,
            lock_sym: -1,
            lock_miss: 0,
            need_syms: 0,
            sync_syms: 0,
            chunk: 256,
            value_of: Vec::new(),
            out: Vec::new(),
            st: RxStats::default(),
        };
        c.configure(rate, extra_offset);
        c
    }

    fn configure(&mut self, rate: f64, extra: f64) {
        let d = &self.d;
        self.fs_in = if rate > 0.0 { rate } else { d.sample_rate };
        self.m = d.levels() as usize;
        self.bps = d.bits_per_symbol() as usize;
        self.fsk = d.is_fsk();
        self.psk = d.modulation == Mod::Psk;
        self.envelope = matches!(d.modulation, Mod::Ook | Mod::Ask);
        self.rs = d.symbol_rate.max(1.0);
        self.dev = d.deviation().max(1.0);
        let bw = d.bandwidth().min(self.fs_in * 0.98);
        let w = -2.0 * PI * (d.offset_hz + extra) / self.fs_in;
        self.rot_step = Complex64::new(w.cos(), w.sin());
        self.rot = Complex64::new(1.0, 0.0);
        let target = (8.0 * self.rs).max(1.6 * bw);
        self.dec = ((self.fs_in / target).floor() as usize).max(1);
        self.fs1 = self.fs_in / self.dec as f64;
        self.sps = self.fs1 / self.rs;
        let sps = self.sps;
        // channel filter: windowed sinc, flat to bw/2
        let tw = (bw * 0.25).max(self.fs_in * 0.002);
        let fc = ((bw / 2.0 + tw / 2.0) / self.fs_in).min(0.5);
        let mut n = ((3.3 * self.fs_in / tw).ceil() as usize | 1).clamp(1, 4095);
        if fc >= 0.49 && self.dec == 1 {
            n = 1;
        }
        let mut taps = vec![0f64; n];
        for (i, t) in taps.iter_mut().enumerate() {
            let x = i as f64 - (n - 1) as f64 / 2.0;
            let s = if x.abs() < 1e-9 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * x).sin() / (PI * x)
            };
            let win = if n > 1 {
                0.54 - 0.46 * (2.0 * PI * i as f64 / (n - 1) as f64).cos()
            } else {
                1.0
            };
            *t = s * win;
        }
        let sum: f64 = taps.iter().sum();
        self.taps = taps.iter().map(|t| (t / sum) as f32).collect();
        self.hist = vec![Cf::default(); n * 2];
        self.hpos = 0;
        self.dec_count = 0;
        // matched filter
        let pulse = d.pulse_shape();
        self.rrc.clear();
        if (self.psk || self.envelope) && pulse == Pulse::Rrc {
            let span = 6.0;
            let l = (((span * 2.0 * sps).round() as usize).max(3) | 1).min(8191);
            let b = d.rolloff;
            let mut h: Vec<f64> = (0..l)
                .map(|i| crate::signal::rc_pulse((i as f64 - (l - 1) as f64 / 2.0) / sps, b, true))
                .collect();
            let s2: f64 = h.iter().sum();
            for x in &mut h {
                *x /= s2;
            }
            self.rrc = h.iter().map(|x| *x as f32).collect();
            self.rrc_hist = vec![Cf::default(); l * 2];
            self.rrc_pos = 0;
            self.mf_len = 1;
        } else if pulse == Pulse::Rc {
            self.mf_len = 1;
        } else {
            let f = if self.fsk && pulse == Pulse::Gaussian {
                0.8
            } else {
                1.0
            };
            self.mf_len = ((sps * f).round() as usize).clamp(1, 65536);
        }
        self.mf_ring = vec![Cf::default(); self.mf_len];
        self.mf_pos = 0;
        self.mf_sum = Complex64::default();
        self.prev_z = Cf::default();
        self.pw = 0.0;
        self.apw = (1.0 / sps).min(1.0);
        self.apw_s = 1.0 / (2.0 * sps).max(16.0);
        self.pw_s = 0.0;
        self.noise = -1.0;
        self.rise_s = 1.0001f64.powf(1.0 / sps);
        self.thr_lin = 10f64.powf(d.squelch_db / 10.0);
        self.hang_s = 48.0 * sps;
        self.hang_left = 0.0;
        self.acquiring = false;
        self.acq_start = 0;
        self.acq_len = (12.0 * sps).max(24.0);
        self.mf_delay = if self.rrc.is_empty() {
            (self.mf_len as i64 - 1) / 2
        } else {
            (self.rrc.len() as i64 - 1) / 2
        };
        self.acq_pw = 1e300;
        self.peak_decay = 1.0 / (16.0 * sps);
        self.warmup = 4.0 * sps + (self.rrc.len() + self.mf_len) as f64;
        self.open = false;
        self.was_open = false;
        self.buf.clear();
        self.buf_base = 0;
        self.n1 = 0;
        self.t_next = 4.0;
        self.loop_int = 0.0;
        self.y_prev = Cf::default();
        self.since_open = 0;
        self.sig.clear();
        self.lo = -1.0;
        self.hi = 1.0;
        self.cph = 0.0;
        self.cfreq = 0.0;
        self.agc = 1.0;
        self.prev_idx = 0;
        self.s.clear();
        self.s_open.clear();
        self.s_snr.clear();
        self.t_pos.clear();
        self.sym_base = 0;
        self.search_from = 0;
        self.lock_sym = -1;
        self.lock_miss = 0;
        self.value_of = level_values(d);
        let need_bits = if d.len_mode == LenMode::EndFlag {
            d.max_bytes * 8
                + if d.bit_stuffing {
                    d.max_bytes * 8 / 5 + 1
                } else {
                    0
                }
                + d.flag.bits as usize * 9
        } else {
            stage::chip_bits(d, stage::coded_bits(d, d.longest_frame_bytes() * 8))
        };
        let ex = stage::line_expansion(d.line);
        self.need_syms = (need_bits as f64 * ex / self.bps as f64).ceil() as i64 + 12;
        self.sync_syms = (f64::from(d.sync.bits) * ex / self.bps as f64).ceil() as i64 + 2;
        self.chunk = self.need_syms.max(256);
        self.out.clear();
        self.st = RxStats {
            fs1: self.fs1,
            ..RxStats::default()
        };
    }

    pub fn stats(&self) -> RxStats {
        self.st
    }

    /// Frames since the last call.
    pub fn take(&mut self) -> Vec<Frame> {
        std::mem::take(&mut self.out)
    }

    fn drop_before(&mut self, keep_from: i64) {
        let keep_from = keep_from.max(self.sym_base);
        let drop = ((keep_from - self.sym_base) as usize).min(self.s.len());
        if drop > 0 {
            self.s.drain(..drop);
            self.s_open.drain(..drop);
            self.s_snr.drain(..drop);
            self.t_pos.drain(..drop);
            self.sym_base += drop as i64;
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        let n = self.taps.len();
        for (i, &s0) in x.iter().enumerate() {
            // a value that would poison the filters is read as silence
            let s = if s0.re.is_finite() && s0.im.is_finite() && s0.norm_sqr() < 1e12 {
                s0
            } else {
                Cf::default()
            };
            let r = self.rot;
            let y = Cf::new(
                (f64::from(s.re) * r.re - f64::from(s.im) * r.im) as f32,
                (f64::from(s.re) * r.im + f64::from(s.im) * r.re) as f32,
            );
            self.rot *= self.rot_step;
            if i % 1024 == 0 {
                self.rot /= self.rot.norm();
            }
            if n == 1 {
                self.dec_count += 1;
                if self.dec_count >= self.dec {
                    self.dec_count = 0;
                    let t = self.taps[0];
                    self.sample1(y * t);
                }
                continue;
            }
            self.hist[self.hpos] = y;
            self.hist[self.hpos + n] = y;
            self.hpos = (self.hpos + 1) % n;
            self.dec_count += 1;
            if self.dec_count >= self.dec {
                self.dec_count = 0;
                let h = &self.hist[self.hpos..self.hpos + n];
                let acc = h
                    .iter()
                    .zip(&self.taps)
                    .fold(Cf::default(), |a, (x, t)| a + x * t);
                self.sample1(acc);
            }
        }
        self.st.symbols = (self.sym_base + self.s.len() as i64) as u64;
        self.st.open = self.open;
    }

    /// End of a recording: push the last symbols through the filters, then decode what is left.
    pub fn flush(&mut self) {
        let n = (self.taps.len() as f64 + (self.sps * 8.0 + 16.0) * self.dec as f64).min(self.fs_in)
            as usize;
        let z = vec![Cf::default(); n];
        self.feed(&z);
        self.process(true);
    }
}

mod demod;
mod sigview;
pub use sigview::{BINS, SignalView};
mod engine;
