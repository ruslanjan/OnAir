// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The receiver a definition describes. Mixer and decimating channel filter, demodulator
//! (envelope, frequency discriminator or carrier loop), matched filter, Gardner symbol clock with
//! cubic interpolation, adaptive level slicer (FSK / ASK) or decision-directed PSK carrier loop,
//! then the frame engine: every polarity / PSK rotation and line-code phase is searched for the
//! sync word, and the frame after it is decoded. Port of core/src/modebuilder/rx.cpp (without the
//! Signal view).

use std::collections::VecDeque;
use std::f64::consts::PI;

use num_complex::Complex64;
use onair_core::Complex32;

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

    fn interp(&self, t: f64) -> Cf {
        let i = t.floor() as i64;
        let m = t - i as f64;
        let at = |k: i64| -> Cf {
            let j = k - self.buf_base;
            if j >= 0 && (j as usize) < self.buf.len() {
                self.buf[j as usize]
            } else {
                Cf::default()
            }
        };
        let h0 = (-m * (m - 1.0) * (m - 2.0) / 6.0) as f32;
        let h1 = ((m + 1.0) * (m - 1.0) * (m - 2.0) / 2.0) as f32;
        let h2 = (-(m + 1.0) * m * (m - 2.0) / 2.0) as f32;
        let h3 = ((m + 1.0) * m * (m - 1.0) / 6.0) as f32;
        at(i - 1) * h0 + at(i) * h1 + at(i + 1) * h2 + at(i + 2) * h3
    }

    fn sample1(&mut self, z: Cf) {
        let sps = self.sps;
        let nz = f64::from(z.norm_sqr());
        self.pw += (nz - self.pw) * self.apw;
        self.pw_s += (nz - self.pw_s) * self.apw_s;
        if (self.n1 as f64) < self.warmup {
            self.noise = self.pw_s.max(1e-12);
        } else {
            // the noise floor: falls quickly, follows the level slowly while nothing is there,
            // creeps up under a signal that never stops
            if self.pw_s < self.noise {
                self.noise += (self.pw_s - self.noise) * 4.0 * self.apw_s;
            } else if self.pw_s < self.noise * self.thr_lin {
                self.noise += (self.pw_s - self.noise) * self.apw_s / 8.0;
            } else {
                self.noise *= self.rise_s;
            }
            self.noise = self.noise.max(1e-12);
            if self.d.squelch_db <= 0.0 {
                self.open = true;
            } else if self.pw_s > self.noise * self.thr_lin {
                self.open = true;
                self.hang_left = self.hang_s;
            } else if self.hang_left > 0.0 {
                self.hang_left -= 1.0;
            } else {
                self.open = false;
            }
            let jump = self.open && self.was_open && self.pw > self.acq_pw * 8.0;
            self.acq_pw += (self.pw - self.acq_pw) * self.peak_decay;
            if !self.acquiring && ((self.open && !self.was_open) || jump) {
                self.acquiring = true;
                self.acq_start = self.n1 + self.mf_delay - sps as i64;
                self.acq_pw = self.pw;
            }
            self.was_open = self.open;
        }
        let v = if self.fsk {
            let p = z * self.prev_z.conj();
            self.prev_z = z;
            let f = if p.re == 0.0 && p.im == 0.0 {
                0.0
            } else {
                f64::from(p.im).atan2(f64::from(p.re)) * self.fs1 / (2.0 * PI)
            };
            Cf::new((f / self.dev) as f32, 0.0)
        } else if self.envelope {
            Cf::new(z.norm(), 0.0)
        } else {
            z
        };
        // matched filter
        let y = if !self.rrc.is_empty() {
            let l = self.rrc.len();
            self.rrc_hist[self.rrc_pos] = v;
            self.rrc_hist[self.rrc_pos + l] = v;
            self.rrc_pos = (self.rrc_pos + 1) % l;
            let h = &self.rrc_hist[self.rrc_pos..self.rrc_pos + l];
            h.iter()
                .zip(&self.rrc)
                .fold(Cf::default(), |a, (x, t)| a + x * t)
        } else {
            let old = self.mf_ring[self.mf_pos];
            self.mf_sum += Complex64::new(f64::from(v.re - old.re), f64::from(v.im - old.im));
            self.mf_ring[self.mf_pos] = v;
            self.mf_pos = (self.mf_pos + 1) % self.mf_len;
            if self.mf_pos == 0 {
                // no drift of the running sum
                self.mf_sum = self.mf_ring.iter().fold(Complex64::default(), |a, x| {
                    a + Complex64::new(f64::from(x.re), f64::from(x.im))
                });
            }
            let s = self.mf_sum / self.mf_len as f64;
            Cf::new(s.re as f32, s.im as f32)
        };
        self.buf.push_back(y);
        self.n1 += 1;
        if self.acquiring {
            if ((self.n1 - self.acq_start) as f64) < self.acq_len {
                return;
            }
            self.acquire();
            self.acquiring = false;
        }
        while self.t_next.floor() + 2.0 < self.n1 as f64 {
            self.strobe();
        }
        let keep = (self.t_next - sps).floor() as i64 - 4;
        while self.buf_base < keep && !self.buf.is_empty() {
            self.buf.pop_front();
            self.buf_base += 1;
        }
    }

    /// The start of a burst: symbol timing from the energy at the symbol rate (Oerder & Meyr),
    /// the levels, the PSK frequency.
    fn acquire(&mut self) {
        let a = self.acq_start.max(self.buf_base);
        let b = self.n1;
        if b - a < 8 {
            return;
        }
        let sps = self.sps;
        let fsk = self.fsk;
        let at = |s: &Self, k: i64| s.buf[(k - s.buf_base) as usize];
        let mut c = 0.0;
        if !self.psk {
            let (mut mn, mut mx) = (1e300f64, -1e300f64);
            for k in a + (b - a) / 4..b {
                let r = f64::from(at(self, k).re);
                if fsk && r.abs() > 1.4 {
                    continue;
                }
                mn = mn.min(r);
                mx = mx.max(r);
            }
            if mn > mx {
                mn = 0.0;
                mx = 0.0;
            }
            c = (mn + mx) / 2.0;
        }
        let mut x = Complex64::default();
        for k in a..b {
            let y = at(self, k);
            if fsk && y.re.abs() > 1.4 {
                continue;
            }
            let w = if self.psk {
                f64::from(y.norm_sqr())
            } else {
                (f64::from(y.re).clamp(-1.6, 1.6) - c).powi(2)
            };
            let ph = -2.0 * PI * (k as f64).rem_euclid(sps) / sps;
            x += Complex64::new(ph.cos(), ph.sin()) * w;
        }
        if x.norm() > 0.0 {
            let mut phase = -x.arg() / (2.0 * PI) * sps;
            if phase < 0.0 {
                phase += sps;
            }
            let lowest = (a as f64 + 1.0).max(self.buf_base as f64 + sps / 2.0 + 2.0);
            let from = lowest.max(self.t_next - sps);
            let mut t = (from / sps).floor() * sps + phase;
            while t < from {
                t += sps;
            }
            self.t_next = t;
        }
        self.loop_int = 0.0;
        self.since_open = 0;
        let m = self.m;
        if !self.psk {
            let mut v: Vec<f64> = Vec::new();
            let mut t = self.t_next;
            while t + 2.0 < b as f64 {
                let r = f64::from(self.interp(t).re);
                if !fsk || r.abs() < 1.4 {
                    v.push(r);
                }
                t += sps;
            }
            if v.len() < 4 {
                v = vec![if fsk { -1.0 } else { 0.0 }, 1.0];
            }
            if v.len() > 7 {
                v.drain(..2);
            }
            v.sort_by(f64::total_cmp);
            if self.d.modulation == Mod::Ask {
                // ASK's lowest level is a quarter of the highest, never off: a value far below
                // it is the edge of the burst (the C++ took it as the lowest level)
                let top = v[v.len() - 1];
                v.retain(|x| *x >= 0.15 * top);
            }
            let p5 = v[0];
            let p95 = v[v.len() - 1];
            if fsk && m == 2 {
                self.lo = p5.clamp(-1.6, 1.6);
                self.hi = p95.clamp(-1.6, 1.6);
                if self.hi - self.lo < 0.35 {
                    let mid = (self.hi + self.lo) / 2.0;
                    if mid.abs() < 0.25 {
                        self.lo = -1.0;
                        self.hi = 1.0;
                    } else if mid > 0.0 {
                        self.hi = mid;
                        self.lo = mid - 2.0;
                    } else {
                        self.lo = mid;
                        self.hi = mid + 2.0;
                    }
                }
            } else if fsk {
                // more levels: the nominal deviation, shifted to fit the symbols of the burst
                // start, sampled at the widest eye near the timing estimate
                let mut sv: Vec<f64> = Vec::new();
                let mut best_var = -1.0;
                for k in -8..=8 {
                    let mut cand = Vec::new();
                    let mut t = self.t_next + f64::from(k) * sps / 32.0;
                    while t + 2.0 < b as f64 {
                        if t >= self.buf_base as f64 + 2.0 {
                            let r = f64::from(self.interp(t).re);
                            if r.abs() < 1.4 {
                                cand.push(r);
                            }
                        }
                        t += sps;
                    }
                    if cand.len() > 7 {
                        cand.drain(..2);
                    }
                    if cand.len() < 2 {
                        continue;
                    }
                    let mean = cand.iter().sum::<f64>() / cand.len() as f64;
                    let var =
                        cand.iter().map(|r| (r - mean).powi(2)).sum::<f64>() / cand.len() as f64;
                    if var > best_var * (1.0 + 1e-9) || (k == 0 && var >= best_var) {
                        best_var = var;
                        sv = cand;
                    }
                }
                let sp = 2.0 / (m - 1) as f64;
                let (mut best_c, mut best_cost) = (0.0, 1e300);
                let mn = sv.iter().copied().fold(f64::INFINITY, f64::min);
                let mx = sv.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let outer = !sv.is_empty() && mx - mn > 2.0 - sp && mx - mn < 2.0 + sp;
                for i in -20..=20 {
                    let cc = sp / 2.0 * f64::from(i) / 20.0;
                    let mut cost = 0.0;
                    for &r in &sv {
                        let q = ((r - cc + 1.0) / sp).round().clamp(0.0, (m - 1) as f64);
                        let dd = r - cc - (-1.0 + q * sp);
                        cost += (dd * dd).min(sp * sp / 4.0);
                    }
                    if cost < best_cost {
                        best_cost = cost;
                        best_c = cc;
                    }
                }
                self.lo = if outer { mn } else { -1.0 + best_c };
                self.hi = if outer { mx } else { 1.0 + best_c };
            } else {
                self.lo = if self.d.modulation == Mod::Ook {
                    p5.min(self.noise.sqrt())
                } else {
                    p5
                };
                self.hi = p95.max(self.lo * 2.0 + 1e-9);
            }
        } else {
            // the level, and the frequency from the M-th power of the symbols of the block
            let (mut s, mut wsum) = (0.0, 0.0);
            let mut n = 0;
            let mut f = Complex64::default();
            let mut prev = Complex64::default();
            let mut t = self.t_next;
            while t + 2.0 < b as f64 {
                let c = self.interp(t);
                let y = Complex64::new(f64::from(c.re), f64::from(c.im));
                s += y.norm();
                let p = y.powu(m as u32);
                if n > 0 {
                    f += p * prev.conj();
                    wsum += p.norm() * prev.norm();
                }
                prev = p;
                n += 1;
                t += sps;
            }
            self.agc = if n > 0 { s / f64::from(n) } else { 1.0 }.max(1e-9);
            self.cfreq = if n > 3 && f.norm() > 0.5 * wsum {
                f.arg() / m as f64
            } else {
                0.0
            };
            self.cph = 0.0;
        }
    }

    fn strobe(&mut self) {
        let sps = self.sps;
        let m = self.m;
        let y = self.interp(self.t_next);
        let ym = self.interp(self.t_next - sps / 2.0);
        self.since_open = self.since_open.saturating_add(1);
        let level;
        let mut e;
        if !self.psk {
            let fsk = self.fsk;
            let r = f64::from(y.re);
            let c = (self.hi + self.lo) / 2.0;
            let sc = ((self.hi - self.lo) / 2.0).max(1e-9);
            let q = (r - self.lo) / (self.hi - self.lo).max(1e-9) * (m - 1) as f64;
            level = (q.round().clamp(0.0, (m - 1) as f64)) as usize;
            if self.open && (!fsk || r.abs() < 1.4) {
                let a = if self.since_open < 24 { 0.1 } else { 0.03 };
                let x = level as f64 / (m - 1) as f64;
                let err = r - (self.lo + x * (self.hi - self.lo));
                self.lo += a * err * (1.0 - x);
                self.hi += a * err * x;
                if fsk && self.hi - self.lo < 0.3 {
                    let mid = (self.hi + self.lo) / 2.0;
                    self.hi = mid + 0.15;
                    self.lo = mid - 0.15;
                }
                if !fsk && self.hi - self.lo < 1e-9 {
                    self.hi = self.lo + 1e-9;
                }
            }
            let aa = (f64::from(self.y_prev.re) - c) / sc;
            let bb = (r - c) / sc;
            let mi = (f64::from(ym.re) - c) / sc;
            e = (bb - aa) * mi * 0.5;
            if fsk && (r.abs() > 1.4 || ym.re.abs() > 1.4 || self.y_prev.re.abs() > 1.4) {
                e = 0.0;
            }
            self.y_prev = y;
        } else {
            let a = f64::from(y.norm());
            if self.open {
                self.agc += 0.05 * (a - self.agc);
            }
            let g = (1.0 / self.agc.max(1e-12)) as f32;
            let rotc = Cf::new((-self.cph).cos() as f32, (-self.cph).sin() as f32);
            let z = y * g * rotc;
            let zm = ym * g * rotc;
            let zp = self.y_prev * g * rotc;
            let ang = f64::from(z.im).atan2(f64::from(z.re));
            let step = 2.0 * PI / m as f64;
            let idx = ((ang / step).round() as i64).rem_euclid(m as i64) as usize;
            let pe = wrap(ang - step * idx as f64);
            if self.open {
                let (kp, kf) = if self.since_open < 32 {
                    (0.25, 0.02)
                } else {
                    (0.1, 0.004)
                };
                self.cfreq += kf * pe;
                self.cph = wrap(self.cph + self.cfreq + kp * pe);
            }
            let dz = z - zp;
            e = f64::from(dz.re * zm.re + dz.im * zm.im) * 0.5;
            self.y_prev = y;
            level = if self.d.differential {
                let dv = (idx + m - self.prev_idx) % m;
                self.prev_idx = idx;
                dv
            } else {
                idx
            };
        }
        let e = if e.is_finite() {
            e.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        if self.open {
            let (kp, ki) = if self.since_open < 16 {
                (0.12, 0.0004)
            } else {
                (0.06, 0.0001)
            };
            self.loop_int = (self.loop_int + ki * e * sps).clamp(-0.003 * sps, 0.003 * sps);
            self.t_next += sps - kp * e * sps - self.loop_int;
        } else {
            self.t_next += sps - self.loop_int;
        }
        self.s.push(level as u8);
        self.s_open.push(self.open);
        self.s_snr
            .push((10.0 * (self.pw / self.noise).max(1e-12).log10()) as f32);
        self.t_pos.push((self.t_next - sps) * self.dec as f64);
        let pending = self.s.len() as i64 - (self.search_from - self.sym_base);
        if pending >= self.need_syms + self.sync_syms + self.chunk || self.s.len() > MAX_SYMBOLS {
            self.process(false);
        }
    }

    /// The bits of the symbols from `from` with variant v: bit 0 inverted / conjugated, the
    /// rest the PSK rotation.
    fn variant_bits(&self, from: i64, v: usize, bits: &mut Vec<u8>) {
        bits.clear();
        let inv = v & 1 != 0;
        let rotn = v >> 1;
        let m = self.m;
        for &l0 in &self.s[(from - self.sym_base) as usize..] {
            let mut l = l0 as usize;
            if self.psk {
                if inv {
                    l = (m - l) % m;
                }
                if !self.d.differential {
                    l = (l + rotn) % m;
                }
            } else if inv {
                l = m - 1 - l;
            }
            let val = self.value_of[l.min(m - 1)];
            for k in (0..self.bps).rev() {
                bits.push(((val >> k) & 1) as u8);
            }
        }
    }

    fn process(&mut self, fin: bool) {
        let end_sym = self.sym_base + self.s.len() as i64;
        if end_sym <= self.search_from {
            if self.s.len() > MAX_SYMBOLS {
                self.drop_before(end_sym - 16);
            }
            return;
        }
        let d = self.d.clone();
        let d = &d;
        let from = self.sym_base.max(self.search_from - 4);
        let mut variants = Vec::new();
        let try_inv = d.polarity == Polarity::Auto;
        let only_inv = d.polarity == Polarity::Inverted;
        let rots = if self.psk && !d.differential {
            self.m
        } else {
            1
        };
        for r in 0..rots {
            if !only_inv {
                variants.push(r << 1);
            }
            if try_inv || only_inv {
                variants.push((r << 1) | 1);
            }
        }
        let phases = stage::line_phases(d.line);
        let sl = d.sync.bits as usize;
        let mask = if sl >= 64 { !0u64 } else { (1u64 << sl) - 1 };
        let want = d.sync.value & mask;
        struct Dec {
            bits: Vec<u8>,
            pos: Vec<usize>,
        }
        struct Hit {
            sym: i64,
            errs: u32,
            var: usize,
            dec_start: usize,
        }
        let mut decs: Vec<Dec> = Vec::new();
        let mut hits: Vec<Hit> = Vec::new();
        let mut chips = Vec::new();
        let gate = d.squelch_db > 0.0;
        let relax_max = if d.cycle_symbols > 0 && self.lock_sym >= 0 {
            d.sync_max_errors
                .max((sl as u32 / 3).min((sl as u32).saturating_sub(1) / 2))
        } else {
            d.sync_max_errors
        };
        for &v in &variants {
            self.variant_bits(from, v, &mut chips);
            for ph in 0..phases {
                let mut pos = Vec::new();
                let bits = stage::line_decode(&chips, d.line, d.nrzi_toggle_on, ph, &mut pos);
                let mut wnd = 0u64;
                for i in 0..bits.len() {
                    wnd = ((wnd << 1) | u64::from(bits[i])) & mask;
                    if i + 1 < sl {
                        continue;
                    }
                    let errs = (wnd ^ want).count_ones();
                    if errs > relax_max {
                        continue;
                    }
                    let chip_start = pos[i + 1 - sl] as i64;
                    let sym = from + chip_start / self.bps as i64;
                    if errs > d.sync_max_errors
                        && !(self.lock_sym >= 0 && (sym - self.lock_sym).abs() <= 1)
                    {
                        continue;
                    }
                    if sym < self.search_from {
                        continue;
                    }
                    if gate && !self.s_open[(sym - self.sym_base) as usize] {
                        continue;
                    }
                    hits.push(Hit {
                        sym,
                        errs,
                        var: decs.len(),
                        dec_start: i + 1,
                    });
                }
                decs.push(Dec { bits, pos });
            }
        }
        hits.sort_by(|a, b| a.sym.cmp(&b.sym).then(a.errs.cmp(&b.errs)));
        let mut cursor = self.search_from;
        let mut pending: i64 = -1;
        let mut got = Vec::new();
        let mut last_bad: i64 = -1_000_000;
        for h in 0..hits.len() {
            let hit = &hits[h];
            if hit.sym < cursor {
                continue;
            }
            let dc = &decs[hit.var];
            let need_end = hit.sym + self.sync_syms + self.need_syms;
            if !fin && need_end > end_sym {
                pending = hit.sym;
                break;
            }
            let Some((mut f, used)) = decode_frame_bits(d, &dc.bits, hit.dec_start, true) else {
                pending = hit.sym;
                break;
            };
            self.st.sync_hits += 1;
            let good = !f.bytes.is_empty() && f.good();
            let s0 = (hit.sym - self.sym_base) as usize;
            if good {
                f.sync_errors = hit.errs;
                let n = (self.sync_syms as usize).min(self.s.len() - s0);
                let snr: f64 = self.s_snr[s0..s0 + n].iter().map(|x| f64::from(*x)).sum();
                f.snr_db = if n > 0 { snr / n as f64 } else { 0.0 };
                f.time_sec = self.t_pos[s0] / self.fs_in;
                let last_dec = (dc.pos.len() - 1).min(hit.dec_start + used.saturating_sub(1));
                let end_s = from + (dc.pos[last_dec] as i64 + 1) / self.bps as i64;
                got.push(f);
                cursor = (hit.sym + 1).max(end_s);
                last_bad = -1_000_000;
                if d.cycle_symbols > 0 {
                    self.lock_sym = hit.sym + d.cycle_symbols as i64;
                    self.lock_miss = 0;
                }
            } else {
                // a bad frame: shown only when asked, once per place, and only if no other
                // variant starts at the same symbol
                let good_same = hits.get(h + 1).is_some_and(|k| k.sym <= hit.sym + 1);
                if d.show_bad_frames
                    && !good_same
                    && hit.sym > last_bad + self.sync_syms
                    && !f.bytes.is_empty()
                {
                    f.sync_errors = hit.errs;
                    f.time_sec = self.t_pos[s0] / self.fs_in;
                    f.snr_db = f64::from(self.s_snr[s0]);
                    got.push(f);
                    last_bad = hit.sym;
                    self.st.bad_frames += 1;
                }
                if !good_same {
                    cursor = cursor.max(hit.sym + 1);
                }
            }
        }
        self.search_from = if pending >= 0 {
            cursor.max(pending)
        } else {
            cursor.max(if fin {
                end_sym
            } else {
                end_sym - self.sync_syms - 8
            })
        };
        // a frame that can never complete within the kept symbols is given up
        if self.s.len() > MAX_SYMBOLS && pending >= 0 {
            self.search_from = pending + 1;
        }
        while d.cycle_symbols > 0 && self.lock_sym >= 0 && self.lock_sym + 3 < self.search_from {
            self.lock_sym += d.cycle_symbols as i64;
            self.lock_miss += 1;
            if self.lock_miss > d.flywheel_misses {
                self.lock_sym = -1;
            }
        }
        self.drop_before(self.search_from - 16);
        for f in got {
            self.st.frames += 1;
            self.st.snr_db = f.snr_db;
            if self.out.len() < MAX_OUT {
                self.out.push(f);
            }
        }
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
