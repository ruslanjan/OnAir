// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The demodulator of the X-band links (port of `Demod` in core/src/xband/xband_rx.cpp): BPSK, QPSK or
//! OQPSK. Mixer, decimating FIR to about 4 samples a symbol, an FFT carrier search on the squared or fourth
//! power (for OQPSK also the doublet of the squared signal, and an interpolation by two at about two
//! samples a symbol), root raised cosine matched filter, Costas loop, Gardner timing with cubic
//! interpolation. Without a carrier line in a search block the demodulator looks at one block in eight
//! and skips the rest (noise costs little).

use crate::link::Mod;
use crate::util::{FirDec, RrcFilter, SinTable, finite, loop_gains};
use rusty_air_sdr_core::Complex32;
use rustfft::FftPlanner;
use rustfft::num_complex::Complex;
use std::f64::consts::PI;

const ACQ: usize = 1 << 17;
const IDLE_EVERY: u64 = 8;
/// A signal's line is 40 or more at 3 dB Es/N0; white noise stayed under 12 in the C++ measurements.
const GATE_PEAK: f64 = 16.0;
const CONS: usize = 256;

pub struct Demod {
    pub in_rate: f64,
    pub sym: f64,
    pub dec_rate: f64,
    pub md: Mod,
    pub acquired: bool,
    pub cfo_coarse: f64,
    pub agc: f32,
    pub carrier_lock: f32,
    pub last_peak: f32,
    pub idle: bool,
    pub skipped: u64,
    /// The last symbols, for the constellation picture.
    pub cons: Vec<(f32, f32)>,
    cons_pos: usize,
    alpha: f64,
    ratio: usize,
    offset_hz: f64,
    skip_left: u64,
    acq: Vec<Complex32>,
    fir: Option<FirDec>,
    rrc: RrcFilter,
    sps_nom: f64,
    sps: f64,
    c_a: f64,
    c_b: f64,
    t_a: f64,
    t_b: f64,
    phase: f64,
    freq: f64,
    t: f64,
    rot: Complex32,
    step: Complex32,
    renorm: u32,
    h: [Complex32; 4],
    strobe_ph: u8,
    last_strobe: Complex32,
    mid: Complex32,
    prev_mid: Complex32,
    mean_abs: f32,
    var_abs: f32,
    sin: SinTable,
}

impl Demod {
    pub fn new(rate: f64, sym: f64, md: Mod, alpha: f64) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            1.0
        };
        let sym = if sym.is_finite() && sym > 0.0 && sym < rate {
            sym
        } else {
            rate / 2.0
        };
        let mut ratio = (rate / (4.0 * sym)).floor() as usize;
        if ratio < 2 {
            ratio = 1;
        }
        let dec_rate = rate / ratio as f64;
        let fir = (ratio > 1).then(|| FirDec::new(ratio, 0.5 / ratio as f64 * 0.95));
        let sps_nom = dec_rate / sym;
        let (c_a, c_b) = loop_gains(if md == Mod::Bpsk { 0.008 } else { 0.005 }, 0.707);
        let (t_a, t_b) = loop_gains(0.006, 0.9);
        let z = Complex32::new(0.0, 0.0);
        let mut d = Demod {
            in_rate: rate,
            sym,
            dec_rate,
            md,
            acquired: false,
            cfo_coarse: 0.0,
            agc: 0.1,
            carrier_lock: 0.0,
            last_peak: 0.0,
            idle: false,
            skipped: 0,
            cons: Vec::with_capacity(CONS),
            cons_pos: 0,
            alpha,
            ratio,
            offset_hz: 0.0,
            skip_left: 0,
            acq: Vec::with_capacity(ACQ),
            fir,
            rrc: RrcFilter::new(sps_nom, alpha),
            sps_nom,
            sps: sps_nom,
            c_a,
            c_b,
            t_a,
            t_b,
            phase: 0.0,
            freq: 0.0,
            t: sps_nom / 2.0,
            rot: Complex32::new(1.0, 0.0),
            step: Complex32::new(1.0, 0.0),
            renorm: 0,
            h: [z; 4],
            strobe_ph: 0,
            last_strobe: z,
            mid: z,
            prev_mid: z,
            mean_abs: 0.0,
            var_abs: 0.0,
            sin: SinTable::new(),
        };
        d.reset();
        d
    }

    pub fn set_offset(&mut self, hz: f64) {
        self.offset_hz = if hz.is_finite() { hz } else { 0.0 };
        self.update_step();
    }

    pub fn reset(&mut self) {
        if let Some(f) = &mut self.fir {
            f.clear();
        }
        self.rrc.clear();
        let z = Complex32::new(0.0, 0.0);
        self.rot = Complex32::new(1.0, 0.0);
        self.h = [z; 4];
        self.acquired = false;
        self.acq.clear();
        self.cfo_coarse = 0.0;
        self.idle = false;
        self.skip_left = 0;
        self.update_step();
        self.phase = 0.0;
        self.freq = 0.0;
        self.t = self.sps_nom / 2.0;
        self.strobe_ph = 0;
        self.last_strobe = z;
        self.mid = z;
        self.prev_mid = z;
        self.sps = self.sps_nom;
        self.agc = 0.1;
        self.carrier_lock = 0.0;
        self.mean_abs = 0.0;
        self.var_abs = 0.0;
        self.cons.clear();
        self.cons_pos = 0;
    }

    pub fn reacquire(&mut self) {
        self.acquired = false;
        self.acq.clear();
        self.idle = false;
        self.skip_left = 0;
    }

    pub fn current_cfo(&self) -> f64 {
        self.cfo_coarse + self.freq * self.dec_rate / (2.0 * PI)
    }

    pub fn snr_db(&self) -> f32 {
        if self.mean_abs == 0.0 && self.var_abs == 0.0 {
            return 0.0;
        }
        10.0 * (self.mean_abs * self.mean_abs / (2.0 * self.var_abs).max(1e-6))
            .max(1e-3)
            .log10()
    }

    fn update_step(&mut self) {
        let w = -2.0 * PI * (self.offset_hz + self.cfo_coarse) / self.in_rate;
        self.step = Complex32::new(w.cos() as f32, w.sin() as f32);
    }

    /// Input samples; `sink(I, Q)` gets each symbol (about +-1).
    pub fn feed(&mut self, x: &[Complex32], sink: &mut impl FnMut(f32, f32)) {
        let mut i = 0;
        while i < x.len() {
            if self.skip_left > 0 {
                let k = (self.skip_left as usize).min(x.len() - i);
                self.skip_left -= k as u64;
                self.skipped += k as u64;
                i += k;
                continue;
            }
            let xi = finite(x[i]);
            i += 1;
            self.rot *= self.step;
            self.renorm = self.renorm.wrapping_add(1);
            if self.renorm & 4095 == 0 {
                let n = self.rot.norm();
                self.rot = if n > 0.0 && n.is_finite() {
                    self.rot / n
                } else {
                    Complex32::new(1.0, 0.0)
                };
            }
            let v = xi * self.rot;
            let y = match &mut self.fir {
                None => v,
                Some(f) => match f.push(v) {
                    Some(y) => y,
                    None => continue,
                },
            };
            self.sample(y, sink);
        }
    }

    /// Peak to mean of a power spectrum over the carrier bins, for the power law `mult` and an optional
    /// doublet spacing `side` (bins); the offset in Hz.
    fn scan(src: &[Complex32], mult: u32, side: i64, log2n: u32, rate: f64) -> (f64, f64) {
        let n = 1usize << log2n;
        let mut pow = vec![0f32; n];
        let blocks = (src.len() / n).max(1);
        let fft = FftPlanner::<f32>::new().plan_fft_forward(n);
        let mut buf = vec![Complex::new(0f32, 0f32); n];
        for b in 0..blocks {
            for (i, o) in buf.iter_mut().enumerate() {
                let v = src.get(b * n + i).copied().unwrap_or_default();
                let w = if mult == 4 { (v * v) * (v * v) } else { v * v };
                let w = w / w.norm().max(1e-7);
                let win = 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos() as f32;
                *o = Complex::new(w.re * win, w.im * win);
            }
            fft.process(&mut buf);
            for (p, c) in pow.iter_mut().zip(&buf) {
                *p += c.norm_sqr();
            }
        }
        let max_hz = (0.45 * rate / mult as f64).min(1.5e6);
        let max_bin = ((max_hz * mult as f64 / rate * n as f64) as i64).max(1);
        let ni = n as i64;
        let at = |k: i64| pow[((k % ni + 2 * ni) % ni) as usize];
        let metric = |k: i64| {
            if side == 0 {
                at(k)
            } else {
                at(k + side) + at(k - side)
            }
        };
        let (mut best, mut bv, mut total) = (0i64, 0f32, 0f64);
        for k in -max_bin..=max_bin {
            let v = metric(k);
            total += v as f64;
            if v > bv {
                bv = v;
                best = k;
            }
        }
        if !bv.is_finite() {
            return (0.0, 0.0);
        }
        let peak = bv as f64 / (total / (2 * max_bin + 1) as f64).max(1e-9);
        let (l, c, r) = (metric(best - 1) as f64, bv as f64, metric(best + 1) as f64);
        let d = 2.0 * c - l - r;
        let delta = if d > 0.0 { 0.5 * (r - l) / d } else { 0.0 };
        (peak, (best as f64 + delta) * rate / n as f64 / mult as f64)
    }

    fn acquire(&mut self) {
        // a matched filter first: at many samples a symbol the power law works on the noise of the whole band otherwise
        let mut f = RrcFilter::new(self.sps_nom, self.alpha);
        let acq: Vec<Complex32> = self.acq.iter().map(|&v| f.push(v, true)).collect();
        let n = 1usize << 15;
        let (peak, off) = match self.md {
            Mod::Bpsk => Self::scan(&acq, 2, 0, 15, self.dec_rate),
            Mod::Qpsk => Self::scan(&acq, 4, 0, 15, self.dec_rate),
            Mod::Oqpsk => {
                let (p4, o4) = if self.sps_nom < 3.0 {
                    // at about 2 samples a symbol the fourth power of OQPSK has almost no line: interpolate by two first
                    let mut planner = FftPlanner::<f32>::new();
                    let mut a: Vec<Complex<f32>> = acq[..n.min(acq.len())]
                        .iter()
                        .map(|v| Complex::new(v.re, v.im))
                        .collect();
                    a.resize(n, Complex::new(0.0, 0.0));
                    planner.plan_fft_forward(n).process(&mut a);
                    let mut up = vec![Complex::new(0f32, 0f32); 2 * n];
                    up[..n / 2].copy_from_slice(&a[..n / 2]);
                    up[2 * n - n / 2..].copy_from_slice(&a[n / 2..]);
                    planner.plan_fft_inverse(2 * n).process(&mut up);
                    let up: Vec<Complex32> =
                        up.iter().map(|c| Complex32::new(c.re, c.im)).collect();
                    Self::scan(&up, 4, 0, 16, self.dec_rate * 2.0)
                } else {
                    Self::scan(&acq, 4, 0, 15, self.dec_rate)
                };
                let side = (self.sym * 0.5 / self.dec_rate * n as f64).round() as i64;
                let (p2, o2) = Self::scan(&acq, 2, side, 15, self.dec_rate);
                if p4 >= p2 { (p4, o4) } else { (p2, o2) }
            }
        };
        self.last_peak = peak as f32;
        if peak < GATE_PEAK {
            // noise: stay in the search, skip ahead
            self.idle = true;
            self.skip_left = (IDLE_EVERY - 1) * ACQ as u64 * self.ratio as u64;
            return;
        }
        self.idle = false;
        if peak > 6.0 && off.is_finite() {
            self.cfo_coarse += off;
        }
        self.update_step();
        self.phase = 0.0;
        self.freq = 0.0;
        self.acquired = true;
    }

    fn sample(&mut self, y: Complex32, sink: &mut impl FnMut(f32, f32)) {
        if !self.acquired {
            self.acq.push(y);
            if self.acq.len() >= ACQ {
                self.acquire();
                self.acq.clear();
            }
            return;
        }
        let v = y * self.sin.conj_polar(self.phase);
        self.phase += self.freq;
        let v = self.rrc.push(v, true);
        if !self.phase.is_finite() || !self.freq.is_finite() {
            self.phase = 0.0;
            self.freq = 0.0;
        }
        if self.phase > 2.0 * PI {
            self.phase -= 2.0 * PI;
        } else if self.phase < -2.0 * PI {
            self.phase += 2.0 * PI;
        }
        self.h = [self.h[1], self.h[2], self.h[3], v];
        self.t -= 1.0;
        let mut guard = 0;
        while self.t <= 0.0 && guard < 8 {
            guard += 1;
            let mu = (1.0 + self.t) as f32;
            let a = self.interp(mu);
            self.event(a, sink);
        }
        if !self.t.is_finite() || self.t <= 0.0 {
            self.t = self.sps_nom / 2.0;
        }
    }

    fn interp(&self, mu: f32) -> Complex32 {
        let c0 = -mu * (mu - 1.0) * (mu - 2.0) / 6.0;
        let c1 = (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0;
        let c2 = -(mu + 1.0) * mu * (mu - 2.0) / 2.0;
        let c3 = (mu + 1.0) * mu * (mu - 1.0) / 6.0;
        self.h[0] * c0 + self.h[1] * c1 + self.h[2] * c2 + self.h[3] * c3
    }

    fn event(&mut self, a: Complex32, sink: &mut impl FnMut(f32, f32)) {
        if self.strobe_ph == 0 {
            self.prev_mid = self.mid;
            self.mid = a;
            self.strobe_ph = 1;
            self.t += self.sps * 0.5;
            return;
        }
        self.strobe_ph = 0;
        let prev = self.last_strobe;
        let (mid, pm) = (self.mid, self.prev_mid);
        // the symbol of this strobe: OQPSK takes I of the last strobe and Q of the half symbol after it
        let (sy, e) = match self.md {
            Mod::Oqpsk => (
                Complex32::new(prev.re, mid.im),
                (prev.re - a.re) * mid.re + (pm.im - mid.im) * prev.im,
            ),
            Mod::Qpsk => (a, (prev.re - a.re) * mid.re + (prev.im - a.im) * mid.im),
            Mod::Bpsk => (a, (prev.re - a.re) * mid.re),
        };
        let bpsk = self.md == Mod::Bpsk;
        let mag2 = sy.norm_sqr().max(1e-9);
        if mag2.is_finite() {
            self.agc += 0.002 * ((mag2 / if bpsk { 1.0 } else { 2.0 }).sqrt() - self.agc);
        }
        if !self.agc.is_finite() || self.agc < 1e-9 {
            self.agc = 1e-3;
        }
        let e = e / (self.agc * self.agc).max(1e-6);
        self.last_strobe = a;
        let e = if e.is_finite() {
            e.clamp(-1.0, 1.0)
        } else {
            0.0
        } as f64;
        self.sps = (self.sps + self.t_b * e * self.sps_nom)
            .clamp(self.sps_nom * 0.992, self.sps_nom * 1.008);
        self.t += self.sps * 0.5 + self.t_a * e * self.sps_nom * 0.5;
        let i = sy.re / self.agc;
        let q = sy.im / self.agc;
        let sg = |v: f32| if v > 0.0 { 1.0 } else { -1.0 };
        let ec = if bpsk {
            (sg(i) * q).clamp(-1.0, 1.0)
        } else {
            (sg(i) * q - sg(q) * i).clamp(-1.0, 1.0)
        };
        let ec = if ec.is_finite() { ec } else { 0.0 };
        self.freq += self.c_b * ec as f64 / self.sps_nom;
        self.phase += self.c_a * ec as f64;
        self.carrier_lock += 0.002 * ((1.0 - ec.abs()) - self.carrier_lock);
        let ab = if bpsk {
            i.abs()
        } else {
            0.5 * (i.abs() + q.abs())
        };
        if ab.is_finite() {
            self.mean_abs += 0.003 * (ab - self.mean_abs);
            self.var_abs += 0.003 * ((ab - self.mean_abs) * (ab - self.mean_abs) - self.var_abs);
        }
        let qo = if bpsk { 0.0 } else { q };
        if self.cons.len() < CONS {
            self.cons.push((i, qo));
        } else {
            self.cons[self.cons_pos] = (i, qo);
            self.cons_pos = (self.cons_pos + 1) % CONS;
        }
        sink(i, q);
    }
}
