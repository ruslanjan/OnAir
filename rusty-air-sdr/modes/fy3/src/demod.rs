// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The PSK demodulator of the HRPT / AHRPT and FY-3 links. The same design as the C++ hrpt_rx.cpp /
//! fy3_rx.cpp front end and modes/wxsat's demodulator (copied from there): mixer, interpolation by two
//! when there are fewer than 2.8 samples a symbol (as fy3_rx.cpp's Interp2), decimating FIR to about
//! 4 samples a symbol, an FFT carrier acquisition (the squared / fourth power line for BPSK / QPSK),
//! root raised cosine matched filter, a Costas loop, Gardner timing with cubic interpolation, soft
//! symbols out.

use crate::util::{FirDec, RrcFilter, loop_gains};
use rusty_air_sdr_core::Complex32;
use rustfft::FftPlanner;
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mod {
    Bpsk,
    Qpsk,
}

const ACQ: usize = 1 << 15;

pub struct Demod {
    pub in_rate: f64,
    pub sym: f64,
    pub dec_rate: f64,
    pub md: Mod,
    pub acquired: bool,
    pub cfo_coarse: f64,
    pub agc: f32,
    pub carrier_lock: f32,
    pub acq_peak: f64,
    offset_hz: f64,
    up: Option<Interp2>,
    t_a: f64,
    t_b: f64,
    acq: Vec<Complex32>,
    fir: Option<FirDec>,
    rrc: RrcFilter,
    sps_nom: f64,
    sps: f64,
    c_a: f64,
    c_b: f64,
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
    mean_abs: f32,
    var_abs: f32,
}

impl Demod {
    pub fn new(rate: f64, sym: f64, md: Mod, alpha: f64) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            1.0
        };
        let sym = if sym.is_finite() && sym > 0.0 {
            sym
        } else {
            1.0
        };
        // below 2.8 samples a symbol the timing interpolator is too coarse: interpolate by two first
        let up = rate < 2.8 * sym;
        let rate2 = if up { 2.0 * rate } else { rate };
        let mut ratio = (rate2 / (4.0 * sym)).floor() as usize;
        if ratio < 2 {
            ratio = 1;
        }
        let dec_rate = rate2 / ratio as f64;
        let fir = (ratio > 1).then(|| FirDec::new(ratio, 0.5 / ratio as f64 * 0.95));
        let sps_nom = dec_rate / sym;
        let (c_a, c_b) = loop_gains(
            match md {
                Mod::Bpsk => 0.008,
                Mod::Qpsk => 0.005,
            },
            0.707,
        );
        let (t_a, t_b) = loop_gains(0.006, 0.9);
        let mut d = Demod {
            in_rate: rate,
            sym,
            dec_rate,
            md,
            acquired: false,
            cfo_coarse: 0.0,
            agc: 0.1,
            carrier_lock: 0.0,
            acq_peak: 0.0,
            offset_hz: 0.0,
            up: up.then(Interp2::new),
            t_a,
            t_b,
            acq: Vec::with_capacity(ACQ),
            fir,
            rrc: RrcFilter::new(sps_nom, alpha),
            sps_nom,
            sps: sps_nom,
            c_a,
            c_b,
            phase: 0.0,
            freq: 0.0,
            t: sps_nom / 2.0,
            rot: Complex32::new(1.0, 0.0),
            step: Complex32::new(1.0, 0.0),
            renorm: 0,
            h: [Complex32::new(0.0, 0.0); 4],
            strobe_ph: 0,
            last_strobe: Complex32::new(0.0, 0.0),
            mid: Complex32::new(0.0, 0.0),
            mean_abs: 0.0,
            var_abs: 0.0,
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
        self.rot = Complex32::new(1.0, 0.0);
        self.h = [Complex32::new(0.0, 0.0); 4];
        self.acquired = false;
        self.acq.clear();
        self.cfo_coarse = 0.0;
        self.update_step();
        self.phase = 0.0;
        self.freq = 0.0;
        self.t = self.sps_nom / 2.0;
        self.strobe_ph = 0;
        self.last_strobe = Complex32::new(0.0, 0.0);
        self.mid = Complex32::new(0.0, 0.0);
        self.sps = self.sps_nom;
        self.agc = 0.1;
        self.carrier_lock = 0.0;
        self.mean_abs = 0.0;
        self.var_abs = 0.0;
        if let Some(u) = &mut self.up {
            u.clear();
        }
    }

    pub fn reacquire(&mut self) {
        self.acquired = false;
        self.acq.clear();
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

    /// Feed input samples; `sink(I, Q)` gets each symbol (normalised to about +-1).
    pub fn feed(&mut self, x: &[Complex32], sink: &mut impl FnMut(f32, f32)) {
        for &xi in x {
            let xi = crate::util::finite(xi);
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
            match &mut self.up {
                Some(u) => {
                    let (y0, y1) = u.push(v);
                    self.decimate(y0, sink);
                    self.decimate(y1, sink);
                }
                None => self.decimate(v, sink),
            }
        }
    }

    fn decimate(&mut self, v: Complex32, sink: &mut impl FnMut(f32, f32)) {
        let y = match &mut self.fir {
            None => v,
            Some(f) => match f.push(v) {
                Some(y) => y,
                None => return,
            },
        };
        self.sample(y, sink);
    }

    fn acquire(&mut self) {
        let n = ACQ;
        let mult = match self.md {
            Mod::Bpsk => 2.0,
            Mod::Qpsk => 4.0,
        };
        let mut buf: Vec<rustfft::num_complex::Complex<f32>> = self
            .acq
            .iter()
            .enumerate()
            .map(|(i, &v)| {
                let w = match self.md {
                    Mod::Bpsk => v * v,
                    Mod::Qpsk => (v * v) * (v * v),
                };
                let w = w / w.norm().max(1e-7);
                let win = 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos() as f32;
                rustfft::num_complex::Complex::new(w.re * win, w.im * win)
            })
            .collect();
        buf.resize(n, rustfft::num_complex::Complex::new(0.0, 0.0));
        FftPlanner::<f32>::new()
            .plan_fft_forward(n)
            .process(&mut buf);
        let pow: Vec<f32> = buf.iter().map(|c| c.norm_sqr()).collect();
        let max_hz = 0.45 * self.dec_rate / mult;
        let max_bin = (max_hz * mult / self.dec_rate * n as f64) as i64;
        let (mut best, mut bv, mut total) = (0i64, 0f32, 0f64);
        let idx = |k: i64| ((k + n as i64) as usize) % n;
        for k in -max_bin..=max_bin {
            let v = pow[idx(k)];
            total += v as f64;
            if v > bv {
                bv = v;
                best = k;
            }
        }
        self.acq_peak = bv as f64 / (total / (2 * max_bin + 1) as f64).max(1e-9);
        if self.acq_peak > 6.0 && bv.is_finite() {
            let l = pow[idx(best - 1)] as f64;
            let c = bv as f64;
            let r = pow[idx(best + 1)] as f64;
            let d = 2.0 * c - l - r;
            let delta = if d > 0.0 { 0.5 * (r - l) / d } else { 0.0 };
            self.cfo_coarse += (best as f64 + delta) * self.dec_rate / n as f64 / mult;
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
        let (s, c) = self.phase.sin_cos();
        let nco = Complex32::new(c as f32, -(s as f32));
        let v = self.rrc.push(y * nco, true);
        self.phase += self.freq;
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
            self.mid = a;
            self.strobe_ph = 1;
            self.t += self.sps * 0.5;
            return;
        }
        self.strobe_ph = 0;
        let qpsk = self.md == Mod::Qpsk;
        let mag2 = a.norm_sqr().max(1e-9);
        if mag2.is_finite() {
            self.agc += 0.002 * ((mag2 / if qpsk { 2.0 } else { 1.0 }).sqrt() - self.agc);
        }
        if !self.agc.is_finite() || self.agc < 1e-9 {
            self.agc = 1e-3;
        }
        let mut e = if qpsk {
            (self.last_strobe.re - a.re) * self.mid.re + (self.last_strobe.im - a.im) * self.mid.im
        } else {
            (self.last_strobe.re - a.re) * self.mid.re
        };
        e /= (self.agc * self.agc).max(1e-6);
        self.last_strobe = a;
        let e = if e.is_finite() {
            e.clamp(-1.0, 1.0)
        } else {
            0.0
        } as f64;
        self.sps = (self.sps + self.t_b * e * self.sps_nom)
            .clamp(self.sps_nom * 0.992, self.sps_nom * 1.008);
        self.t += self.sps * 0.5 + self.t_a * e * self.sps_nom * 0.5;
        let i = a.re / self.agc;
        let q = a.im / self.agc;
        {
            let sg = |v: f32| if v > 0.0 { 1.0 } else { -1.0 };
            let ec = if self.md == Mod::Bpsk {
                (sg(i) * q).clamp(-1.0, 1.0)
            } else {
                (sg(i) * q - sg(q) * i).clamp(-1.0, 1.0)
            };
            let ec = if ec.is_finite() { ec } else { 0.0 };
            self.freq += self.c_b * ec as f64 / self.sps_nom;
            self.phase += self.c_a * ec as f64;
            self.carrier_lock += 0.002 * ((1.0 - ec.abs()) - self.carrier_lock);
        }
        let ab = if qpsk {
            0.5 * (i.abs() + q.abs())
        } else {
            i.abs()
        };
        if ab.is_finite() {
            self.mean_abs += 0.003 * (ab - self.mean_abs);
            self.var_abs += 0.003 * ((ab - self.mean_abs) * (ab - self.mean_abs) - self.var_abs);
        }
        sink(i, q);
    }
}

/// Interpolation by two (fy3_rx.cpp's Interp2): every input sample is followed by the value half a
/// sample later (a Blackman windowed sinc over 32 samples); the even outputs are the input itself.
#[derive(Clone, Debug)]
struct Interp2 {
    g: [f32; 2 * IL],
    re: Vec<f32>,
    im: Vec<f32>,
    pos: usize,
}

const IL: usize = 16;

impl Interp2 {
    fn new() -> Self {
        let mut g = [0f32; 2 * IL];
        let mut sum = 0.0;
        for (k, v) in g.iter_mut().enumerate() {
            let d = (IL as f64 - 0.5) - k as f64;
            let r = d / IL as f64;
            let w = 0.42 + 0.5 * (PI * r).cos() + 0.08 * (2.0 * PI * r).cos();
            let x = (PI * d).sin() / (PI * d) * w;
            *v = x as f32;
            sum += x;
        }
        for v in g.iter_mut() {
            *v = (*v as f64 / sum) as f32;
        }
        Interp2 {
            g,
            re: vec![0.0; 4 * IL],
            im: vec![0.0; 4 * IL],
            pos: 0,
        }
    }
    fn clear(&mut self) {
        self.re.fill(0.0);
        self.im.fill(0.0);
        self.pos = 0;
    }
    #[inline]
    fn push(&mut self, x: Complex32) -> (Complex32, Complex32) {
        let n = 2 * IL;
        self.re[self.pos] = x.re;
        self.re[self.pos + n] = x.re;
        self.im[self.pos] = x.im;
        self.im[self.pos + n] = x.im;
        self.pos = if self.pos + 1 == n { 0 } else { self.pos + 1 };
        let r = &self.re[self.pos..self.pos + n];
        let i = &self.im[self.pos..self.pos + n];
        let (mut a, mut b) = (0f32, 0f32);
        for k in 0..n {
            a += r[k] * self.g[k];
            b += i[k] * self.g[k];
        }
        (Complex32::new(r[IL - 1], i[IL - 1]), Complex32::new(a, b))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interp2_follows_a_slow_tone() {
        let mut u = Interp2::new();
        let w = 0.3f64;
        let mut last = (Complex32::default(), Complex32::default());
        for n in 0..200 {
            let x = Complex32::new((w * n as f64).cos() as f32, (w * n as f64).sin() as f32);
            last = u.push(x);
        }
        // the outputs lag the input: y0 = x[n - 16], y1 = x[n - 15.5]
        let n = 199.0 - IL as f64;
        let e0 = Complex32::new((w * n).cos() as f32, (w * n).sin() as f32);
        let e1 = Complex32::new((w * (n + 0.5)).cos() as f32, (w * (n + 0.5)).sin() as f32);
        assert!((last.0 - e0).norm() < 1e-5);
        assert!((last.1 - e1).norm() < 0.01, "{:?} {:?}", last.1, e1);
    }
}
