// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The demodulator of the table links (port of core/src/sd3/sd3_demod.h, the wxsat demodulator with OQPSK and FSK added):
//! mixer, decimating FIR to about 4 samples a symbol, FFT carrier acquisition (the carrier for PM, the squared / fourth
//! power line for BPSK / QPSK / OQPSK), root raised cosine matched filter, a PLL or Costas loop, Gardner timing with cubic
//! interpolation. FSK: a discriminator with a slow DC (Doppler) removal, the matched filter and the same clock.

use crate::links::Mod;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_wxsat::util::{FirDec, RrcFilter, finite, loop_gains};
use rustfft::FftPlanner;
use std::f64::consts::PI;

const ACQ: usize = 1 << 15;

/// Where the demodulator's output goes.
pub trait DemodSink {
    /// One symbol, normalised to about +-1 (BPSK, PM, FSK: Q is 0).
    fn sym(&mut self, i: f32, q: f32);
    /// FSK with `raw_fsk` set: every discriminator sample (before the matched filter and the clock).
    fn fsk(&mut self, _f: f32) {}
}

pub struct Demod {
    pub in_rate: f64,
    pub sym: f64,
    pub dec_rate: f64,
    pub md: Mod,
    pub acquired: bool,
    pub cfo_coarse: f64,
    pub agc: f32,
    pub carrier_lock: f32,
    pub snr_db: f32,
    /// FSK: hand the discriminator samples to `DemodSink::fsk` instead of making symbols.
    pub raw_fsk: bool,
    offset_hz: f64,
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
    mean_abs: f32,
    var_abs: f32,
    prev_fsk: Complex32,
    fsk_dc: f32,
    fsk_avg: f32,
    prev_i: f32,
    oq_have: bool,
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
        let mut ratio = (rate / (4.0 * sym)).floor() as usize;
        if ratio < 2 {
            ratio = 1;
        }
        let dec_rate = rate / ratio as f64;
        let fir = (ratio > 1).then(|| FirDec::new(ratio, 0.5 / ratio as f64 * 0.95));
        let sps_nom = dec_rate / sym;
        let (c_a, c_b) = loop_gains(
            match md {
                Mod::Pm => 0.004 * (sps_nom / 4.0),
                Mod::Bpsk => 0.008,
                _ => 0.005,
            },
            0.707,
        );
        let (t_a, t_b) = loop_gains(if md == Mod::Fsk { 0.02 } else { 0.006 }, 0.9);
        let mut d = Demod {
            in_rate: rate,
            sym,
            dec_rate,
            md,
            acquired: false,
            cfo_coarse: 0.0,
            agc: 0.1,
            carrier_lock: 0.0,
            snr_db: 0.0,
            raw_fsk: false,
            offset_hz: 0.0,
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
            h: [Complex32::new(0.0, 0.0); 4],
            strobe_ph: 0,
            last_strobe: Complex32::new(0.0, 0.0),
            mid: Complex32::new(0.0, 0.0),
            mean_abs: 0.0,
            var_abs: 0.0,
            prev_fsk: Complex32::new(1.0, 0.0),
            fsk_dc: 0.0,
            fsk_avg: 0.0,
            prev_i: 0.0,
            oq_have: false,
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
        self.acquired = self.md == Mod::Fsk;
        self.acq.clear();
        self.cfo_coarse = 0.0;
        self.update_step();
        self.prev_fsk = Complex32::new(1.0, 0.0);
        self.fsk_dc = 0.0;
        self.fsk_avg = 0.0;
        self.prev_i = 0.0;
        self.oq_have = false;
        self.phase = 0.0;
        self.freq = 0.0;
        self.t = self.sps_nom / 2.0;
        self.strobe_ph = 0;
        self.last_strobe = Complex32::new(0.0, 0.0);
        self.mid = Complex32::new(0.0, 0.0);
        self.sps = self.sps_nom;
        self.agc = 0.1;
        self.carrier_lock = 0.0;
        self.snr_db = 0.0;
        self.mean_abs = 0.0;
        self.var_abs = 0.0;
    }

    /// Search the carrier again (BPSK, QPSK, PM).
    pub fn reacquire(&mut self) {
        self.acquired = self.md == Mod::Fsk;
        self.acq.clear();
    }

    /// The carrier offset found, Hz.
    pub fn current_cfo(&self) -> f64 {
        if self.md == Mod::Fsk {
            return self.fsk_dc as f64 * self.sym * 0.5;
        }
        self.cfo_coarse + self.freq * self.dec_rate / (2.0 * PI)
    }

    fn update_step(&mut self) {
        let w = -2.0 * PI * (self.offset_hz + self.cfo_coarse) / self.in_rate;
        self.step = Complex32::new(w.cos() as f32, w.sin() as f32);
    }

    pub fn feed(&mut self, x: &[Complex32], sink: &mut impl DemodSink) {
        for &xi in x {
            let xi = finite(xi);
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

    fn acquire(&mut self) {
        let n = ACQ;
        let mult = match self.md {
            Mod::Pm => 1.0,
            Mod::Bpsk => 2.0,
            _ => 4.0,
        };
        let mut buf: Vec<rustfft::num_complex::Complex<f32>> = self
            .acq
            .iter()
            .enumerate()
            .map(|(i, &v)| {
                let w = match self.md {
                    Mod::Pm => v,
                    Mod::Bpsk => v * v,
                    _ => (v * v) * (v * v),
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
        let max_hz = if self.md == Mod::Pm {
            (0.45 * self.dec_rate).min(0.45 * self.sym)
        } else {
            0.45 * self.dec_rate / mult
        };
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
        let peak = bv as f64 / (total / (2 * max_bin + 1) as f64).max(1e-9);
        if peak > 6.0 && bv.is_finite() {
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

    fn sample(&mut self, y: Complex32, sink: &mut impl DemodSink) {
        if !self.acquired {
            self.acq.push(y);
            if self.acq.len() >= ACQ {
                self.acquire();
                self.acq.clear();
            }
            return;
        }
        let v;
        if self.md == Mod::Fsk {
            let d = y * self.prev_fsk.conj();
            self.prev_fsk = y;
            let mut f = d.im.atan2(d.re) * (self.dec_rate / (PI * self.sym)) as f32;
            if !f.is_finite() {
                f = 0.0;
            }
            let dc_a = (1.0 / (60.0 * self.sps_nom)).min(0.5) as f32;
            self.fsk_dc += dc_a * (f - self.fsk_dc);
            f -= self.fsk_dc;
            if self.raw_fsk {
                sink.fsk(f);
                return;
            }
            self.fsk_avg += 0.002 * (f.abs() - self.fsk_avg);
            self.carrier_lock += 0.0005 * ((self.fsk_avg * 2.0).min(1.0) - self.carrier_lock);
            v = self.rrc.push(Complex32::new(f, 0.0), false);
        } else {
            let (s, c) = self.phase.sin_cos();
            let nco = Complex32::new(c as f32, -(s as f32));
            let w = y * nco;
            if self.md == Mod::Pm {
                let e = w.im.atan2(w.re) as f64;
                self.freq += self.c_b * e * 0.5;
                self.phase += self.freq + self.c_a * e * 0.5;
                let ce = e.cos() as f32;
                self.carrier_lock += 0.0005 * (ce * ce - self.carrier_lock);
                v = self.rrc.push(Complex32::new(w.im, 0.0), false);
            } else {
                self.phase += self.freq;
                v = self.rrc.push(w, true);
            }
            if !self.phase.is_finite() || !self.freq.is_finite() {
                self.phase = 0.0;
                self.freq = 0.0;
            }
            if self.phase > 2.0 * PI {
                self.phase -= 2.0 * PI;
            } else if self.phase < -2.0 * PI {
                self.phase += 2.0 * PI;
            }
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

    fn snr_update(&mut self, ab: f32) {
        if ab.is_finite() {
            self.mean_abs += 0.003 * (ab - self.mean_abs);
            self.var_abs += 0.003 * ((ab - self.mean_abs) * (ab - self.mean_abs) - self.var_abs);
        }
        self.snr_db = 10.0
            * (self.mean_abs * self.mean_abs / (2.0 * self.var_abs).max(1e-6))
                .max(1e-3)
                .log10();
    }

    fn event(&mut self, a: Complex32, sink: &mut impl DemodSink) {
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
        // OQPSK: the Q rail is half a symbol away from I
        let q = if self.md == Mod::Oqpsk {
            self.mid.im
        } else {
            a.im
        } / self.agc;
        if self.md == Mod::Fsk {
            self.snr_update(i.abs());
            sink.sym(i, 0.0);
            return;
        }
        if self.md != Mod::Pm {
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
        let two = matches!(self.md, Mod::Qpsk | Mod::Oqpsk);
        self.snr_update(if two {
            0.5 * (i.abs() + q.abs())
        } else {
            i.abs()
        });
        if self.md == Mod::Oqpsk {
            // I of the last strobe with the Q between the strobes
            if self.oq_have {
                sink.sym(self.prev_i, q);
            }
            self.prev_i = i;
            self.oq_have = true;
        } else {
            sink.sym(i, if two { q } else { 0.0 });
        }
    }
}
