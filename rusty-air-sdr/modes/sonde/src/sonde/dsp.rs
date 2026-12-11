// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Filters and the symbol slicer of the radiosonde channel: Kaiser low-pass taps, and a hard / soft symbol slicer with timing
//! recovery on the smoothed FM discriminator (optionally deciding the symbol from the two tone energies, or from 1200 / 2200 Hz
//! AFSK tones in the discriminator output).

use num_complex::Complex64;
use rusty_air_sdr_dsp::Complex32;
use std::f64::consts::PI;

fn bessel_i0(x: f64) -> f64 {
    let (mut sum, mut term) = (1.0, 1.0);
    let q = x * x / 4.0;
    for k in 1..60 {
        term *= q / (k * k) as f64;
        sum += term;
        if term < 1e-12 * sum {
            break;
        }
    }
    sum
}

/// Windowed sinc low-pass (Kaiser), unity gain at DC; `fc` in cycles per sample.
pub fn kaiser_lowpass(taps: usize, fc: f64, beta: f64) -> Vec<f32> {
    let taps = taps.max(1);
    let mid = (taps - 1) as f64 / 2.0;
    let i0b = bessel_i0(beta);
    let t: Vec<f64> = (0..taps)
        .map(|k| {
            let x = k as f64 - mid;
            let a = 2.0 * PI * fc * x;
            let sinc = if a.abs() < 1e-12 { 1.0 } else { a.sin() / a };
            let r = if mid > 0.0 { x / mid } else { 0.0 };
            sinc * bessel_i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0b
        })
        .collect();
    let sum: f64 = t.iter().sum();
    t.iter().map(|v| (v / sum) as f32).collect()
}

/// Symbol slicer with timing recovery (see the module text).
pub struct SymbolChain {
    fs: f64,
    baud: f64,
    dp: f64,
    dp0: f64,
    ph: f64,
    win: Vec<f32>,
    wpos: usize,
    wsum: f64,
    prev: f32,
    have_prev: bool,
    n_trans: u64,
    n_out: u64,
    afsk: bool,
    midpoint: bool,
    dev_hz: f64,
    tu: Vec<Complex64>,
    tl: Vec<Complex64>,
    tpos: usize,
    su: Complex64,
    sl: Complex64,
    ph_u: f64,
    ph_l: f64,
    max: f32,
    min: f32,
    mid_c: f32,
    decay: f32,
    af_buf: Vec<f32>,
    af_pos: usize,
    af_rot: [Complex64; 2],
    af_end: [Complex64; 2],
    af: [Complex64; 2],
}

impl SymbolChain {
    /// `dev_hz` > 0: decide by tone energies at centre +- dev (not with AFSK or midpoint chains).
    pub fn new(fs: f64, baud: f64, afsk: bool, midpoint: bool, dev_hz: f64) -> SymbolChain {
        let dev_hz = if afsk || midpoint { 0.0 } else { dev_hz };
        let lw = ((fs / baud).round() as usize).max(2);
        let l = ((0.7 * fs / baud).round() as usize).max(1);
        let mut af_rot = [Complex64::new(1.0, 0.0); 2];
        let mut af_end = [Complex64::new(1.0, 0.0); 2];
        if afsk {
            for (t, f) in [1200.0f64, 2200.0].iter().enumerate() {
                let w = 2.0 * PI * f / fs;
                af_rot[t] = Complex64::new(w.cos(), -w.sin());
                let g = 0.99999f64.powi(lw as i32);
                af_end[t] = Complex64::new((w * lw as f64).cos() * g, -(w * lw as f64).sin() * g);
            }
        }
        SymbolChain {
            fs,
            baud,
            dp: baud / fs,
            dp0: baud / fs,
            ph: 0.0,
            win: vec![0.0; l],
            wpos: 0,
            wsum: 0.0,
            prev: 0.0,
            have_prev: false,
            n_trans: 0,
            n_out: 0,
            afsk,
            midpoint,
            dev_hz,
            tu: vec![Complex64::new(0.0, 0.0); lw],
            tl: vec![Complex64::new(0.0, 0.0); lw],
            tpos: 0,
            su: Complex64::new(0.0, 0.0),
            sl: Complex64::new(0.0, 0.0),
            ph_u: 0.0,
            ph_l: 0.0,
            max: 0.0,
            min: 0.0,
            mid_c: 0.0,
            decay: (baud / fs / 12.0) as f32,
            af_buf: vec![0.0; if afsk { lw } else { 1 }],
            af_pos: 0,
            af_rot,
            af_end,
            af: [Complex64::new(0.0, 0.0); 2],
        }
    }

    pub fn baud(&self) -> f64 {
        self.baud
    }
    pub fn midpoint(&self) -> bool {
        self.midpoint
    }
    pub fn tone_on(&self) -> bool {
        self.dev_hz > 0.0
    }

    pub fn reset(&mut self) {
        self.max = 0.0;
        self.min = 0.0;
        self.mid_c = 0.0;
        self.af_pos = 0;
        self.af_buf.fill(0.0);
        self.af = [Complex64::new(0.0, 0.0); 2];
        self.win.fill(0.0);
        self.wpos = 0;
        self.wsum = 0.0;
        self.prev = 0.0;
        self.have_prev = false;
        self.dp = self.dp0;
        self.ph = 0.0;
        self.su = Complex64::new(0.0, 0.0);
        self.sl = Complex64::new(0.0, 0.0);
        self.ph_u = 0.0;
        self.ph_l = 0.0;
        self.tpos = 0;
        self.tu.fill(Complex64::new(0.0, 0.0));
        self.tl.fill(Complex64::new(0.0, 0.0));
        self.n_trans = 0;
        self.n_out = 0;
    }

    /// With tone decisions: the complex sample and the discriminator mean, before every `step`.
    pub fn push_tone(&mut self, y: Complex32, dc: f32) {
        let c0 = if self.midpoint {
            f64::from(self.mid_c)
        } else {
            f64::from(dc)
        };
        let wu = 2.0 * PI * (c0 + self.dev_hz) / self.fs;
        let wl = 2.0 * PI * (c0 - self.dev_hz) / self.fs;
        self.ph_u = wrap(self.ph_u + wu);
        self.ph_l = wrap(self.ph_l + wl);
        let z = Complex64::new(f64::from(y.re), f64::from(y.im));
        let u = z * Complex64::new(self.ph_u.cos(), -self.ph_u.sin());
        let l = z * Complex64::new(self.ph_l.cos(), -self.ph_l.sin());
        self.su += u - self.tu[self.tpos];
        self.sl += l - self.tl[self.tpos];
        self.tu[self.tpos] = u;
        self.tl[self.tpos] = l;
        self.tpos += 1;
        if self.tpos == self.tu.len() {
            self.tpos = 0;
        }
    }

    fn afsk_step(&mut self, x: f32) -> f32 {
        let old = self.af_buf[self.af_pos];
        self.af_buf[self.af_pos] = x;
        self.af_pos += 1;
        if self.af_pos == self.af_buf.len() {
            self.af_pos = 0;
        }
        for t in 0..2 {
            self.af[t] = self.af[t] * self.af_rot[t] * 0.99999 + f64::from(x)
                - self.af_end[t] * f64::from(old);
        }
        let a = self.af[0].norm_sqr();
        let b = self.af[1].norm_sqr();
        ((a - b) / (a + b + 1e-6)) as f32
    }

    /// One discriminator sample (Hz) and the slicing threshold; appends symbols (and soft values).
    pub fn step(&mut self, d: f32, thr: f32, syms: &mut Vec<u8>, soft: Option<&mut Vec<f32>>) {
        let (mut d, mut thr) = (d, thr);
        if self.afsk {
            d = self.afsk_step(d - thr);
            thr = 0.0;
        } else if self.midpoint {
            let v = (self.wsum / self.win.len() as f64) as f32;
            if v > self.max {
                self.max = v;
            } else {
                self.max -= (self.max - v) * self.decay;
            }
            if v < self.min {
                self.min = v;
            } else {
                self.min += (v - self.min) * self.decay;
            }
            thr = 0.5 * (self.max + self.min);
            self.mid_c = thr;
        }
        self.wsum += f64::from(d - self.win[self.wpos]);
        self.win[self.wpos] = d;
        self.wpos += 1;
        if self.wpos == self.win.len() {
            self.wpos = 0;
        }
        let s = (self.wsum / self.win.len() as f64) as f32 - thr;
        let ph_prev = self.ph;
        self.ph += self.dp;
        if self.ph >= 1.0 {
            self.ph -= 1.0;
        }
        if self.have_prev && ((self.prev < 0.0) != (s < 0.0)) {
            let tc = f64::from(self.prev / (self.prev - s));
            let mut pc = ph_prev + self.dp * tc;
            if pc >= 1.0 {
                pc -= 1.0;
            }
            let e = if pc > 0.5 { pc - 1.0 } else { pc };
            let g = 0.04 + 0.4 / (1.0 + 0.25 * self.n_trans as f64);
            self.ph -= g * e;
            self.dp -= 0.002 * g * e;
            let lim = self.dp0 * 0.02;
            self.dp = self.dp.clamp(self.dp0 - lim, self.dp0 + lim);
            if !(self.ph.is_finite()) {
                self.ph = 0.0;
            }
            if self.ph < 0.0 {
                self.ph += 1.0;
            }
            if self.ph >= 1.0 {
                self.ph -= 1.0;
            }
            self.n_trans += 1;
        }
        if self.dev_hz > 0.0 {
            // the smoothed discriminator lags by 0.35 symbol: the whole symbol ends at phase 0.65
            if ph_prev < 0.65 && self.ph >= 0.65 && self.ph - ph_prev < 0.5 {
                let eu = self.su.norm_sqr();
                let el = self.sl.norm_sqr();
                syms.push(u8::from(eu > el));
                self.n_out += 1;
                if let Some(sv) = soft {
                    sv.push(((eu - el) / (eu + el + 1e-30)) as f32);
                }
            }
        } else if ph_prev < 0.5 && self.ph >= 0.5 && self.ph - ph_prev < 0.5 {
            let fr = if self.dp > 0.0 {
                (0.5 - ph_prev) / (self.ph - ph_prev)
            } else {
                1.0
            };
            let v = if self.have_prev {
                self.prev + fr as f32 * (s - self.prev)
            } else {
                s
            };
            syms.push(u8::from(v > 0.0));
            self.n_out += 1;
            if let Some(sv) = soft {
                sv.push(if self.midpoint {
                    v / (0.5 * (self.max - self.min)).max(1e-3)
                } else {
                    v
                });
            }
        }
        self.prev = s;
        self.have_prev = true;
    }
}

fn wrap(p: f64) -> f64 {
    if p > PI {
        p - 2.0 * PI
    } else if p < -PI {
        p + 2.0 * PI
    } else {
        p
    }
}
