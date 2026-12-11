// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The 1200 Bd AFSK path of VHF DSC (channel 70) and ATIS: an FM discriminator at 24 kHz (with a narrow channel
//! filter and a carrier follow-up in front of it), then a two-tone correlator over one symbol with a counter symbol
//! clock that leans by one sample towards the cleanest phase. Port of ToneSlicer and VhfSlicer of
//! core/src/marine/marine_dsp.cpp.

use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

/// Rate of the VHF path.
pub const BASE_RATE: f64 = 24_000.0;

/// Two-tone correlator with a symbol clock: one soft decision per symbol, positive = the first tone.
#[derive(Debug, Clone)]
pub struct ToneSlicer {
    sps: usize,
    w1: f64,
    w2: f64,
    ph1: f64,
    ph2: f64,
    r1: Vec<Complex32>,
    r2: Vec<Complex32>,
    s1: Complex32,
    s2: Complex32,
    idx: usize,
    n: u64,
    avg: Vec<f32>,
    cnt_sym: usize,
    period: usize,
}

impl ToneSlicer {
    pub fn new(fs: f64, f1: f64, f2: f64, sps: usize) -> ToneSlicer {
        let sps = sps.max(2);
        ToneSlicer {
            sps,
            w1: 2.0 * PI * f1 / fs,
            w2: 2.0 * PI * f2 / fs,
            ph1: 0.0,
            ph2: 0.0,
            r1: vec![Complex32::default(); sps],
            r2: vec![Complex32::default(); sps],
            s1: Complex32::default(),
            s2: Complex32::default(),
            idx: 0,
            n: 0,
            avg: vec![0.0; sps],
            cnt_sym: 0,
            period: sps,
        }
    }

    pub fn reset(&mut self) {
        *self = ToneSlicer {
            ph1: 0.0,
            ph2: 0.0,
            r1: vec![Complex32::default(); self.sps],
            r2: vec![Complex32::default(); self.sps],
            s1: Complex32::default(),
            s2: Complex32::default(),
            idx: 0,
            n: 0,
            avg: vec![0.0; self.sps],
            cnt_sym: 0,
            period: self.sps,
            ..*self
        };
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

    /// One sample; Some(soft) at a symbol decision.
    pub fn push(&mut self, x: f32) -> Option<f32> {
        let m1 = Complex32::new(self.ph1.cos() as f32, -self.ph1.sin() as f32);
        let m2 = Complex32::new(self.ph2.cos() as f32, -self.ph2.sin() as f32);
        self.ph1 = Self::wrap(self.ph1 + self.w1);
        self.ph2 = Self::wrap(self.ph2 + self.w2);
        let p1 = m1 * x;
        let p2 = m2 * x;
        self.s1 += p1 - self.r1[self.idx];
        self.s2 += p2 - self.r2[self.idx];
        self.r1[self.idx] = p1;
        self.r2[self.idx] = p2;
        self.idx = (self.idx + 1) % self.sps;
        self.n += 1;
        if (self.n & 4095) == 0 {
            // exact sums again: the running sum drifts slowly
            self.s1 = self.r1.iter().sum();
            self.s2 = self.r2.iter().sum();
        }
        let e1 = self.s1.norm_sqr();
        let e2 = self.s2.norm_sqr();
        let mut d = (e1 - e2) / (e1 + e2 + 1e-20);
        if !d.is_finite() {
            d = 0.0;
        }
        let q = (self.n % self.sps as u64) as usize;
        self.avg[q] += 0.01 * (d.abs() - self.avg[q]);
        // the symbol clock is a counter: a decision every `period` samples; the period is sps, plus or minus one
        // towards the phase where the averaged |d| peaks (only when that peak is clear)
        self.cnt_sym += 1;
        if self.cnt_sym >= self.period {
            self.cnt_sym = 0;
            let s = self.sps;
            let (mut bv, mut bi) = (-1.0f32, 0usize);
            for i in 0..s {
                let v = self.avg[(i + s - 1) % s] + 2.0 * self.avg[i] + self.avg[(i + 1) % s];
                if v > bv {
                    bv = v;
                    bi = i;
                }
            }
            self.period = s;
            if bv > 4.0 * 0.55 {
                let mut diff = bi as i64 - q as i64;
                let h = (s / 2) as i64;
                if diff > h {
                    diff -= s as i64;
                } else if diff < -h {
                    diff += s as i64;
                }
                self.period = (s as i64 + diff.signum()) as usize;
            }
            return Some(d);
        }
        None
    }
}

/// FM discriminator and the 1300 / 2100 Hz slicer of the 24 kHz VHF stream (soft > 0 = 1300 Hz = Y).
#[derive(Debug, Clone)]
pub struct VhfSlicer {
    prev: Complex32,
    lp1: f32,
    lp2: f32,
    zi: [[f32; 2]; 2],
    zq: [[f32; 2]; 2],
    afc_hz: f64,
    afc_ph: f64,
    afc_mean: f64,
    slicer: ToneSlicer,
}

impl Default for VhfSlicer {
    fn default() -> Self {
        Self::new()
    }
}

impl VhfSlicer {
    pub fn new() -> VhfSlicer {
        VhfSlicer {
            prev: Complex32::default(),
            lp1: 0.0,
            lp2: 0.0,
            zi: [[0.0; 2]; 2],
            zq: [[0.0; 2]; 2],
            afc_hz: 0.0,
            afc_ph: 0.0,
            afc_mean: 0.0,
            slicer: ToneSlicer::new(BASE_RATE, 1300.0, 2100.0, 20),
        }
    }

    pub fn reset(&mut self) {
        *self = VhfSlicer::new();
    }

    /// The carrier error the follow-up has measured, Hz.
    pub fn afc_hz(&self) -> f64 {
        self.afc_hz
    }

    fn disc(&mut self, mut x: Complex32) -> f32 {
        // 2 pole Butterworth low-pass at 4.5 kHz (bilinear), two sections, after the carrier follow-up
        const B0: f32 = 0.186694;
        const B1: f32 = 0.373389;
        const B2: f32 = 0.186694;
        const A1: f32 = -0.462938;
        const A2: f32 = 0.209715;
        self.afc_ph += 2.0 * PI * self.afc_hz / BASE_RATE;
        self.afc_ph = ToneSlicer::wrap(self.afc_ph);
        x *= Complex32::new(self.afc_ph.cos() as f32, -self.afc_ph.sin() as f32);
        let (mut xr, mut xi) = (x.re, x.im);
        for k in 0..2 {
            let yr = B0 * xr + self.zi[k][0];
            self.zi[k][0] = B1 * xr - A1 * yr + self.zi[k][1];
            self.zi[k][1] = B2 * xr - A2 * yr;
            xr = yr;
            let yi = B0 * xi + self.zq[k][0];
            self.zq[k][0] = B1 * xi - A1 * yi + self.zq[k][1];
            self.zq[k][1] = B2 * xi - A2 * yi;
            xi = yi;
        }
        let x = Complex32::new(xr, xi);
        if !(x.re.is_finite() && x.im.is_finite()) {
            self.reset();
            return 0.0;
        }
        let d = x * self.prev.conj();
        self.prev = x;
        let hz = d.im.atan2(d.re) * (BASE_RATE / (2.0 * PI)) as f32;
        // the mean of the discriminator is the carrier error (mark and space are equally often on the air)
        self.afc_mean += (f64::from(hz) - self.afc_mean) * (1.0 / 1200.0);
        self.afc_hz = (self.afc_hz + self.afc_mean * (1.0 / 12000.0)).clamp(-4000.0, 4000.0);
        self.lp1 += 0.5 * (hz - self.lp1);
        self.lp2 += 0.5 * (self.lp1 - self.lp2);
        self.lp2 * 0.0003 // about +-1 for a deviation of +-3 kHz
    }

    /// 24 kHz complex in, a soft decision per symbol out.
    pub fn process(&mut self, x: &[Complex32], bits: &mut Vec<f32>) {
        for &v in x {
            let a = self.disc(v);
            if let Some(s) = self.slicer.push(a) {
                bits.push(s);
            }
        }
    }
}
