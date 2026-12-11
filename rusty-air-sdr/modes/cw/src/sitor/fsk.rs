// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! 100 Bd / 170 Hz FSK front end (new code in the place of the marine Front, Spectrum::findFsk and FskSlicer of the
//! C++): a 4096-point averaged spectrum finds the tone pair anywhere in the band, the pair is mixed to +-85 Hz, each
//! tone's energy is summed over one bit, and the bit clock is the phase where the decisions are cleanest.

use crate::common::{FftPlan, hann};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

const N: usize = 4096;
const HOP: usize = 2048;
const DEC: usize = 10; // 12 kHz -> 1200 Hz decisions, 12 a bit

/// The pair found.
#[derive(Debug, Clone, Copy, Default)]
pub struct FskInfo {
    pub found: bool,
    pub centre_hz: f64,
    pub snr_db: f64,
}

pub struct FskFront {
    rate: f64,
    shift: f64,
    baud: f64,
    fft: FftPlan,
    win: Vec<f32>,
    fin: Vec<Complex32>,
    fbuf: Vec<Complex32>,
    avg: Vec<f32>,
    frames: u32,
    pub info: FskInfo,
    centre: f64,
    // slicer
    ph_hi: f64,
    ph_lo: f64,
    spb: usize,
    ring_hi: Vec<Complex32>,
    ring_lo: Vec<Complex32>,
    rpos: usize,
    sum_hi: Complex32,
    sum_lo: Complex32,
    nsum: u32,
    dec: usize,
    sps: usize,
    bins: Vec<f32>,
    ph: usize,
    idx: usize,
    since: usize,
}

impl FskFront {
    pub fn new(rate: f64, shift: f64, baud: f64) -> FskFront {
        let spb = (rate / baud).round().max(2.0) as usize;
        let sps = (spb / DEC).max(2);
        FskFront {
            rate,
            shift,
            baud,
            fft: FftPlan::new(N),
            win: hann(N),
            fin: Vec::with_capacity(2 * N),
            fbuf: vec![Complex32::default(); N],
            avg: vec![0.0; N],
            frames: 0,
            info: FskInfo::default(),
            centre: 0.0,
            ph_hi: 0.0,
            ph_lo: 0.0,
            spb,
            ring_hi: vec![Complex32::default(); spb],
            ring_lo: vec![Complex32::default(); spb],
            rpos: 0,
            sum_hi: Complex32::default(),
            sum_lo: Complex32::default(),
            nsum: 0,
            dec: 0,
            sps,
            bins: vec![0.0; sps],
            ph: 0,
            idx: 0,
            since: 0,
        }
    }

    pub fn baud(&self) -> f64 {
        self.baud
    }

    fn spectrum(&mut self) {
        for i in 0..N {
            self.fbuf[i] = self.fin[i] * self.win[i];
        }
        self.fft.run(&mut self.fbuf);
        let a = if self.frames < 4 { 0.5 } else { 0.15 };
        for i in 0..N {
            let p = self.fbuf[i].norm_sqr();
            self.avg[i] += a * (p - self.avg[i]);
            if !self.avg[i].is_finite() {
                self.avg[i] = 0.0;
            }
        }
        self.frames += 1;
        let bin = self.rate / N as f64;
        let mut srt = self.avg.clone();
        srt.select_nth_unstable_by(N / 2, f32::total_cmp);
        let noise = srt[N / 2].max(1e-30) as f64;
        let pk = |f: f64| -> f64 {
            let k = (f / bin).round() as isize;
            (k - 2..=k + 2)
                .map(|j| self.avg[j.rem_euclid(N as isize) as usize] as f64)
                .fold(0.0, f64::max)
        };
        let lim = 0.45 * self.rate - self.shift;
        let mut best = (0.0f64, 0.0f64);
        let mut f = -lim;
        while f <= lim {
            let s = pk(f - self.shift / 2.0).min(pk(f + self.shift / 2.0));
            if s > best.0 {
                best = (s, f);
            }
            f += bin;
        }
        let snr = 10.0 * (best.0 / noise).log10();
        if snr > 9.0 && self.frames >= 2 {
            // refine: the power-weighted centre of each tone
            let cen = |f0: f64| -> f64 {
                let k = (f0 / bin).round() as isize;
                let (mut s, mut w) = (0.0, 0.0);
                for j in k - 3..=k + 3 {
                    let p = self.avg[j.rem_euclid(N as isize) as usize] as f64;
                    s += p * j as f64 * bin;
                    w += p;
                }
                if w > 0.0 { s / w } else { f0 }
            };
            let c = 0.5 * (cen(best.1 - self.shift / 2.0) + cen(best.1 + self.shift / 2.0));
            let moved = !self.info.found || (c - self.info.centre_hz).abs() > 30.0;
            self.info = FskInfo {
                found: true,
                centre_hz: c,
                snr_db: snr,
            };
            if moved {
                self.centre = c;
            } else {
                self.centre += 0.2 * (c - self.centre);
            }
        } else if self.frames > 8 {
            self.info.found = false;
        }
    }

    /// 12 kHz complex in; one soft decision per bit out (positive: the higher tone).
    pub fn process(&mut self, x: &[Complex32], bits: &mut Vec<f32>) {
        for &v in x {
            self.fin.push(v);
            if self.fin.len() >= N {
                self.spectrum();
                self.fin.drain(..HOP);
            }
            if !self.info.found {
                continue;
            }
            let fh = self.centre + self.shift / 2.0;
            let fl = self.centre - self.shift / 2.0;
            self.ph_hi = (self.ph_hi - 2.0 * PI * fh / self.rate) % (2.0 * PI);
            self.ph_lo = (self.ph_lo - 2.0 * PI * fl / self.rate) % (2.0 * PI);
            let h = v * Complex32::new(self.ph_hi.cos() as f32, self.ph_hi.sin() as f32);
            let l = v * Complex32::new(self.ph_lo.cos() as f32, self.ph_lo.sin() as f32);
            self.sum_hi += h - self.ring_hi[self.rpos];
            self.sum_lo += l - self.ring_lo[self.rpos];
            self.ring_hi[self.rpos] = h;
            self.ring_lo[self.rpos] = l;
            self.rpos = (self.rpos + 1) % self.spb;
            self.nsum += 1;
            if self.nsum >= 4096 {
                // the running sums drift with rounding: start them again from the ring
                self.nsum = 0;
                self.sum_hi = self.ring_hi.iter().sum();
                self.sum_lo = self.ring_lo.iter().sum();
            }
            self.dec += 1;
            if self.dec < DEC {
                continue;
            }
            self.dec = 0;
            let (a, b) = (self.sum_hi.norm_sqr(), self.sum_lo.norm_sqr());
            let s = if a + b > 0.0 { (a - b) / (a + b) } else { 0.0 };
            let s = if s.is_finite() { s } else { 0.0 };
            // the clock from the tone power difference: silence between the bursts of an ARQ link weighs nothing
            let bn = &mut self.bins[self.ph];
            let w = (a - b).abs();
            *bn += 0.02 * (if w.is_finite() { w } else { 0.0 } - *bn);
            self.since += 1;
            if self.ph == self.idx && self.since > self.sps / 2 {
                self.since = 0;
                bits.push(s);
                let mut best = 0;
                for k in 1..self.sps {
                    if self.bins[k] > self.bins[best] {
                        best = k;
                    }
                }
                // follow the clock one step at a time
                let d = (best + self.sps - self.idx) % self.sps;
                if d != 0 && self.bins[best] > self.bins[self.idx] * 1.05 {
                    self.idx = if d <= self.sps / 2 {
                        (self.idx + 1) % self.sps
                    } else {
                        (self.idx + self.sps - 1) % self.sps
                    };
                }
            }
            self.ph = (self.ph + 1) % self.sps;
        }
    }
}
