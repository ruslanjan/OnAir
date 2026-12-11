// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! 2-FSK front of the CIS FSK kinds (BEE, CIS-14): the tone pair search on the averaged spectrum and one
//! demodulator per symbol rate (port of FskDemod / FskFront in core/src/cishf/cishf_dsp.cpp).

use crate::dsp::{Psd, RATE, snr_db_of};
use num_complex::Complex64;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

#[derive(Clone)]
pub struct FskDemod {
    pub baud: f64,
    sps: f64,
    rh: Vec<Complex32>,
    rl: Vec<Complex32>,
    idx: usize,
    sh: Complex64,
    sl: Complex64,
    ph: f64,
    prev_d: f64,
    transitions: u32,
    pub eye: f64,
    n: u64,
}

impl FskDemod {
    pub fn new(baud: f64) -> Self {
        let sps = RATE / baud;
        let l = (sps.round() as usize).max(4);
        FskDemod {
            baud,
            sps,
            rh: vec![Complex32::default(); l],
            rl: vec![Complex32::default(); l],
            idx: 0,
            sh: Complex64::default(),
            sl: Complex64::default(),
            ph: 0.0,
            prev_d: 0.0,
            transitions: 0,
            eye: 0.0,
            n: 0,
        }
    }
    /// hi / lo: the input mixed down by the upper and the lower tone. Returns Some(1 / 0) for a bit (1 = the higher tone).
    pub fn push(&mut self, hi: Complex32, lo: Complex32) -> Option<u8> {
        let c = |v: Complex32| Complex64::new(v.re as f64, v.im as f64);
        self.sh += c(hi) - c(self.rh[self.idx]);
        self.sl += c(lo) - c(self.rl[self.idx]);
        self.rh[self.idx] = hi;
        self.rl[self.idx] = lo;
        self.idx += 1;
        if self.idx == self.rh.len() {
            self.idx = 0;
        }
        self.n += 1;
        if self.n & 0xFFFFF == 0 {
            self.sh = self.rh.iter().map(|&v| c(v)).sum();
            self.sl = self.rl.iter().map(|&v| c(v)).sum();
        }
        let (eh, el) = (self.sh.norm_sqr(), self.sl.norm_sqr());
        let d = (eh - el) / (eh + el + 1e-30);
        if (d > 0.0) != (self.prev_d > 0.0) {
            let g = if self.transitions < 30 { 0.35 } else { 0.08 };
            self.ph -= g * (self.ph - 0.5);
            self.transitions = self.transitions.saturating_add(1);
        }
        self.prev_d = d;
        self.ph += 1.0 / self.sps;
        if self.ph >= 1.0 {
            self.ph -= 1.0;
            self.eye = 0.97 * self.eye + 0.03 * d.abs();
            return Some(u8::from(d > 0.0));
        }
        None
    }
}

pub struct FskFront {
    psd: Psd,
    bauds: Vec<f64>,
    def_bauds: Vec<f64>,
    dem: Vec<FskDemod>,
    locked: bool,
    centre: f64,
    shift: f64,
    cand_c: f64,
    cand_s: f64,
    cand_n: u32,
    lost: u32,
    pc: f64,
    pd: f64,
    snr: f64,
    forced_shift: f64,
}

impl FskFront {
    pub fn new(bauds: &[f64]) -> Self {
        let mut f = FskFront {
            psd: Psd::new(0.25),
            bauds: bauds.to_vec(),
            def_bauds: bauds.to_vec(),
            dem: Vec::new(),
            locked: false,
            centre: 0.0,
            shift: 0.0,
            cand_c: 0.0,
            cand_s: 0.0,
            cand_n: 0,
            lost: 0,
            pc: 0.0,
            pd: 0.0,
            snr: 0.0,
            forced_shift: 0.0,
        };
        f.reset();
        f
    }
    pub fn reset(&mut self) {
        self.psd.reset();
        self.locked = false;
        self.centre = 0.0;
        self.shift = 0.0;
        self.cand_c = 0.0;
        self.cand_s = 0.0;
        self.cand_n = 0;
        self.lost = 0;
        self.pc = 0.0;
        self.pd = 0.0;
        self.snr = 0.0;
        self.dem = self.bauds.iter().map(|&b| FskDemod::new(b)).collect();
    }
    pub fn set_forced(&mut self, baud: f64, shift: f64) {
        self.forced_shift = if shift.is_finite() && shift > 0.0 {
            shift.min(4000.0)
        } else {
            0.0
        };
        self.bauds = if (5.0..=1200.0).contains(&baud) {
            vec![baud]
        } else {
            self.def_bauds.clone()
        };
        self.reset();
    }
    /// `on_bit(demod index, bit)` for every bit of every demodulator. The input is cut at the spectrum's frames and each
    /// piece is demodulated before the spectrum sees it, so the bits do not depend on the input block size.
    pub fn push(&mut self, x: &[Complex32], mut on_bit: impl FnMut(usize, u8)) {
        let mut x = x;
        while !x.is_empty() {
            let n = x.len().min(self.psd.until_frame());
            let (piece, rest) = x.split_at(n);
            x = rest;
            self.demod(piece, &mut on_bit);
            if self.psd.push(piece) && self.psd.frames() >= 3 {
                self.search();
            }
        }
    }
    fn demod(&mut self, x: &[Complex32], on_bit: &mut impl FnMut(usize, u8)) {
        if !self.locked {
            return;
        }
        // phase accumulators: a new centre or shift estimate changes the rate, not the phase (the C++ computed the phase
        // as w * t, so every re-estimate made a phase jump that could flip a bit)
        let wc = 2.0 * PI * self.centre / RATE;
        let wd = PI * self.shift / RATE;
        for &v in x {
            let a = self.pc;
            let base = v * Complex32::new(a.cos() as f32, -a.sin() as f32);
            let b = self.pd;
            let r = Complex32::new(b.cos() as f32, -b.sin() as f32);
            let hi = base * r;
            let lo = base * r.conj();
            for (k, d) in self.dem.iter_mut().enumerate() {
                if let Some(bit) = d.push(hi, lo) {
                    on_bit(k, bit);
                }
            }
            self.pc = (self.pc + wc) % (2.0 * PI);
            self.pd = (self.pd + wd) % (2.0 * PI);
        }
    }
    pub fn locked(&self) -> bool {
        self.locked
    }
    pub fn centre(&self) -> f64 {
        self.centre
    }
    pub fn shift(&self) -> f64 {
        self.shift
    }
    pub fn snr_db(&self) -> f64 {
        self.snr
    }
    pub fn demods(&self) -> &[FskDemod] {
        &self.dem
    }
    pub fn best_demod(&self) -> usize {
        let mut b = 0;
        for i in 1..self.dem.len() {
            if self.dem[i].eye > self.dem[b].eye + 0.02 {
                b = i;
            }
        }
        b
    }
    fn lose(&mut self) {
        self.lost += 1;
        if self.lost > 6 {
            self.locked = false;
        }
    }
    fn search(&mut self) {
        let nz = self.psd.noise();
        let (mut f1, mut p1) = self.psd.peak(150.0, 5500.0);
        if p1 < 12.0 * nz {
            self.lose();
            return;
        }
        let f2;
        let mut p2;
        if self.forced_shift > 0.0 {
            // the shift is known: the pair of tones that holds the most power (the strongest line alone can be a side line)
            let h = self.forced_shift / 2.0;
            let (mut best_c, mut best_e) = (f1, -1.0);
            let mut c = (150.0 + h).max(f1 - self.forced_shift - 60.0);
            let end = (5500.0 - h).min(f1 + self.forced_shift + 60.0);
            while c <= end {
                let e = self.psd.band(c - h - 30.0, c - h + 30.0)
                    + self.psd.band(c + h - 30.0, c + h + 30.0);
                if e > best_e {
                    best_e = e;
                    best_c = c;
                }
                c += self.psd.bin_hz();
            }
            f1 = best_c - h;
            f2 = best_c + h;
            p1 = self.psd.at(f1);
            p2 = self.psd.at(f2);
            if p1 < p2 {
                std::mem::swap(&mut p1, &mut p2);
            }
        } else {
            let (f, p) = self.psd.peak_ex(
                (f1 - 1100.0).max(100.0),
                (f1 + 1100.0).min(5800.0),
                f1 - 55.0,
                f1 + 55.0,
            );
            f2 = f;
            p2 = p;
        }
        if p2 < 6.0 * nz || p2 < p1 * 0.08 {
            self.lose();
            return;
        }
        self.lost = 0;
        let c = 0.5 * (f1 + f2);
        let s = (f1 - f2).abs();
        self.snr = snr_db_of(&self.psd, c - s / 2.0 - 40.0, c + s / 2.0 + 40.0);
        let same =
            |me: &Self| me.cand_n > 0 && (c - me.cand_c).abs() < 6.0 && (s - me.cand_s).abs() < 8.0;
        if !self.locked {
            if same(self) {
                self.cand_n += 1;
            } else {
                self.cand_c = c;
                self.cand_s = s;
                self.cand_n = 1;
            }
            if self.cand_n >= 2 {
                self.centre = c;
                self.shift = s;
                self.locked = true;
            }
        } else if (c - self.centre).abs() > 12.0 || (s - self.shift).abs() > 15.0 {
            if same(self) {
                self.cand_n += 1;
            } else {
                self.cand_c = c;
                self.cand_s = s;
                self.cand_n = 1;
            }
            if self.cand_n >= 3 {
                self.centre = c;
                self.shift = s;
                self.cand_n = 0;
            }
        } else {
            self.centre += 0.1 * (c - self.centre);
            self.shift += 0.1 * (s - self.shift);
        }
    }
}
