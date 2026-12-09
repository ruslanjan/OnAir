// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared signal processing of the HF modes taken over from Rivet (port of `core/src/x40/x40_rivet.h`): XPA, XPA2,
//! CROWD36, FSK200/500, FSK200/1000 and GW FSK. The protocol tables and message logic of those modes are ported from
//! Rivet (Java):
//!   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//!   This program comes with ABSOLUTELY NO WARRANTY.
//! The signal processing here is new code: the channel is searched for the whole tone set on a long averaged spectrum
//! (any offset), the last seconds are replayed once the tones are found, every tone has its own sliding matched filter and
//! the symbol clock follows the peak of the filter outputs. Upper sideband reception puts an audio tone f at +f Hz.

use crate::common::*;
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const WORK: f64 = 8_000.0;
pub const CUT: f64 = 3_400.0;
/// The input rate of every Rivet mode.
pub const RATE: f64 = 8_000.0;

/// The search of a continuous mode.
#[derive(Clone, Default)]
pub struct Search {
    pub tones: Vec<f64>,
    pub min_ratio: f64,
    pub half_w: f64,
    pub guard_step: f64,
    pub guards: usize,
    pub min_z: f64,
    pub lo: f64,
    pub hi: f64,
    pub track: f64,
    pub replay_sec: f64,
    pub periodic: bool,
    pub spacing: f64,
}

/// What the frame tells a mode.
#[derive(Clone, Copy, Default)]
pub struct Ctx {
    pub locked: bool,
    pub df: f64,
    pub last: Fit,
    pub rate: f64,
}

impl Ctx {
    pub fn snr_db(&self) -> f32 {
        (10.0 * self.last.snr3k.max(1e-6).log10()) as f32
    }
}

/// The mode-specific part of a continuous Rivet mode.
pub trait ContMode: Send {
    fn search(&self) -> Search;
    fn setup(&mut self, rate: f64);
    fn restart(&mut self);
    fn sample(&mut self, y: C32, c: &Ctx, out: &mut Sink);
    fn lost(&mut self, c: &Ctx, out: &mut Sink);
    fn fill(&self, c: &Ctx, t: &mut Tel);
}

/// The frame of the continuous modes: the channel at about 8 ksps, the long spectrum searched for the tone set about
/// once a second; once found, the last `replay_sec` seconds and everything after go through the mode, mixed so that the
/// tones sit at their nominal frequencies. When the tones are gone for four searches the mode is told the signal is lost.
pub struct Continuous<M: ContMode> {
    pub m: M,
    dec: Decimator,
    psd: Psd,
    hist: VecDeque<C32>,
    s: Search,
    c: Ctx,
    ph: f64,
    misses: u32,
    seg_count: u64,
}

impl<M: ContMode> Continuous<M> {
    pub fn new(m: M) -> Self {
        Continuous {
            m,
            dec: Decimator::default(),
            psd: Psd::default(),
            hist: VecDeque::new(),
            s: Search::default(),
            c: Ctx::default(),
            ph: 0.0,
            misses: 0,
            seg_count: 0,
        }
    }
    fn mix_out(m: &mut M, ph: &mut f64, c: &Ctx, v: C32, out: &mut Sink) {
        let lo = C32::new(ph.cos() as f32, -ph.sin() as f32);
        *ph += 2.0 * PI * c.df / c.rate;
        if *ph > PI {
            *ph -= 2.0 * PI;
        } else if *ph < -PI {
            *ph += 2.0 * PI;
        }
        m.sample(v * lo, c, out);
    }
    fn step(&mut self, a: C32, out: &mut Sink) {
        self.hist.push_back(a);
        let cap = (self.s.replay_sec * self.c.rate) as usize;
        while self.hist.len() > cap {
            self.hist.pop_front();
        }
        if self.c.locked {
            let c = self.c;
            Self::mix_out(&mut self.m, &mut self.ph, &c, a, out);
        }
        if !self.psd.push(a) {
            return;
        }
        self.seg_count += 1;
        if self.c.locked && self.seg_count & 1 == 1 {
            return;
        }
        let s = &self.s;
        let mut f = fit_comb(
            &self.psd,
            &s.tones,
            s.half_w,
            s.guard_step,
            s.guards,
            s.min_z,
            s.lo,
            s.hi,
            4,
        );
        if f.ratio < s.min_ratio {
            f.found = false;
        }
        self.c.last = f;
        if !self.c.locked {
            if f.found {
                self.c.locked = true;
                self.c.df = f.df;
                self.ph = 0.0;
                self.misses = 0;
                self.m.restart();
                out.energy();
                let c = self.c;
                for i in 0..self.hist.len() {
                    let v = self.hist[i];
                    Self::mix_out(&mut self.m, &mut self.ph, &c, v, out);
                }
            }
            return;
        }
        if !f.found {
            self.misses += 1;
            if self.misses >= 4 {
                let c = self.c;
                self.m.lost(&c, out);
                self.c.locked = false;
                self.m.restart();
            }
            return;
        }
        self.misses = 0;
        let mut d = f.df - self.c.df;
        if s.periodic && s.spacing > 0.0 {
            d -= s.spacing * (d / s.spacing).round();
        }
        if d.abs() <= s.track {
            self.c.df += 0.5 * d;
        }
    }
}

impl<M: ContMode> Decoder for Continuous<M> {
    fn configure(&mut self, fs: f64) -> bool {
        let Some(rate) = front(&mut self.dec, fs) else {
            return false;
        };
        self.c.rate = rate;
        self.psd.configure(rate, 1.0 / 16.0, 1.0);
        self.m.setup(rate);
        self.s = self.m.search();
        if self.s.min_ratio <= 0.0 {
            self.s.min_ratio = 1.0;
        }
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.psd.reset();
        self.hist.clear();
        self.c.locked = false;
        self.c.df = 0.0;
        self.c.last = Fit::default();
        self.ph = 0.0;
        self.misses = 0;
        self.seg_count = 0;
        self.m.restart();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(a) = self.dec.push(s) {
                self.step(a, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        self.m.fill(&self.c, t);
    }
}

mod filters;
mod search;
mod signal;
pub use filters::*;
pub use search::*;
pub use signal::*;
