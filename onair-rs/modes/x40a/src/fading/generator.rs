// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: a fading carrier.

use super::*;

/// A Rician fading channel (sum of sinusoids, maximum Doppler fd, K factor) on a carrier at `lo` Hz with drift.
pub struct FadingChan {
    pub(super) fs: f64,
    pub(super) k: f64,
    pub(super) lo: f64,
    pub(super) drift: f64,
    pub(super) noise: f64,
    pub(super) ph: Vec<C32>,
    pub(super) rot: Vec<C32>,
    pub(super) ph0: f64,
    pub(super) i: u64,
    pub(super) rng: Rng,
    pub off: Option<(f64, f64)>,
}

impl FadingChan {
    pub fn new(fs: f64, fd: f64, k: f64, lo: f64, drift: f64, noise_power: f64) -> Self {
        const NS: usize = 48;
        let mut ph = Vec::new();
        let mut rot = Vec::new();
        for n in 0..NS {
            let nf = n as f64;
            let a = 2.0 * PI * (nf + 0.37) / NS as f64 + 0.7 * (1.3 * nf).sin();
            let p = 2.0 * PI * (7.9 * nf + 1.0).sin().abs();
            ph.push(C32::new(p.cos() as f32, p.sin() as f32));
            let w = 2.0 * PI * fd * a.cos() / fs;
            rot.push(C32::new(w.cos() as f32, w.sin() as f32));
        }
        FadingChan {
            fs,
            k,
            lo,
            drift,
            noise: noise_power,
            ph,
            rot,
            ph0: 0.0,
            i: 0,
            rng: Rng::new(7),
            off: None,
        }
    }
    pub fn sample(&mut self) -> C32 {
        let t = self.i as f64 / self.fs;
        let ns = self.ph.len() as f64;
        let los = (self.k / (self.k + 1.0)).sqrt() as f32;
        let sc = (1.0 / (self.k + 1.0) / ns).sqrt() as f32;
        let mut s = C32::default();
        for (p, r) in self.ph.iter_mut().zip(&self.rot) {
            *p *= r;
            s += *p;
        }
        if self.i & 1023 == 0 {
            for p in self.ph.iter_mut() {
                *p /= p.norm();
            }
        }
        self.i += 1;
        self.ph0 =
            (self.ph0 + 2.0 * PI * (self.lo + self.drift * t) / self.fs).rem_euclid(2.0 * PI);
        let car = C32::new(self.ph0.cos() as f32, self.ph0.sin() as f32);
        let on = self.off.is_none_or(|(a, b)| t < a || t >= b);
        let sg = (self.noise / 2.0).sqrt();
        (if on {
            (s * sc + los) * car
        } else {
            C32::default()
        }) + self.rng.cnoise(sg)
    }
    pub fn take(&mut self, sec: f64) -> Vec<C32> {
        (0..(sec * self.fs) as usize)
            .map(|_| self.sample())
            .collect()
    }
}

pub fn generator() -> Box<dyn Generator> {
    let mut c = FadingChan::new(RATE, 5.0, 3.0, 300.0, 0.0, 1e-3);
    Box::new(FnGen {
        id: ID,
        f: move || c.sample(),
    })
}
