// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: a satellite pass with Doppler.

use super::*;

/// A circular orbit passing an observer: height km, the angle between the orbit plane and the observer (deg), the
/// carrier frequency, the time of closest approach.
#[derive(Clone, Copy)]
pub struct Orbit {
    pub h_km: f64,
    pub beta_deg: f64,
    pub f0: f64,
    pub tca: f64,
}

impl Orbit {
    pub(super) const RE: f64 = 6371.0;
    pub(super) const MU: f64 = 398_600.441_8;
    pub(super) fn ro(&self) -> f64 {
        Self::RE + self.h_km
    }
    pub(super) fn omega(&self) -> f64 {
        (Self::MU / self.ro().powi(3)).sqrt()
    }
    pub(super) fn geom(&self, t: f64) -> (f64, f64, f64, f64, f64) {
        let th = self.omega() * (t - self.tca);
        let b = self.beta_deg.to_radians();
        let (sx, sy) = (self.ro() * th.cos(), self.ro() * th.sin());
        let (ox, oz) = (Self::RE * b.cos(), Self::RE * b.sin());
        (sx - ox, sy, -oz, th, b)
    }
    pub fn range_rate(&self, t: f64) -> f64 {
        let (dx, dy, dz, th, _) = self.geom(t);
        let vs = self.omega() * self.ro();
        let rho = (dx * dx + dy * dy + dz * dz).sqrt();
        (dx * (-vs * th.sin()) + dy * (vs * th.cos())) / rho
    }
    pub fn doppler(&self, t: f64) -> f64 {
        -self.f0 * self.range_rate(t) * 1000.0 / C_LIGHT
    }
    pub fn elevation_deg(&self, t: f64) -> f64 {
        let (dx, dy, dz, _, b) = self.geom(t);
        let up = dx * b.cos() + dz * b.sin();
        (up / (dx * dx + dy * dy + dz * dz).sqrt())
            .asin()
            .to_degrees()
    }
}

/// A pass of a beacon (amplitude 0.1) above 3 degrees elevation, local oscillator error `lo` Hz, noise power per sample.
pub fn pass_signal(
    o: &Orbit,
    fs: f64,
    seconds: f64,
    lo: f64,
    noise_power: f64,
    seed: u64,
) -> Vec<C32> {
    let mut r = Rng::new(seed);
    let sg = (noise_power / 2.0).sqrt();
    let mut ph = 0f64;
    let mut dop = o.doppler(0.0);
    let mut up = o.elevation_deg(0.0) > 3.0;
    let step = (fs / 100.0) as usize;
    (0..(fs * seconds) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            if i % step == 0 {
                dop = o.doppler(t);
                up = o.elevation_deg(t) > 3.0;
            }
            let mut v = C32::default();
            if up {
                ph = (ph + 2.0 * PI * (lo + dop) / fs).rem_euclid(2.0 * PI);
                v = C32::new((0.1 * ph.cos()) as f32, (0.1 * ph.sin()) as f32);
            }
            v + r.cnoise(sg)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    // a short pass (a high orbit at a large offset angle would be long): the beacon sweeps, then 40 s without it
    let o = Orbit {
        h_km: 550.0,
        beta_deg: 18.0,
        f0: 437.5e6,
        tca: 150.0,
    };
    let x = pass_signal(&o, RATE, 330.0, 500.0, RATE / 10f64.powf(4.5), 3);
    Box::new(LoopGen::new(ID, x, 0.0, 1))
}
