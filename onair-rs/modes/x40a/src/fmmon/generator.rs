// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: FM stations with RDS-like subcarriers and deviation.

use super::*;

/// An FM broadcast multiplex (deviations in Hz).
#[derive(Clone)]
pub struct FmStation {
    pub audio_dev: f64,
    pub audio2_dev: f64,
    pub pilot: f64,
    pub lmr: f64,
    pub rds: f64,
    pub sca67: f64,
    pub sca92: f64,
    pub offset_hz: f64,
    pub drift: f64,
    pub scale: f64,
    pub pilot_from: f64,
    pub pilot_to: f64,
    pub rds_from: f64,
    pub rds_to: f64,
    pub sca_from: f64,
}

impl Default for FmStation {
    fn default() -> Self {
        FmStation {
            audio_dev: 30000.0,
            audio2_dev: 12000.0,
            pilot: 7500.0,
            lmr: 15000.0,
            rds: 2000.0,
            sca67: 0.0,
            sca92: 0.0,
            offset_hz: 0.0,
            drift: 0.0,
            scale: 1.0,
            pilot_from: 0.0,
            pilot_to: 1e9,
            rds_from: 0.0,
            rds_to: 1e9,
            sca_from: 0.0,
        }
    }
}

/// State of the FM station generator.
pub struct FmStationGen {
    pub f: FmStation,
    pub fs: f64,
    pub(super) i: u64,
    pub(super) ph: f64,
    pub(super) rds_sign: f64,
    pub(super) next_flip: f64,
    pub(super) rng: Rng,
}

impl FmStationGen {
    pub fn new(f: FmStation, fs: f64, seed: u64) -> Self {
        FmStationGen {
            f,
            fs,
            i: 0,
            ph: 0.0,
            rds_sign: 1.0,
            next_flip: 0.0,
            rng: Rng::new(seed),
        }
    }
    /// The multiplex (Hz of deviation) at the next sample, without the offset.
    pub fn mpx(&mut self) -> (f64, f64) {
        let f = &self.f;
        let t = self.i as f64 / self.fs;
        self.i += 1;
        let tp = 2.0 * PI * t;
        let mut m = f.audio_dev * (tp * 1000.0).sin() + f.audio2_dev * (tp * 3300.0 + 1.0).sin();
        if t >= f.pilot_from && t < f.pilot_to {
            m += f.pilot * (tp * 19000.0).sin();
            m += f.lmr * (tp * 2000.0).sin() * (tp * 38000.0).sin();
        }
        if t >= f.rds_from && t < f.rds_to {
            if t >= self.next_flip {
                self.rds_sign = if self.rng.bit() == 1 { 1.0 } else { -1.0 };
                self.next_flip = t + 1.0 / 1187.5;
            }
            m += f.rds * self.rds_sign * (tp * 57000.0).sin();
        }
        if f.sca67 > 0.0 && t >= f.sca_from {
            m += f.sca67 * (tp * 67000.0 + 0.4 * (tp * 600.0).sin()).sin();
        }
        if f.sca92 > 0.0 && t >= f.sca_from {
            m += f.sca92 * (tp * 92000.0 + 0.4 * (tp * 450.0).sin()).sin();
        }
        (m * f.scale, t)
    }
    pub fn sample(&mut self) -> C32 {
        let (m, t) = self.mpx();
        self.ph += 2.0 * PI * (m + self.f.offset_hz + self.f.drift * t) / self.fs;
        self.ph = self.ph.rem_euclid(2.0 * PI);
        C32::new(self.ph.cos() as f32, self.ph.sin() as f32)
    }
    pub fn take(&mut self, seconds: f64) -> Vec<C32> {
        (0..(seconds * self.fs) as usize)
            .map(|_| self.sample())
            .collect()
    }
}

pub fn generator() -> Box<dyn Generator> {
    let st = FmStation {
        sca67: 4000.0,
        ..FmStation::default()
    };
    let mut g = FmStationGen::new(st, RATE, 1);
    let mut r = Rng::new(9);
    Box::new(FnGen {
        id: ID,
        f: move || g.sample() + r.cnoise(0.02),
    })
}
