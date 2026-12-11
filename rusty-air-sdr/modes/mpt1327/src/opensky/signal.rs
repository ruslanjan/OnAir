// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The OpenSky identifier's test signals (a port of the C++ test's `fsk()`): random 2- or 4-level FSK smoothed to 0.8 x
//! the symbol rate, optionally in TDMA slots. The OpenSky shape is the published one: 9600 baud, four levels, 4.8 kHz
//! deviation, 4 slots of 7.5 ms of which 2 carry bursts. No real OpenSky signal was analysed.

use crate::common::{FmMod, Rng, add_noise, noise_var};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const RATE: f64 = 96_000.0;

#[derive(Clone, Copy, Debug)]
pub struct Shape {
    pub baud: f64,
    pub levels: u32,
    pub dev_hz: f64,
    pub slot_ms: f64,
    /// 0: continuous.
    pub slots: usize,
    pub active: usize,
}

impl Shape {
    pub fn opensky() -> Shape {
        Shape {
            baud: 9600.0,
            levels: 4,
            dev_hz: 4800.0,
            slot_ms: 7.5,
            slots: 4,
            active: 2,
        }
    }
}

pub struct FskGen {
    id: ModeId,
    shape: Shape,
    sps: f64,
    t_sym: f64,
    sym: f64,
    smooth: f64,
    al: f64,
    off: f64,
    slot_n: usize,
    i: usize,
    fm: FmMod,
    rng: Rng,
    nrng: Rng,
    nvar: f32,
}

impl FskGen {
    /// `snr_db` in 25 kHz while a burst is on, `cfo_hz` carrier offset, `ppm` symbol clock error.
    pub fn new(id: ModeId, shape: Shape, snr_db: f64, cfo_hz: f64, ppm: f64) -> FskGen {
        let amp = 0.4f32;
        FskGen {
            id,
            shape,
            sps: RATE / (shape.baud.max(1.0) * (1.0 + ppm * 1e-6)),
            t_sym: 0.0,
            sym: 0.0,
            smooth: 0.0,
            al: 1.0 - (-2.0 * PI * shape.baud * 0.8 / RATE).exp(),
            off: cfo_hz,
            slot_n: ((shape.slot_ms * 1e-3 * RATE) as usize).max(1),
            i: 0,
            fm: FmMod::new(RATE, amp),
            rng: Rng::new(41),
            nrng: Rng::new(42),
            nvar: noise_var(f64::from(amp * amp), snr_db, RATE, 25_000.0),
        }
    }
}

impl Generator for FskGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let levels = self.shape.levels.max(2);
        for o in out.iter_mut() {
            if self.t_sym <= 0.0 {
                self.t_sym += self.sps;
                let k = (self.rng.next_u64() >> 33) as u32 % levels;
                self.sym = if levels == 2 {
                    if k == 1 { 1.0 } else { -1.0 }
                } else {
                    (2.0 * f64::from(k) - f64::from(levels - 1)) / f64::from(levels - 1)
                };
            }
            self.t_sym -= 1.0;
            self.smooth += self.al * (self.sym - self.smooth);
            let v = self.fm.push(self.smooth * self.shape.dev_hz + self.off);
            let on = self.shape.slots == 0
                || (self.i / self.slot_n) % self.shape.slots < self.shape.active;
            *o = if on { v } else { Complex32::new(0.0, 0.0) };
            self.i = self.i.wrapping_add(1);
        }
        add_noise(&mut self.nrng, out, self.nvar);
    }
}
