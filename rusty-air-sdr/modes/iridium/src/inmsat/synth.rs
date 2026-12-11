// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat all-carriers test signal (port of inmsat_gen.cpp): the Aero test signal (600, 1200 and 10500 bit/s around the centre),
//! a second 10500 bit/s Aero channel 23 % of the rate below, and two Inmarsat-C channels (the NCS and an LES TDM) 15 % of the rate
//! above, under one noise floor. The C++ adds a band of filtered noise as a stand-in for an Aero C voice channel; this port has no
//! C-channel decoder and leaves it out.

use crate::aero::synth::{AeroGen, GenConfig as AeroCfg};
use crate::inmc::synth::{GenConfig as InmcCfg, InmcGen};
use crate::util::Noise;
use rusty_air_sdr_core::{Complex32 as C, Generator, ModeId};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct GenConfig {
    pub seed: u64,
    /// Eb/N0 of every carrier against the one noise floor, dB
    pub ebn0_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            seed: 1,
            ebn0_db: 12.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
        }
    }
}

/// where the second Aero group and the Inmarsat-C channels sit, as fractions of the sample rate
pub const SHIFT_AERO2: f64 = -0.23;
pub const SHIFT_INMC: f64 = 0.15;
/// the noise of the whole capture, per component: added once (three noise sources at 2.4 Msps cost more than all the carriers)
const SIGMA: f64 = 0.05;

pub struct InmsatGen {
    id: ModeId,
    aero1: AeroGen,
    aero2: AeroGen,
    inmc: InmcGen,
    inmc2: InmcGen,
    w2: f64,
    ph2: f64,
    noise: Noise,
    b1: Vec<C>,
    b2: Vec<C>,
}

impl InmsatGen {
    pub fn new(id: ModeId, rate: f64, c: GenConfig) -> InmsatGen {
        let a = AeroCfg {
            mask: 7,
            seed: c.seed,
            ebn0_db: c.ebn0_db,
            cfo_hz: c.cfo_hz,
            sro_ppm: c.sro_ppm,
            ref_sigma: SIGMA,
            ..Default::default()
        };
        let b = AeroCfg {
            mask: 4,
            seed: c.seed + 2,
            first_script: 6,
            ..a
        };
        let base = SHIFT_INMC * rate;
        let ic = InmcCfg {
            seed: c.seed,
            ebn0_db: c.ebn0_db,
            cfo_hz: c.cfo_hz,
            sro_ppm: c.sro_ppm,
            offset_hz: base - 50e3,
            ref_sigma: SIGMA,
            ..Default::default()
        };
        let ic2 = InmcCfg {
            seed: c.seed + 100,
            offset_hz: base - 20e3,
            cfo_hz: c.cfo_hz + 1200.0,
            first_frame: 5000,
            les: 4,
            channel_type: 2,
            start_skip: 3000,
            ..ic
        };
        InmsatGen {
            id,
            aero1: AeroGen::new(id, rate, a),
            aero2: AeroGen::new(id, rate, b),
            inmc: InmcGen::new(id, rate, ic),
            inmc2: InmcGen::new(id, rate, ic2),
            w2: 2.0 * PI * SHIFT_AERO2,
            ph2: 0.0,
            noise: Noise::new(c.seed.wrapping_mul(977).wrapping_add(3)),
            b1: Vec::new(),
            b2: Vec::new(),
        }
    }
}

impl Generator for InmsatGen {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn generate(&mut self, out: &mut [C]) {
        let n = out.len();
        self.b1.clear();
        self.b1.resize(n, C::new(0.0, 0.0));
        self.b2.clear();
        self.b2.resize(n, C::new(0.0, 0.0));
        self.aero1.generate(&mut self.b1);
        self.aero2.generate(&mut self.b2);
        self.inmc.add_to(&mut self.b1);
        self.inmc2.add_to(&mut self.b1);
        self.noise.add_sigma(&mut self.b1, SIGMA);
        // the shift of the second group: a recursive oscillator, set again from the phase at every block
        let mut r = C::new(self.ph2.cos() as f32, self.ph2.sin() as f32);
        let step = C::new(self.w2.cos() as f32, self.w2.sin() as f32);
        for i in 0..n {
            let v = (self.b1[i] + self.b2[i] * r) * 0.55;
            out[i] = C::new(v.re.clamp(-0.9, 0.9), v.im.clamp(-0.9, 0.9));
            r *= step;
        }
        self.ph2 = (self.ph2 + self.w2 * n as f64) % (2.0 * PI);
    }
}
