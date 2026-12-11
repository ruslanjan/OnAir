// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test scene of the spectrum analyser.

use super::*;

/// The test scene, as fractions of the sample rate: CW carriers at +0.1 fs
/// (-30 dBFS) and +0.33 fs (-40 dBFS), a noise-like carrier 0.1 fs wide at
/// -0.25 fs (-25 dBFS in all), an LO leak at DC (-40 dBFS), white noise.
pub const CW1: (f64, f64) = (0.1, -30.0);
pub const CW2: (f64, f64) = (0.33, -40.0);
pub const CARRIER: (f64, f64, f64) = (-0.25, 0.1, -25.0);
pub const LO_LEAK_DB: f64 = -40.0;

pub struct SpecanGen {
    k: u64,
    rng: Rng,
    fir: ComplexFir,
    carrier_gain: f32,
    sigma2: f64,
    buf: Vec<Complex32>,
    tmp: Vec<Complex32>,
}

impl SpecanGen {
    /// `snr_db` sets the noise: total noise power 0.0625 * 10^(-snr/10) (as the C++ scene).
    pub fn new(snr_db: f64) -> SpecanGen {
        let w = CARRIER.1;
        let taps = rusty_air_sdr_dsp::fir::lowpass_taps((w / 2.0) as f32, (w * 0.05) as f32);
        let e: f32 = taps.iter().map(|t| t * t).sum();
        // white noise of power 1 through the filter has power e; scale to the carrier power
        let g = (lin(CARRIER.2) / e as f64).sqrt() as f32;
        SpecanGen {
            k: 0,
            rng: Rng::new(7),
            fir: ComplexFir::new(taps),
            carrier_gain: g,
            sigma2: if snr_db >= 150.0 {
                0.0
            } else {
                0.0625 * 10f64.powf(-snr_db / 10.0)
            },
            buf: Vec::new(),
            tmp: Vec::new(),
        }
    }
}

impl Generator for SpecanGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        self.buf.clear();
        for _ in 0..out.len() {
            let v = self.rng.cnoise(1.0);
            self.buf.push(v);
        }
        self.fir.process(&self.buf, &mut self.tmp);
        let a1 = 10f64.powf(CW1.1 / 20.0) as f32;
        let a2 = 10f64.powf(CW2.1 / 20.0) as f32;
        let leak = 10f64.powf(LO_LEAK_DB / 20.0) as f32;
        for (i, o) in out.iter_mut().enumerate() {
            let t = self.k as f64;
            let ph = |f: f64| {
                let a = 2.0 * PI * (f * t).rem_euclid(1.0);
                Complex32::new(a.cos() as f32, a.sin() as f32)
            };
            let mut v =
                self.tmp[i] * self.carrier_gain * ph(CARRIER.0) + ph(CW1.0) * a1 + ph(CW2.0) * a2;
            v += Complex32::new(leak, 0.0);
            if self.sigma2 > 0.0 {
                v += self.rng.cnoise(self.sigma2);
            }
            *o = if finite(v) { v } else { Complex32::default() };
            self.k += 1;
        }
    }
}
