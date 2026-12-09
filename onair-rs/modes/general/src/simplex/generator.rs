// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal generator.

use super::*;

/// Test signal: narrow FM speech-band tone (1 kHz at 2.5 kHz deviation) with a CTCSS tone (88.5 Hz, 500 Hz deviation), keyed 3 s on
/// and 2 s off, over noise (`snr_db` in 12.5 kHz).
pub struct SimplexFmGen {
    pub(super) rng: Rng,
    pub(super) t: u64,
    pub(super) ph: f64,
    pub(super) var: f32,
    pub on_s: f64,
    pub off_s: f64,
    pub tone_hz: f64,
    pub ctcss_hz: f64,
}

impl SimplexFmGen {
    pub fn new(snr_db: Option<f32>) -> SimplexFmGen {
        SimplexFmGen {
            rng: Rng::new(55),
            t: 0,
            ph: 0.0,
            var: snr_db.map_or(0.0, |s| noise_var(0.5, s, 12_500.0, FS)),
            on_s: 3.0,
            off_s: 2.0,
            tone_hz: 1_000.0,
            ctcss_hz: 88.5,
        }
    }
}

impl Generator for SimplexFmGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let period = ((self.on_s + self.off_s) * FS) as u64;
        let on = (self.off_s * FS) as u64;
        for o in out.iter_mut() {
            let k = self.t % period.max(1);
            let ts = self.t as f64 / FS;
            self.t += 1;
            if k < on {
                *o = Complex32::default();
                continue;
            }
            let f = 2_500.0 * (2.0 * PI * self.tone_hz * ts).sin()
                + 500.0 * (2.0 * PI * self.ctcss_hz * ts).sin();
            self.ph = (self.ph + 2.0 * PI * f / FS).rem_euclid(2.0 * PI);
            *o = Complex32::from_polar(0.5, self.ph as f32);
        }
        crate::common::add_noise(&mut self.rng, out, self.var);
    }
}
