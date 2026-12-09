// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Ssb {
    pub(super) fn new(rate: f64) -> Self {
        Ssb {
            rate,
            mix: Mixer::new(rate, 0.0),
            res: Resampler::with_passband(rate, AUDIO_RATE, 0.5),
            lp: ComplexFir::new(lowpass_taps(
                1500.0 / AUDIO_RATE as f32,
                300.0 / AUDIO_RATE as f32,
            )),
            up: Nco::new(AUDIO_RATE, 1650.0),
            env: 0.0,
            off: f64::NAN,
            pow: 0.0,
            cnt: 0,
            a: Vec::new(),
            b: Vec::new(),
            c: Vec::new(),
        }
    }

    /// Appends audio; `off`: where the dial is in the input.
    pub(super) fn feed(&mut self, x: &[Complex32], off: f64, out: &mut Vec<f32>) {
        if off != self.off {
            self.off = off;
            self.mix.set_shift(-(off + 1650.0));
        }
        let _ = self.rate;
        self.a.clear();
        self.a.extend_from_slice(x);
        self.mix.process_in_place(&mut self.a);
        self.res.process(&self.a, &mut self.b);
        self.lp.process(&self.b, &mut self.c);
        for &v in &self.c {
            let y = v * self.up.next_sample();
            let m2 = v.norm_sqr();
            self.pow += m2 as f64;
            self.cnt += 1;
            let mag = m2.sqrt();
            self.env += if mag > self.env { 0.002 } else { 0.00002 } * (mag - self.env);
            out.push((y.re * 0.5 / (self.env + 1e-9)).clamp(-1.0, 1.0));
        }
    }
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            lo: 9750e6,
            centre_if: 0.0,
            search: 600e3,
            dial: 10489.600e6,
            detail: 1,
            auto_corr: true,
            seed: 0.0,
            listen: false,
            squelch: false,
        }
    }
}
