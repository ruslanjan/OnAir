// SPDX-License-Identifier: GPL-3.0-or-later
//! Second-order phase-locked loop, for the 19 kHz stereo pilot or a carrier.

use std::f64::consts::{PI, TAU};

/// PLL with a proportional-integral loop filter and a lock detector.
///
/// Real input ([`Pll::process_real`]) expects a band-limited tone (band-pass
/// the pilot first); the loop normalises its amplitude. Complex input
/// ([`Pll::process_complex`]) tracks the phase of a carrier near `centre`.
#[derive(Debug, Clone)]
pub struct Pll {
    fs: f64,
    centre: f64,
    /// Phase of the next sample, radians in [0, 2 pi).
    phase: f64,
    /// Frequency, radians per sample.
    freq: f64,
    fmin: f64,
    fmax: f64,
    alpha: f64,
    beta: f64,
    power: f32,
    lock: f32,
    k_avg: f32,
    locked: bool,
}

impl Pll {
    /// PLL at `centre_hz` with loop bandwidth `loop_bw_hz` (for example 10 Hz
    /// for the pilot) that may pull `max_dev_hz` away from the centre.
    pub fn new(sample_rate: f32, centre_hz: f32, loop_bw_hz: f32, max_dev_hz: f32) -> Self {
        let fs = if sample_rate.is_finite() && sample_rate > 0.0 {
            sample_rate as f64
        } else {
            1.0
        };
        let fin = |v: f32, d: f64| if v.is_finite() { v as f64 } else { d };
        let centre = TAU * fin(centre_hz, 0.0) / fs;
        let dev = TAU * fin(max_dev_hz, 0.0).abs() / fs;
        let theta = (TAU * fin(loop_bw_hz, 10.0).abs() / fs).clamp(1e-7, 0.5);
        let zeta = std::f64::consts::FRAC_1_SQRT_2;
        let d = 1.0 + 2.0 * zeta * theta + theta * theta;
        let k_avg = crate::util::one_pole_alpha(sample_rate, 0.02);
        Pll {
            fs,
            centre,
            phase: 0.0,
            freq: centre,
            fmin: centre - dev,
            fmax: centre + dev,
            alpha: 4.0 * zeta * theta / d,
            beta: 4.0 * theta * theta / d,
            power: 0.0,
            lock: 0.0,
            k_avg,
            locked: false,
        }
    }

    fn step(&mut self, err: f64) {
        let err = if err.is_finite() {
            err.clamp(-PI, PI)
        } else {
            0.0
        };
        self.freq = (self.freq + self.beta * err).clamp(self.fmin, self.fmax);
        self.phase = (self.phase + self.freq + self.alpha * err).rem_euclid(TAU);
        if !self.phase.is_finite() {
            self.reset();
        }
        if self.locked {
            self.locked = self.lock > 0.5;
        } else {
            self.locked = self.lock > 0.8;
        }
    }

    /// Track a real tone. Returns the loop phase at this sample (radians):
    /// when locked, the input is about `A cos(phase)`. For FM stereo the
    /// 38 kHz carrier is `cos(2 * phase)` and RDS 57 kHz is `cos(3 * phase)`.
    #[inline]
    pub fn process_real(&mut self, x: f32) -> f32 {
        let ph = self.phase;
        let x = if x.is_finite() { x } else { 0.0 };
        self.power += self.k_avg * (x * x - self.power);
        if !self.power.is_finite() {
            self.power = 0.0;
        }
        let amp = (2.0 * self.power).sqrt().max(1e-12) as f64;
        let (s, c) = ph.sin_cos();
        let err = -2.0 * x as f64 * s / amp;
        let li = (2.0 * x as f64 * c / amp) as f32;
        self.lock += self.k_avg * (li.clamp(-2.0, 2.0) - self.lock);
        self.step(err);
        ph as f32
    }

    /// Track a complex carrier. Returns the loop phase at this sample.
    #[inline]
    pub fn process_complex(&mut self, x: rusty_air_sdr_core::Complex32) -> f32 {
        let ph = self.phase;
        let (s, c) = ph.sin_cos();
        let (re, im) = (x.re as f64, x.im as f64);
        // x * exp(-j ph)
        let r = re * c + im * s;
        let i = im * c - re * s;
        let mag = r.hypot(i);
        let (err, li) = if mag > 1e-20 && mag.is_finite() {
            (i.atan2(r), (r / mag) as f32)
        } else {
            (0.0, 0.0)
        };
        self.lock += self.k_avg * (li - self.lock);
        self.step(err);
        ph as f32
    }

    /// Current phase (radians, 0 ..< 2 pi) of the next sample.
    pub fn phase(&self) -> f32 {
        self.phase as f32
    }
    /// Current frequency in Hz.
    pub fn frequency_hz(&self) -> f32 {
        (self.freq * self.fs / TAU) as f32
    }
    /// Lock indicator: about 1 when locked, about 0 when not.
    pub fn lock_level(&self) -> f32 {
        self.lock
    }
    /// True when locked (with hysteresis).
    pub fn is_locked(&self) -> bool {
        self.locked
    }
    /// Back to the centre frequency, unlocked.
    pub fn reset(&mut self) {
        self.phase = 0.0;
        self.freq = self.centre;
        self.power = 0.0;
        self.lock = 0.0;
        self.locked = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn locks_to_pilot() {
        let fs = 240_000.0f32;
        let f_in = 19_004.0f64;
        let mut pll = Pll::new(fs, 19_000.0, 20.0, 50.0);
        let mut noise = 12345u32;
        let mut last_err = 0.0f64;
        for i in 0..240_000 {
            noise = noise.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let n = (noise >> 8) as f32 / (1u32 << 24) as f32 - 0.5;
            let true_ph = TAU * f_in * i as f64 / fs as f64 + 1.0;
            let x = 0.1 * true_ph.cos() as f32 + 0.05 * n;
            let ph = pll.process_real(x) as f64;
            last_err = (true_ph - ph + PI).rem_euclid(TAU) - PI;
        }
        assert!(pll.is_locked(), "lock {}", pll.lock_level());
        assert!(
            (pll.frequency_hz() - 19_004.0).abs() < 0.5,
            "{}",
            pll.frequency_hz()
        );
        assert!(last_err.abs() < 0.1, "phase error {last_err}");
        // Silence then NaN: no poison.
        for _ in 0..100_000 {
            pll.process_real(f32::NAN);
        }
        assert!(!pll.is_locked());
        assert!(pll.phase().is_finite());
    }

    #[test]
    fn complex_carrier() {
        let fs = 48_000.0f32;
        let mut pll = Pll::new(fs, 0.0, 50.0, 500.0);
        for i in 0..48_000 {
            let ph = TAU * 120.0 * i as f64 / fs as f64;
            pll.process_complex(rusty_air_sdr_core::Complex32::from_polar(0.5, ph as f32));
        }
        assert!(pll.is_locked());
        assert!((pll.frequency_hz() - 120.0).abs() < 0.5);
    }
}
