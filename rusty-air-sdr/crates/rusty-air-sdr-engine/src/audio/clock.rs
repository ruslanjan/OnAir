// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Clock correction for live audio. The clock of a radio and the clock of
//! the sound card are different (20 to 100 ppm is usual), so the ring to the
//! device slowly becomes full or empty. This loop looks at the fill level of
//! the ring at each block and gives a small correction of the ratio of the
//! audio resampler that holds the level at a target (about 100 ms).
//!
//! The cost is a few multiplications for each audio block. The loop is slow
//! (a time constant of about 20 s) and the correction is at most 0.5 %, so
//! the change of the pitch cannot be heard.

/// Smoothing time of the fill level, seconds (the level moves up and down
/// with each device callback).
const SMOOTH_S: f64 = 0.5;
/// Proportional gain: correction for each second of fill error.
const KP: f64 = 0.05;
/// Integral gain (`KP * KP / 4`: the loop does not oscillate).
const KI: f64 = KP * KP / 4.0;
/// Largest correction (0.5 %).
const MAX_ADJ: f64 = 5e-3;
/// Largest clock difference the integral part learns (1000 ppm).
const MAX_INTEG: f64 = 1e-3;

pub(crate) struct ClockLoop {
    rate: f64,
    /// Wanted fill, frames.
    target: f64,
    /// Smoothed fill, frames.
    smooth: f64,
    /// The learned clock difference (part of `adj`).
    integ: f64,
    /// Correction now: above 0 when the ring gets too full.
    adj: f64,
}

impl ClockLoop {
    pub(crate) fn new(rate: u32, target: usize) -> ClockLoop {
        ClockLoop {
            rate: f64::from(rate.max(1)),
            target: target as f64,
            smooth: target as f64,
            integ: 0.0,
            adj: 0.0,
        }
    }

    /// The device rate, frames each second.
    pub(crate) fn rate(&self) -> f64 {
        self.rate
    }

    pub(crate) fn set_target(&mut self, frames: usize) {
        self.target = frames as f64;
    }

    /// The fill level jumped (silence was added or sound was dropped):
    /// measure from `fill` again. The learned clock difference stays.
    pub(crate) fn restart(&mut self, fill: usize) {
        self.smooth = fill as f64;
        self.adj = self.integ;
    }

    /// One audio block: `fill` frames wait in the ring and `frames` more are
    /// queued now.
    pub(crate) fn update(&mut self, fill: usize, frames: usize) {
        let dt = frames as f64 / self.rate;
        self.smooth += (fill as f64 - self.smooth) * dt / (SMOOTH_S + dt);
        let err = (self.smooth - self.target) / self.rate; // seconds
        let p = KP * err;
        // no wind-up: the integral part stops while the output is at its limit
        let out = p + self.integ;
        if out.abs() < MAX_ADJ || (err > 0.0) != (out > 0.0) {
            self.integ = (self.integ + KI * err * dt).clamp(-MAX_INTEG, MAX_INTEG);
        }
        self.adj = (p + self.integ).clamp(-MAX_ADJ, MAX_ADJ);
    }

    /// The factor for the ratio `in / out` of the audio resampler: above 1
    /// (fewer frames out) when the ring gets too full.
    pub(crate) fn trim(&self) -> f64 {
        1.0 + self.adj
    }

    /// The correction in parts per million.
    #[cfg(test)]
    pub(crate) fn ppm(&self) -> f64 {
        self.adj * 1e6
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A radio that is `ppm` faster than a 48 kHz sound card, blocks of
    /// 10 ms, a device callback of `cb` frames. Gives the lowest and highest
    /// fill after `settle` seconds, and the loop.
    fn run(ppm: f64, cb: f64, seconds: f64, settle: f64) -> (f64, f64, ClockLoop) {
        let rate = 48_000.0;
        let target = 4800.0f64;
        let mut c = ClockLoop::new(48_000, 4800);
        let (mut fill, mut due, mut t) = (target, 0.0f64, 0.0);
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        while t < seconds {
            // 10 ms of the radio's audio, resampled with the correction
            let frames = 480.0 * (1.0 + ppm * 1e-6) / c.trim();
            c.update(fill.round() as usize, frames.round() as usize);
            fill += frames;
            t += 0.01;
            // the device takes whole callbacks
            due += rate * 0.01;
            while due >= cb {
                due -= cb;
                fill -= cb;
            }
            assert!((0.0..24_000.0).contains(&fill), "fill {fill} at {t} s");
            if t >= settle {
                lo = lo.min(fill);
                hi = hi.max(fill);
            }
        }
        (lo, hi, c)
    }

    #[test]
    fn holds_the_fill_for_an_hour() {
        for ppm in [100.0, -100.0, 400.0, -400.0, 0.0] {
            let (lo, hi, c) = run(ppm, 480.0, 3600.0, 120.0);
            // without the loop 100 ppm moves the fill by 17 280 frames in an hour
            assert!(lo > 3800.0 && hi < 5800.0, "{ppm} ppm: fill {lo}..{hi}");
            assert!((c.ppm() - ppm).abs() < 25.0, "{ppm} ppm: {} ppm", c.ppm());
        }
    }

    #[test]
    fn a_large_callback_does_not_shake_the_ratio() {
        // 2048 frames each callback: the fill moves by 43 ms all the time
        let (lo, hi, c) = run(60.0, 2048.0, 1200.0, 120.0);
        assert!(lo > 2000.0 && hi < 7000.0, "fill {lo}..{hi}");
        assert!((c.ppm() - 60.0).abs() < 150.0, "{} ppm", c.ppm());
    }

    #[test]
    fn the_correction_has_a_limit() {
        let mut c = ClockLoop::new(48_000, 4800);
        for _ in 0..100_000 {
            c.update(24_000, 480);
        }
        assert!((c.trim() - 1.005).abs() < 1e-9);
        assert!(c.integ <= MAX_INTEG);
        for _ in 0..100_000 {
            c.update(0, 480);
        }
        assert!((c.trim() - 0.995).abs() < 1e-9);
        // a jump of the fill keeps only the learned part
        c.restart(4800);
        assert!(c.ppm().abs() <= 1000.0);
        c.set_target(9600);
        c.update(9600, 0);
        assert!(c.trim() < 1.0);
    }
}
