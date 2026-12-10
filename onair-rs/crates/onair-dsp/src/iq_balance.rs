// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "IQ correction": removes the mirror image that a zero-IF radio makes
//! when its I and Q branches have different gains or are not 90 degrees
//! apart. The imbalance is measured from the signal itself (a blind
//! estimate), so no calibration is necessary. The method is that of the C++
//! app (`IqCorrector` in `iq_correct.h`).
//!
//! The statistics use the second difference of the signal. That is a
//! high-pass, so a carrier on the centre and the DC spike have little effect
//! on the estimate. A signal that is not circular around the centre (analog
//! TV, pulses of one phase) looks like an imbalance: the engine does not
//! use the correction for those modes.

use onair_core::Complex32;

/// Samples of the averages (about 0.4 s at 2.4 Msps).
const AVERAGE: f64 = 1_048_576.0;
/// The DC estimate starts with this time constant and narrows to [`AVERAGE`].
const DC_START: f64 = 131_072.0;

#[derive(Debug, Clone)]
pub struct IqBalance {
    mean_i: f64,
    mean_q: f64,
    n_dc: f64,
    p_ii: f64,
    p_qq: f64,
    p_iq: f64,
    fresh: bool,
    /// Q -= a I; Q *= g; then the two are multiplied by s (gs = g s).
    a: f32,
    g: f32,
    s: f32,
    gs: f32,
    prev: [f32; 4],
}

impl Default for IqBalance {
    fn default() -> Self {
        IqBalance {
            mean_i: 0.0,
            mean_q: 0.0,
            n_dc: 0.0,
            p_ii: 0.0,
            p_qq: 0.0,
            p_iq: 0.0,
            fresh: true,
            a: 0.0,
            g: 1.0,
            s: 1.0,
            gs: 1.0,
            prev: [0.0; 4],
        }
    }
}

impl IqBalance {
    pub fn new() -> IqBalance {
        IqBalance::default()
    }

    /// Forgets the estimate (another radio, or the correction was off).
    pub fn reset(&mut self) {
        *self = IqBalance::default();
    }

    /// The measured gain difference, dB.
    pub fn gain_db(&self) -> f64 {
        if self.g > 0.0 {
            -20.0 * f64::from(self.g).log10()
        } else {
            0.0
        }
    }

    /// The measured phase error, degrees.
    pub fn phase_deg(&self) -> f64 {
        f64::from(self.a * self.g)
            .clamp(-1.0, 1.0)
            .asin()
            .to_degrees()
    }

    /// Corrects one block in place. The mean (DC) of the signal is not
    /// changed: the correction works on the signal around it.
    pub fn process(&mut self, x: &mut [Complex32]) {
        if x.is_empty() {
            return;
        }
        let n = x.len() as f64;
        let (mut mi, mut mq, mut n_dc) = (self.mean_i, self.mean_q, self.n_dc);
        if n_dc == 0.0 {
            // a fresh start: the mean of this block
            let (si, sq) = x
                .iter()
                .filter(|v| v.re.is_finite() && v.im.is_finite())
                .fold((0.0, 0.0), |(a, b), v| {
                    (a + f64::from(v.re), b + f64::from(v.im))
                });
            (mi, mq) = (si / n, sq / n);
        }
        let [mut i1, mut i2, mut q1, mut q2] = self.prev;
        let (mut s_ii, mut s_qq, mut s_iq) = (0.0f64, 0.0f64, 0.0f64);
        for v in x.iter_mut() {
            if !(v.re.is_finite() && v.im.is_finite()) {
                continue;
            }
            n_dc = (n_dc + 1.0).min(AVERAGE);
            let k = 1.0 / n_dc.max(DC_START);
            mi += k * (f64::from(v.re) - mi);
            mq += k * (f64::from(v.im) - mq);
            let (ci, cq) = (mi as f32, mq as f32);
            let (i, q) = (v.re - ci, v.im - cq);
            let (d_i, d_q) = (i - 2.0 * i1 + i2, q - 2.0 * q1 + q2);
            (i2, i1, q2, q1) = (i1, i, q1, q);
            s_ii += f64::from(d_i) * f64::from(d_i);
            s_qq += f64::from(d_q) * f64::from(d_q);
            s_iq += f64::from(d_i) * f64::from(d_q);
            // Q made orthogonal to I and as strong as it; the two scaled so
            // that the signal keeps its power
            *v = Complex32::new(self.s * i + ci, self.gs * (q - self.a * i) + cq);
        }
        (self.mean_i, self.mean_q, self.n_dc) = (mi, mq, n_dc);
        self.prev = [i1, i2, q1, q2];
        // the powers and the I-Q correlation of the signal as the radio gave it
        let w = if self.fresh {
            1.0
        } else {
            (n / AVERAGE).min(1.0)
        };
        self.fresh = false;
        self.p_ii += w * (s_ii / n - self.p_ii);
        self.p_qq += w * (s_qq / n - self.p_qq);
        self.p_iq += w * (s_iq / n - self.p_iq);
        if self.p_ii <= 1e-15 {
            return;
        }
        let a = self.p_iq / self.p_ii; // how much of I leaks into Q (the phase error)
        let rest = self.p_qq - a * self.p_iq; // the power of Q without that leak
        if rest <= 1e-15 {
            return;
        }
        // a real radio is wrong by a few percent at most: the estimate is
        // held to +-3 dB and +-11 degrees
        let a = a.clamp(-0.2, 0.2);
        let g = (self.p_ii / rest).sqrt().clamp(0.708, 1.413);
        let q_pow = self.p_qq - 2.0 * a * self.p_iq + a * a * self.p_ii;
        let out = self.p_ii + g * g * q_pow;
        let s = if out > 1e-15 {
            ((self.p_ii + self.p_qq) / out).sqrt()
        } else {
            1.0
        };
        (self.a, self.g, self.s, self.gs) = (a as f32, g as f32, s as f32, (g * s) as f32);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Power of the tone at `f` (cycles per sample), dB.
    fn tone_db(x: &[Complex32], f: f64) -> f64 {
        let (mut re, mut im) = (0.0f64, 0.0f64);
        for (n, v) in x.iter().enumerate() {
            let p = -std::f64::consts::TAU * f * n as f64;
            re += f64::from(v.re) * p.cos() - f64::from(v.im) * p.sin();
            im += f64::from(v.re) * p.sin() + f64::from(v.im) * p.cos();
        }
        10.0 * ((re * re + im * im) / (x.len() as f64).powi(2)).log10()
    }

    /// A tone at +0.2 with a little noise, through a radio whose Q branch is
    /// 10 % weak and 5 degrees wrong, with a DC offset.
    fn radio(blocks: usize) -> Vec<Vec<Complex32>> {
        let mut seed = 1u32;
        let mut noise = move || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) as f32 / 8_388_608.0 - 1.0
        };
        let (gq, phi) = (0.9f32, 5f32.to_radians());
        (0..blocks)
            .map(|b| {
                (0..65_536)
                    .map(|k| {
                        let p = std::f32::consts::TAU * 0.2 * (b * 65_536 + k) as f32;
                        let (i, q) = (
                            0.5 * p.cos() + 0.01 * noise(),
                            0.5 * p.sin() + 0.01 * noise(),
                        );
                        Complex32::new(i + 0.05, gq * (q * phi.cos() + i * phi.sin()) - 0.03)
                    })
                    .collect()
            })
            .collect()
    }

    #[test]
    fn the_mirror_image_goes_down_and_the_signal_stays() {
        let mut blocks = radio(8);
        let before = tone_db(&blocks[7], 0.2) - tone_db(&blocks[7], -0.2);
        assert!(before < 26.0, "image only {before:.1} dB down before");
        let mut c = IqBalance::new();
        let wanted = tone_db(&blocks[7], 0.2);
        for b in &mut blocks {
            c.process(b);
        }
        let last = &blocks[7];
        let after = tone_db(last, 0.2) - tone_db(last, -0.2);
        assert!(after > 50.0, "image {after:.1} dB down after");
        assert!((tone_db(last, 0.2) - wanted).abs() < 0.5);
        // the DC stays (the DC removal is another switch)
        let mean = last.iter().map(|v| f64::from(v.re)).sum::<f64>() / last.len() as f64;
        assert!((mean - 0.05).abs() < 0.01, "mean {mean}");
        assert!(
            (c.gain_db() + 20.0 * 0.9f64.log10()).abs() < 0.1
                || (c.gain_db() - 20.0 * 0.9f64.log10()).abs() < 0.1
        );
        assert!(
            (c.phase_deg().abs() - 5.0).abs() < 0.5,
            "phase {}",
            c.phase_deg()
        );
    }

    #[test]
    fn a_balanced_signal_is_not_changed_much() {
        let mut c = IqBalance::new();
        let mut x: Vec<Complex32> = (0..65_536)
            .map(|k| Complex32::from_polar(0.5, std::f32::consts::TAU * 0.11 * k as f32))
            .collect();
        let orig = x.clone();
        c.process(&mut x);
        let mut y = orig.clone();
        c.process(&mut y);
        let err = y
            .iter()
            .zip(&orig)
            .map(|(a, b)| (a - b).norm())
            .fold(0.0, f32::max);
        assert!(err < 0.01, "error {err}");
        let mut nan = vec![Complex32::new(f32::NAN, 0.0); 16];
        c.process(&mut nan);
        assert!(c.gain_db().is_finite());
    }
}
