// SPDX-License-Identifier: GPL-3.0-or-later
//! Symbol timing recovery (Gardner detector, cubic interpolator).
//!
//! Input: a real, filtered baseband signal (for example the FM discriminator
//! output of an FSK/GMSK signal, or an AFSK tone detector output) at any
//! number of samples per symbol >= 2, need not be an integer.
//! Output: one soft sample per symbol, taken at the symbol centre. Slice by
//! sign for binary modulations.

/// Gardner clock recovery.
#[derive(Debug, Clone)]
pub struct ClockRecovery {
    nominal: f64,
    period: f64,
    max_dev: f64,
    kp: f64,
    ki: f64,
    hist: [f32; 4],
    /// Position of the next strobe, in samples after `hist[1]`.
    rel: f64,
    on_time: bool,
    prev_on: f32,
    mid: f32,
    amp: f32,
}

impl ClockRecovery {
    /// Recovery for `samples_per_symbol` (clamped to 2 ..= 10000) with
    /// default loop gains (kp 0.03, ki 0.0005) and +-2 % rate tolerance.
    pub fn new(samples_per_symbol: f32) -> Self {
        Self::with_gains(samples_per_symbol, 0.03, 0.0005, 0.02)
    }

    /// Like [`ClockRecovery::new`] with loop gains and the largest relative
    /// symbol-rate error the loop may follow.
    pub fn with_gains(samples_per_symbol: f32, kp: f32, ki: f32, max_rate_error: f32) -> Self {
        let sps = if samples_per_symbol.is_finite() {
            samples_per_symbol.clamp(2.0, 10_000.0)
        } else {
            2.0
        } as f64;
        let fin = |v: f32, d: f64, hi: f64| {
            if v.is_finite() {
                (v as f64).clamp(0.0, hi)
            } else {
                d
            }
        };
        ClockRecovery {
            nominal: sps,
            period: sps,
            max_dev: fin(max_rate_error, 0.02, 0.2) * sps,
            kp: fin(kp, 0.03, 0.5),
            ki: fin(ki, 0.0005, 0.1),
            hist: [0.0; 4],
            rel: 1.0,
            on_time: false,
            prev_on: 0.0,
            mid: 0.0,
            amp: 0.0,
        }
    }

    /// Current estimate of samples per symbol.
    pub fn samples_per_symbol(&self) -> f32 {
        self.period as f32
    }

    /// Mean absolute amplitude of the symbol samples.
    pub fn amplitude(&self) -> f32 {
        self.amp
    }

    #[inline]
    fn interp(&self, t: f32) -> f32 {
        // Catmull-Rom cubic between hist[1] and hist[2].
        let [p0, p1, p2, p3] = self.hist;
        let t2 = t * t;
        let t3 = t2 * t;
        0.5 * ((2.0 * p1)
            + (-p0 + p2) * t
            + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
            + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3)
    }

    /// Process a block; symbol samples go into `out` (cleared first).
    pub fn process(&mut self, input: &[f32], out: &mut Vec<f32>) {
        out.clear();
        out.reserve((input.len() as f64 / self.period) as usize + 2);
        for &x in input {
            let x = if x.is_finite() { x } else { 0.0 };
            self.hist = [self.hist[1], self.hist[2], self.hist[3], x];
            self.rel -= 1.0;
            while self.rel < 1.0 {
                let y = self.interp(self.rel.clamp(0.0, 1.0) as f32);
                let y = if y.is_finite() { y } else { 0.0 };
                if self.on_time {
                    let a = y.abs();
                    self.amp = if self.amp <= 0.0 {
                        a
                    } else {
                        self.amp + 0.02 * (a - self.amp)
                    };
                    if !self.amp.is_finite() {
                        self.amp = 0.0;
                    }
                    let norm = self.amp.max(1e-12);
                    let e =
                        ((y - self.prev_on) as f64 * self.mid as f64) / (norm as f64 * norm as f64);
                    let e = if e.is_finite() {
                        e.clamp(-1.0, 1.0)
                    } else {
                        0.0
                    };
                    // e > 0: we sample late; move the next strobes earlier.
                    self.period = (self.period - self.ki * e * self.nominal)
                        .clamp(self.nominal - self.max_dev, self.nominal + self.max_dev);
                    self.rel -= self.kp * e * self.nominal;
                    self.prev_on = y;
                    out.push(y);
                } else {
                    self.mid = y;
                }
                self.on_time = !self.on_time;
                self.rel += self.period / 2.0;
            }
        }
    }

    /// Clear the state (keeps the nominal rate).
    pub fn reset(&mut self) {
        *self = Self::with_gains(
            self.nominal as f32,
            self.kp as f32,
            self.ki as f32,
            (self.max_dev / self.nominal) as f32,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn bits(n: usize) -> Vec<f32> {
        let mut s = 0xACE1u32;
        (0..n)
            .map(|_| {
                s = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
                if (s >> 16) & 1 == 1 { 1.0 } else { -1.0 }
            })
            .collect()
    }

    /// NRZ with raised-cosine transitions, symbol k centred at (k + offset) * sps.
    fn waveform(b: &[f32], sps: f64, offset: f64, noise: f32) -> Vec<f32> {
        let n = ((b.len() as f64 - 1.0) * sps) as usize;
        let mut s = 7u32;
        (0..n)
            .map(|i| {
                let t = i as f64 / sps - offset;
                let k = t.floor().max(0.0) as usize;
                let u = t - t.floor();
                let a = b[k.min(b.len() - 1)] as f64;
                let c = b[(k + 1).min(b.len() - 1)] as f64;
                s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let r = (s >> 8) as f32 / (1u32 << 24) as f32 - 0.5;
                (a + (c - a) * (1.0 - (PI * u).cos()) / 2.0) as f32 + noise * r
            })
            .collect()
    }

    fn check(sps_nominal: f32, sps_true: f64, offset: f64) {
        let b = bits(3000);
        let x = waveform(&b, sps_true, offset, 0.2);
        let mut cr = ClockRecovery::new(sps_nominal);
        let mut out = Vec::new();
        let mut all = Vec::new();
        for c in x.chunks(500) {
            cr.process(c, &mut out);
            all.extend_from_slice(&out);
        }
        assert!(
            (all.len() as i64 - 3000).abs() < 80,
            "{} symbols",
            all.len()
        );
        let got: Vec<f32> = all.iter().map(|v| v.signum()).collect();
        // Compare the last 2000 symbols at the best alignment.
        let tail = &got[got.len() - 2000..];
        let best = (0..b.len() - 2000)
            .map(|s| tail.iter().zip(&b[s..]).filter(|(p, q)| p == q).count())
            .max()
            .unwrap_or(0);
        assert!(best >= 1998, "sps {sps_nominal}/{sps_true}: {best}/2000");
    }

    #[test]
    fn recovers_bits() {
        check(6.37, 6.37, 0.43);
        check(5.0, 5.0 * 1.003, 0.1);
        check(40.0, 40.0 * 0.995, 0.7);
        check(2.5, 2.5, 0.2);
    }

    #[test]
    fn bad_input() {
        let mut cr = ClockRecovery::new(f32::NAN);
        let mut out = Vec::new();
        cr.process(&[f32::NAN; 100], &mut out);
        cr.process(&[], &mut out);
        assert!(out.is_empty());
        cr.process(&[1.0, -1.0, f32::INFINITY, 1.0e30], &mut out);
        assert!(out.iter().all(|v| v.is_finite()));
        cr.reset();
        assert_eq!(cr.samples_per_symbol(), 2.0);
    }
}
