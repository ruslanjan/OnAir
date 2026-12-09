// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Test signal: a CW beacon, meteor echoes next to it (sharp rise, exponential decay; overdense ones with a flat top),
/// Gaussian noise, optionally broadband bursts.
pub struct MscatterGen {
    pub(super) c: GenConfig,
    pub(super) rng: Rng,
    pub(super) noise: Rng,
    pub(super) sigma: f64,
    pub(super) noise_bin: f64,
    pub(super) carrier_ph: f64,
    pub(super) n: i64,
    pub(super) active: Vec<Echo>,
    pub scheduled: Vec<TruePing>,
    pub(super) next_s: f64,
    pub(super) next_burst: f64,
    pub(super) bursts: Vec<(i64, i64)>,
}

impl MscatterGen {
    pub fn new(c: GenConfig) -> MscatterGen {
        let mut c = c;
        if !(c.rate.is_finite() && c.rate >= 3000.0) {
            c.rate = RATE;
        }
        let (sigma, noise_bin) = match c.snr_db {
            Some(snr) => {
                let v = c.amp * c.amp * c.rate / (100.0 * 10f64.powf(snr / 10.0));
                let d = dsp::decimation(c.rate, dsp::WORK_RATE);
                (v.sqrt(), v * dsp::cic_noise_gain(d) * 1.5 / dsp::FFT as f64)
            }
            None => (0.0, 1e-14),
        };
        let mut g = MscatterGen {
            rng: Rng::new(c.seed.wrapping_mul(2_654_435_761).wrapping_add(12345)),
            noise: Rng::new(c.seed),
            sigma,
            noise_bin,
            carrier_ph: 0.0,
            n: 0,
            active: Vec::new(),
            scheduled: Vec::new(),
            next_s: c.first_s,
            next_burst: c.first_s + 7.0,
            bursts: Vec::new(),
            c,
        };
        if let Some(f) = g.c.fixed.clone() {
            for p in f {
                g.place(p, 0.0);
            }
        }
        g
    }

    pub(super) fn place(&mut self, p: TruePing, drift: f64) {
        let pk = p.peak_snr_db.max(11.0);
        let decay_db = (pk - 10.0).max(1.0);
        let lp = if p.overdense { 0.6 * p.dur_s } else { 0.0 };
        let tau = (p.dur_s - lp) / (decay_db * 0.2303);
        let start = (p.start_s * self.c.rate) as i64;
        let len_s = lp + tau * 8.06 + 0.01;
        self.active.push(Echo {
            start,
            end: start + (len_s * self.c.rate) as i64,
            amp: (self.noise_bin * 10f64.powf(pk / 10.0)).sqrt(),
            lp,
            tau,
            d0: p.doppler_hz,
            drift,
            ph: 0.0,
        });
        self.scheduled.push(p);
    }

    pub(super) fn schedule(&mut self) {
        let overdense = self.rng.uni() < 0.06;
        let p = TruePing {
            start_s: self.next_s,
            overdense,
            dur_s: if overdense {
                2.0 + 3.0 * self.rng.uni()
            } else {
                0.25 + 0.9 * self.rng.uni()
            },
            peak_snr_db: 16.0 + 18.0 * self.rng.uni(),
            doppler_hz: if self.rng.uni() < 0.5 { -1.0 } else { 1.0 }
                * (30.0 + 220.0 * self.rng.uni()),
        };
        let drift = (self.rng.uni() - 0.5) * 12.0;
        self.place(p, drift);
        let end_s = self
            .active
            .last()
            .map(|e| e.end as f64 / self.c.rate)
            .unwrap_or(self.next_s);
        self.next_s = end_s
            + 0.8
            + if self.c.mean_gap_s > 1.0 {
                -self.c.mean_gap_s * 0.7 * (1.0 - self.rng.uni() * 0.999).ln()
            } else {
                0.3
            };
    }
}

impl Generator for MscatterGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let rate = self.c.rate;
        let cnt = out.len() as i64;
        if self.c.fixed.is_none() && self.c.mean_gap_s > 0.0 {
            while self.next_s * rate < (self.n + cnt) as f64 + rate {
                self.schedule();
            }
        }
        if self.c.interference {
            while self.next_burst * rate < (self.n + cnt) as f64 + rate {
                self.bursts.push((
                    (self.next_burst * rate) as i64,
                    ((self.next_burst + 0.04) * rate) as i64,
                ));
                self.next_burst += 20.0;
            }
        }
        let w0 = 2.0 * PI * self.c.carrier_hz / rate;
        let ca = if self.c.carrier_on { self.c.amp } else { 0.0 };
        let carrier_hz = self.c.carrier_hz;
        for (k, o) in out.iter_mut().enumerate() {
            let i = self.n + k as i64;
            self.carrier_ph += w0;
            if self.carrier_ph > PI {
                self.carrier_ph -= 2.0 * PI;
            }
            let mut re = ca * self.carrier_ph.cos();
            let mut im = ca * self.carrier_ph.sin();
            self.active.retain(|e| i < e.end);
            for e in self.active.iter_mut() {
                if i < e.start {
                    continue;
                }
                let t = (i - e.start) as f64 / rate;
                let env = if t < 0.01 {
                    t / 0.01
                } else if t < e.lp {
                    1.0
                } else {
                    (-(t - e.lp) / (2.0 * e.tau)).exp()
                };
                e.ph += 2.0 * PI * (carrier_hz + e.d0 + e.drift * t) / rate;
                if e.ph > PI {
                    e.ph -= 2.0 * PI;
                } else if e.ph < -PI {
                    e.ph += 2.0 * PI;
                }
                re += e.amp * env * e.ph.cos();
                im += e.amp * env * e.ph.sin();
            }
            let mut s = Complex32::new(re as f32, im as f32);
            if self.sigma > 0.0 {
                let burst = self.bursts.iter().any(|&(a, b)| i >= a && i < b);
                s += self
                    .noise
                    .cgauss(self.sigma * if burst { 18.0 } else { 1.0 });
            }
            *o = s;
        }
        self.n += cnt;
        let n = self.n;
        self.bursts.retain(|&(_, b)| b > n);
    }
}
