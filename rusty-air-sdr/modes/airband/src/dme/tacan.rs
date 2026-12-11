// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DME, distance measuring equipment on 962-1213 MHz (port of `core/src/dme/dme_iq.cpp`, `dme_rx.cpp`, `tacan.cpp` and the
// signal of `tests/dme/test_dme*.cpp`): Gaussian pulses of 3.5 us, in pairs 12 us apart (X), 30 us (Y reply) or 36 us
// (Y interrogation). The beacon replies at random about 2700 pairs per second; for the Morse ident (every 30 s or so) it
// sends a regular train of 1350 pairs per second, keyed as dots and dashes.
//
// The IQ is summed to about 1.2 MHz, matched-filtered (Gaussian, sigma 1.5 us) and squared. A pair candidate at sample i
// on channel c has the statistic (p[i] + p[i + spacing_c]) / noise; candidates are merged over 15 us and the best one is
// kept. A pair needs both pulses (the weaker at least 0.12 of the stronger) and the statistic over the pair threshold.
// The ident is found by folding every candidate at the 1350 pairs/s period over the last 20 ms: a phase bin that fills up
// is key-down. TACAN: the pulse amplitudes of the filtered envelope give the bearing from the 15 and 135 Hz modulation
// between the reference bursts (least squares, as the C++).

use super::*;

// ------------------------------------------------------------------ TACAN bearing

#[derive(Clone, Copy, Default)]
pub(super) struct Cycle {
    pub(super) a: [[f64; 5]; 5],
    pub(super) b: [f64; 5],
    pub(super) n: f64,
}

/// TACAN bearing from the pulse amplitudes (port of `tacan.cpp`).
#[derive(Clone, Default)]
pub struct Tacan {
    pub(super) cluster: Vec<(f64, f32)>,
    pub(super) last_t: Option<f64>,
    pub(super) last_main: Option<f64>,
    pub(super) good: u32,
    pub(super) cycles: VecDeque<Cycle>,
    pub(super) cur: Cycle,
    pub valid: bool,
    pub radial: f64,
    pub d15: f64,
    pub d135: f64,
}

impl Tacan {
    pub(super) const PERIOD: f64 = 1.0 / 15.0;

    pub fn pulse(&mut self, t: f64, a: f32) {
        if let Some(l) = self.last_t
            && (t - l) * 1e6 > 65.0
        {
            self.end_cluster();
        }
        if self.cluster.len() < 4096 {
            self.cluster.push((t, a));
        }
        self.last_t = Some(t);
    }

    pub(super) fn end_cluster(&mut self) {
        if self.cluster.len() >= 9 {
            let dur = (self.cluster[self.cluster.len() - 1].0 - self.cluster[0].0) * 1e6;
            if dur >= 300.0 && self.cluster.len() >= 12 {
                let t0 = self.cluster[0].0;
                if let Some(lm) = self.last_main {
                    let dt = t0 - lm;
                    if dt < 0.9 * Self::PERIOD {
                        self.cluster.clear();
                        return;
                    }
                    let k = (dt / Self::PERIOD).round();
                    if (1.0..=3.0).contains(&k)
                        && (dt - k * Self::PERIOD).abs() < 0.01 * k * Self::PERIOD
                    {
                        self.good += 1;
                        self.cycles.push_back(self.cur);
                        if self.cycles.len() > 30 {
                            self.cycles.pop_front();
                        }
                        self.solve();
                    } else {
                        self.good = 0;
                        self.cycles.clear();
                    }
                }
                self.cur = Cycle::default();
                self.last_main = Some(t0);
            }
        } else if let Some(lm) = self.last_main {
            for &(t, a) in &self.cluster {
                let ph = TWO_PI * 15.0 * (t - lm);
                if ph < 0.0 {
                    continue;
                }
                let x = [1.0, ph.cos(), ph.sin(), (9.0 * ph).cos(), (9.0 * ph).sin()];
                self.cur.n += 1.0;
                for i in 0..5 {
                    self.cur.b[i] += x[i] * a as f64;
                    for j in 0..5 {
                        self.cur.a[i][j] += x[i] * x[j];
                    }
                }
            }
        }
        self.cluster.clear();
    }

    pub(super) fn solve(&mut self) {
        let mut s = Cycle::default();
        for c in &self.cycles {
            s.n += c.n;
            for i in 0..5 {
                s.b[i] += c.b[i];
                for j in 0..5 {
                    s.a[i][j] += c.a[i][j];
                }
            }
        }
        self.valid = false;
        if self.good < 6 || s.n < 500.0 {
            return;
        }
        let mut m = [[0f64; 6]; 5];
        for i in 0..5 {
            m[i][..5].copy_from_slice(&s.a[i]);
            m[i][5] = s.b[i];
        }
        for c in 0..5 {
            let mut piv = c;
            for r in c + 1..5 {
                if m[r][c].abs() > m[piv][c].abs() {
                    piv = r;
                }
            }
            if m[piv][c].abs() < 1e-9 {
                return;
            }
            m.swap(c, piv);
            for r in 0..5 {
                if r != c {
                    let f = m[r][c] / m[c][c];
                    for k in 0..6 {
                        m[r][k] -= f * m[c][k];
                    }
                }
            }
        }
        let sol: Vec<f64> = (0..5).map(|i| m[i][5] / m[i][i]).collect();
        let mean = sol[0];
        if mean.is_nan() || mean <= 0.0 {
            return;
        }
        self.d15 = sol[1].hypot(sol[2]) / mean;
        self.d135 = sol[3].hypot(sol[4]) / mean;
        if self.d15 < 0.03 {
            return;
        }
        let mut coarse = 90.0 + sol[2].atan2(sol[1]).to_degrees();
        let fine = 90.0 + sol[4].atan2(sol[3]).to_degrees() / 9.0;
        if self.d135 >= 0.03 {
            let k = ((coarse - fine) / 40.0).round();
            coarse = fine + 40.0 * k;
        }
        self.radial = wrap360(coarse);
        self.valid = self.radial.is_finite();
    }
}
