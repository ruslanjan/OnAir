// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The protocol tables and message logic of the HF modes are ported from Rivet (Java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

//! The matched tone filters, the symbol clock and the running mean.

use super::*;

/// One sliding matched filter per tone: the energy of the last `len` samples at each tone.
#[derive(Clone, Default)]
pub struct ToneBank {
    pub(super) k: usize,
    pub(super) l: usize,
    pub(super) pos: usize,
    pub(super) n: u64,
    pub(super) inv: f64,
    pub(super) rot: Vec<C32>,
    pub(super) step: Vec<C32>,
    pub(super) ring: Vec<C32>,
    pub(super) sum: Vec<(f64, f64)>,
    pub(super) e: Vec<f32>,
}

impl ToneBank {
    pub fn configure(&mut self, rate: f64, f: &[f64], len: usize) {
        self.k = f.len();
        self.l = len.max(2);
        self.inv = 1.0 / (self.l as f64 * self.l as f64);
        self.step = f
            .iter()
            .map(|hz| {
                let w = -2.0 * PI * hz / rate;
                C32::new(w.cos() as f32, w.sin() as f32)
            })
            .collect();
        self.reset();
    }
    pub fn reset(&mut self) {
        self.ring = vec![C32::default(); self.k * self.l];
        self.sum = vec![(0.0, 0.0); self.k];
        self.e = vec![0.0; self.k];
        self.rot = vec![C32::new(1.0, 0.0); self.k];
        self.pos = 0;
        self.n = 0;
    }
    pub fn push(&mut self, x: C32) {
        for i in 0..self.k {
            let y = x * self.rot[i];
            self.rot[i] *= self.step[i];
            let old = &mut self.ring[i * self.l + self.pos];
            self.sum[i].0 += y.re as f64 - old.re as f64;
            self.sum[i].1 += y.im as f64 - old.im as f64;
            *old = y;
            self.e[i] = ((self.sum[i].0.powi(2) + self.sum[i].1.powi(2)) * self.inv) as f32;
        }
        self.pos += 1;
        if self.pos == self.l {
            self.pos = 0;
        }
        self.n += 1;
        if self.n & 1023 == 0 {
            for r in self.rot.iter_mut() {
                *r /= r.norm();
            }
            // re-sum to keep the running sums exact
            for i in 0..self.k {
                let (mut a, mut b) = (0.0, 0.0);
                for v in &self.ring[i * self.l..(i + 1) * self.l] {
                    a += v.re as f64;
                    b += v.im as f64;
                }
                self.sum[i] = (a, b);
            }
        }
    }
    pub fn size(&self) -> usize {
        self.k
    }
    pub fn e(&self, i: usize) -> f32 {
        self.e[i]
    }
    pub fn max_e(&self) -> f32 {
        self.e.iter().copied().fold(0.0, f32::max)
    }
    /// The strongest and the second strongest filter.
    pub fn best2(&self) -> (usize, f64, f64) {
        let mut b1 = 0;
        for b in 1..self.k {
            if self.e[b] > self.e[b1] {
                b1 = b;
            }
        }
        let mut e2 = 0f64;
        for b in 0..self.k {
            if b != b1 {
                e2 = e2.max(self.e[b] as f64);
            }
        }
        (b1, self.e[b1] as f64, e2)
    }
}

/// Symbol clock: a histogram of the timing metric over the phase of a free-running symbol period; a strobe falls once
/// per symbol and is pulled towards the phase where the metric peaks.
#[derive(Clone, Default)]
pub struct SymbolClock {
    pub(super) t: f64,
    pub(super) a: f64,
    pub(super) ph: f64,
    pub(super) since: f64,
    pub(super) next: f64,
    pub(super) nb: usize,
    pub(super) periods: u64,
    pub(super) best: usize,
    pub(super) h: Vec<f64>,
    pub(super) acc: Vec<f64>,
    pub(super) cnt: Vec<u32>,
}

impl SymbolClock {
    pub fn configure(&mut self, t: f64, bins: usize, tau: f64) {
        self.t = t.max(2.0);
        self.nb = bins.max(4);
        self.a = 1.0 / tau;
        self.reset();
    }
    pub fn reset(&mut self) {
        self.h = vec![0.0; self.nb];
        self.acc = vec![0.0; self.nb];
        self.cnt = vec![0; self.nb];
        self.ph = 0.0;
        self.since = 0.0;
        self.next = self.t;
        self.periods = 0;
        self.best = 0;
    }
    pub fn push(&mut self, m: f64) -> bool {
        let cur = self.ph;
        let b = ((cur / self.t * self.nb as f64) as usize).min(self.nb - 1);
        self.acc[b] += m;
        self.cnt[b] += 1;
        self.ph += 1.0;
        if self.ph >= self.t {
            self.ph -= self.t;
            self.end_period();
        }
        self.since += 1.0;
        if self.since < self.next {
            return false;
        }
        self.since -= self.next;
        let mut err = self.target() - cur;
        while err > self.t / 2.0 {
            err -= self.t;
        }
        while err <= -self.t / 2.0 {
            err += self.t;
        }
        self.next = self.t
            + err.clamp(-self.t / 4.0, self.t / 4.0) * if self.periods < 4 { 1.0 } else { 0.5 };
        self.periods >= 2
    }
    pub(super) fn end_period(&mut self) {
        self.periods += 1;
        for b in 0..self.nb {
            let v = if self.cnt[b] > 0 {
                self.acc[b] / self.cnt[b] as f64
            } else {
                0.0
            };
            self.h[b] = if self.periods == 1 {
                v
            } else {
                (1.0 - self.a) * self.h[b] + self.a * v
            };
            self.acc[b] = 0.0;
            self.cnt[b] = 0;
        }
        self.best = 0;
        for b in 1..self.nb {
            if self.h[b] > self.h[self.best] {
                self.best = b;
            }
        }
    }
    pub(super) fn target(&self) -> f64 {
        let nb = self.nb;
        let hm = self.h[(self.best + nb - 1) % nb];
        let h0 = self.h[self.best];
        let hp = self.h[(self.best + 1) % nb];
        let den = hm - 2.0 * h0 + hp;
        let d = if den < 0.0 {
            (0.5 * (hm - hp) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        (self.best as f64 + 0.5 + d) * self.t / nb as f64
    }
}

/// A running mean over the last n values.
#[derive(Clone, Default)]
pub struct RunMean {
    pub(super) n: usize,
    pub(super) q: VecDeque<f64>,
    pub(super) s: f64,
}

impl RunMean {
    pub fn new(n: usize) -> Self {
        RunMean {
            n,
            q: VecDeque::new(),
            s: 0.0,
        }
    }
    pub fn push(&mut self, v: f64) {
        self.q.push_back(v);
        self.s += v;
        if self.q.len() > self.n {
            self.s -= self.q.pop_front().unwrap_or(0.0);
        }
    }
    pub fn mean(&self) -> f64 {
        if self.q.is_empty() {
            0.0
        } else {
            self.s / self.q.len() as f64
        }
    }
    pub fn full(&self) -> bool {
        self.q.len() >= self.n
    }
    pub fn clear(&mut self) {
        self.q.clear();
        self.s = 0.0;
    }
}
