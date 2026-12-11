// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Coherent soft detection of pi/4-DQPSK symbols. The one-symbol differential detector multiplies two noisy samples and
//! pays about 2 dB for it. Here the carrier phase is measured instead: first from the fourth power of the symbols over
//! a sliding window (the modulation falls out: the fourth power of a pi/4-DQPSK symbol is +h^4 and -h^4 in turn), then
//! once more from the symbols with their decided phases taken off. Against that reference the differential code is a
//! trellis of 8 phases with 4 steps out of each, and the soft bits are the a-posteriori values of the steps (forward
//! and backward pass, BCJR). A phase reference that is wrong by a multiple of pi/4 only renames the states.
//!
//! The detector takes soft values of the bits from outside as well (`prior`): the channel decoder's opinion of the
//! coded bits, which `turbo` feeds back to it.

use rusty_air_sdr_core::Complex32;
use std::f32::consts::PI;

/// The phase steps (multiples of pi/4) of the dibits 00, 01, 11, 10 and their two bits.
const STEPS: [usize; 4] = [1, 3, 5, 7];

/// A step that is known beforehand (a training symbol) as an index into the steps of the dibits; -1: not known.
pub(super) fn step_index(b1: u8, b2: u8) -> i8 {
    match (b1 & 1, b2 & 1) {
        (0, 0) => 0,
        (0, 1) => 1,
        (1, 1) => 2,
        _ => 3,
    }
}

fn phasors() -> [Complex32; 8] {
    let mut p = [Complex32::new(0.0, 0.0); 8];
    for (i, v) in p.iter_mut().enumerate() {
        let a = i as f32 * PI / 4.0;
        *v = Complex32::new(a.cos(), a.sin());
    }
    p
}

/// Sliding sums of `q` over `i - w ..= i + w` (shorter at the ends).
fn sliding(q: &[Complex32], w: usize) -> Vec<Complex32> {
    let n = q.len();
    let mut cum = vec![Complex32::new(0.0, 0.0); n + 1];
    for i in 0..n {
        cum[i + 1] = cum[i] + q[i];
    }
    (0..n)
        .map(|i| cum[(i + w + 1).min(n)] - cum[i.saturating_sub(w)])
        .collect()
}

/// The symbols of one slot (with `GUARD` symbols of its neighbours on each side) against their phase reference, scaled
/// so that the real part of a symbol times a conjugate unit phasor is the log-likelihood of that phase, and the steps
/// that are known beforehand (training sequences).
#[derive(Default, Clone)]
pub(super) struct SlotSyms {
    pub z: Vec<Complex32>,
    pub known: Vec<i8>,
    /// The power of a symbol over the power of the noise in it.
    pub snr: f32,
}

/// ln(e^a + e^b): the larger one plus a correction, here a straight line that is within 0.03 of the true value.
#[inline]
pub(super) fn max_star(a: f32, b: f32) -> f32 {
    a.max(b) + (0.6243 - 0.24904 * (a - b).abs()).max(0.0)
}

pub(super) const NONE: f32 = -1e30;

/// Work memory of the detector, kept between slots.
#[derive(Default)]
pub(super) struct Coherent {
    q: Vec<Complex32>,
    gamma: Vec<[f32; 8]>,
    alpha: Vec<[f32; 8]>,
    beta: Vec<[f32; 8]>,
    /// The metric of each step into each symbol from what is known beforehand.
    pri: Vec<[f32; 4]>,
}

impl Coherent {
    /// Forward and backward pass over the symbols `z`. `known[i]` is the step into symbol `i` when it is a training
    /// symbol; `prior` are soft bits of the steps into the symbols from `first` on. `exact`: sums of probabilities
    /// (the scale of `z` must be right), else the largest only.
    #[allow(clippy::needless_range_loop)]
    fn passes(
        &mut self,
        z: &[Complex32],
        known: &[i8],
        prior: Option<(&[f32], usize)>,
        exact: bool,
    ) {
        let n = z.len();
        let ph = phasors();
        let pick = |a: f32, b: f32| if exact { max_star(a, b) } else { a.max(b) };
        self.gamma.clear();
        self.gamma.extend(z.iter().map(|z| {
            let mut g = [0f32; 8];
            for (p, v) in g.iter_mut().enumerate() {
                *v = z.re * ph[p].re + z.im * ph[p].im;
            }
            g
        }));
        self.pri.clear();
        self.pri.resize(n, [0.0; 4]);
        for i in 0..n {
            if known[i] >= 0 {
                self.pri[i] = [NONE; 4];
                self.pri[i][known[i] as usize] = 0.0;
            }
        }
        if let Some((l, first)) = prior {
            for k in 0..l.len() / 2 {
                let (a, b) = (0.5 * l[2 * k], 0.5 * l[2 * k + 1]);
                let m = &mut self.pri[first + k];
                if m[0] == NONE || m[1] == NONE {
                    continue;
                }
                *m = [-a - b, -a + b, a + b, a - b];
            }
        }
        self.alpha.clear();
        self.alpha.resize(n, [0.0; 8]);
        self.beta.clear();
        self.beta.resize(n, [0.0; 8]);
        self.alpha[0] = self.gamma[0];
        for i in 1..n {
            let prev = self.alpha[i - 1];
            let mut cur = [NONE; 8];
            for (t, &st) in STEPS.iter().enumerate() {
                let m = self.pri[i][t];
                if m == NONE {
                    continue;
                }
                for (p, &a) in prev.iter().enumerate() {
                    let to = (p + st) & 7;
                    cur[to] = pick(cur[to], a + m);
                }
            }
            let top = cur.iter().copied().fold(NONE, f32::max);
            for p in 0..8 {
                cur[p] += self.gamma[i][p] - top;
            }
            self.alpha[i] = cur;
        }
        for i in (0..n - 1).rev() {
            let mut next = [0f32; 8];
            for (p, v) in next.iter_mut().enumerate() {
                *v = self.gamma[i + 1][p] + self.beta[i + 1][p];
            }
            let mut cur = [NONE; 8];
            for (t, &st) in STEPS.iter().enumerate() {
                let m = self.pri[i + 1][t];
                if m == NONE {
                    continue;
                }
                for (p, c) in cur.iter_mut().enumerate() {
                    *c = pick(*c, next[(p + st) & 7] + m);
                }
            }
            let top = cur.iter().copied().fold(NONE, f32::max);
            for c in cur.iter_mut() {
                *c -= top;
            }
            self.beta[i] = cur;
        }
    }

    /// The log-likelihood of the symbols when the steps `known` are the training symbols of the burst, to compare
    /// burst types: each known step counts as one of four.
    pub(super) fn evidence(&mut self, z: &[Complex32], known: &[i8]) -> f32 {
        let ph = phasors();
        let mut prev = [0f32; 8];
        let mut total = 0f32;
        for (i, z) in z.iter().enumerate() {
            let mut cur = [NONE; 8];
            if i == 0 {
                cur = [0.0; 8];
            } else {
                for (t, &st) in STEPS.iter().enumerate() {
                    if known[i] >= 0 && known[i] != t as i8 {
                        continue;
                    }
                    for (p, &a) in prev.iter().enumerate() {
                        let to = (p + st) & 7;
                        cur[to] = max_star(cur[to], a);
                    }
                }
                if known[i] >= 0 {
                    total += 4f32.ln();
                }
            }
            let mut top = NONE;
            for (p, c) in cur.iter_mut().enumerate() {
                *c += z.re * ph[p].re + z.im * ph[p].im;
                top = top.max(*c);
            }
            for c in cur.iter_mut() {
                *c -= top;
            }
            total += top;
            prev = cur;
        }
        total
    }

    /// The symbols `r` of a slot (one sample each) against a phase reference. `w4` and `wd` are the half widths in
    /// symbols of the reference windows of the fourth-power and of the decision-directed pass.
    #[allow(clippy::needless_range_loop)]
    pub(super) fn reference(
        &mut self,
        r: &[Complex32],
        known: &[i8],
        w4: usize,
        wd: usize,
        out: &mut SlotSyms,
    ) {
        let n = r.len();
        out.known.clear();
        out.known.extend_from_slice(known);
        // pass 1: the reference from the fourth power
        self.q.clear();
        self.q.extend(r.iter().enumerate().map(|(i, v)| {
            let v2 = v * v;
            let s = if i & 1 == 0 { 1.0 } else { -1.0 };
            v2 * v2 * (s / (v.norm_sqr() * v.norm() + 1e-20))
        }));
        let w = sliding(&self.q, w4);
        let z = &mut out.z;
        z.clear();
        let mut last = 0f32;
        for i in 0..n {
            // the nearest of the four fourth roots to the one before: no jump of the reference inside a burst
            let mut a = w[i].arg();
            a += (2.0 * PI) * ((last - a) / (2.0 * PI)).round();
            last = a;
            let th = a / 4.0;
            z.push(r[i] * Complex32::new(th.cos(), -th.sin()));
        }
        self.passes(z, known, None, false);
        // pass 2: the reference from the symbols with the decided phase taken off
        let ph = phasors();
        self.q.clear();
        for i in 0..n {
            let mut best = 0;
            for p in 1..8 {
                if self.alpha[i][p] + self.beta[i][p] > self.alpha[i][best] + self.beta[i][best] {
                    best = p;
                }
            }
            self.q.push(z[i] * ph[best].conj());
        }
        let h = sliding(&self.q, wd);
        // the noise: what is left of a symbol without its reference
        let mut noise = 0f32;
        let mut hs = Vec::with_capacity(n);
        for i in 0..n {
            let cnt = ((i + wd + 1).min(n) - i.saturating_sub(wd)) as f32;
            let hi = h[i] / cnt;
            noise += (self.q[i] - hi).norm_sqr();
            hs.push(hi);
        }
        let noise = (noise / n as f32).max(1e-12);
        out.snr = hs.iter().map(|h| h.norm_sqr()).sum::<f32>() / n as f32 / noise;
        for i in 0..n {
            // a symbol in a fade gets a small weight
            z[i] *= hs[i].conj() * (2.0 / noise);
        }
    }

    /// The soft bits (> 0 is a 1) of the steps into the symbols `first .. first + out.len() / 2` of `s`, without what
    /// `prior` (soft bits of the same steps from outside) said itself.
    pub(super) fn soft_bits(
        &mut self,
        s: &SlotSyms,
        prior: Option<&[f32]>,
        first: usize,
        out: &mut [f32],
    ) {
        self.passes(&s.z, &s.known, prior.map(|p| (p, first)), true);
        for k in 0..out.len() / 2 {
            let i = first + k;
            let mut m = [NONE; 4];
            for (t, &st) in STEPS.iter().enumerate() {
                for p in 0..8 {
                    let to = (p + st) & 7;
                    let v = self.alpha[i - 1][p] + self.gamma[i][to] + self.beta[i][to];
                    m[t] = max_star(m[t], v);
                }
            }
            if let Some(l) = prior {
                // the other bit's prior counts, the bit's own does not
                let (a, b) = (0.5 * l[2 * k], 0.5 * l[2 * k + 1]);
                out[2 * k] = max_star(m[2] + b, m[3] - b) - max_star(m[0] - b, m[1] + b);
                out[2 * k + 1] = max_star(m[1] - a, m[2] + a) - max_star(m[0] - a, m[3] + a);
            } else {
                out[2 * k] = max_star(m[2], m[3]) - max_star(m[0], m[1]);
                out[2 * k + 1] = max_star(m[1], m[2]) - max_star(m[0], m[3]);
            }
        }
    }
}
