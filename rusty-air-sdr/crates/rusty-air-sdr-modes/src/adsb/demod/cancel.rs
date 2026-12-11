// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Two replies at the same time: subtraction of a decoded frame (port of `AdsbDemod::cancelFrame` and of the retry
//! rules of `tryFrame`, core/src/adsb/adsb_demod.cpp, step 6).
//!
//! A frame that passed the CRC is built again from its bits: its carrier (lag-1 products in its pulses, then the turn
//! per microsecond that lines up all of its pulses), its complex gain (the mean of its pulses over +-20 us, which
//! follows a slow drift) and its pulse shape. The shape is learnt from the frame itself: the mean of the samples, turned
//! back and divided by the gain, for each pattern of three neighbouring half bits and each of the two samples of a half
//! bit. Thus neither the filter of the radio nor the sampling phase needs a model. The built frame is subtracted from
//! the samples. The search then goes on inside it, and the candidates that failed while it was on the air are tried
//! again. The subtraction is undone when it removes less than half of the energy: the frame was not where it was
//! thought to be.
//!
//! The separation slicer (`sep` in `sliceCoherent`) is in `coherent_isi.rs`.

use super::coherent::C64;
use super::{Demod, FRAME};
use rusty_air_sdr_core::Complex32;

/// Half bits of the longest frame: 16 of the preamble, two for each bit.
const NH: usize = 16 + 224;
/// The fine search of the carrier offset, as in the coherent slicer.
const FINE_STEPS: i32 = 98;
const FINE_STEP: f64 = 8.0 * std::f64::consts::PI / 2048.0;
/// A candidate that failed is kept for a retry as long as a frame after it can cover it.
const MAX_FAILED: usize = 16;

/// A frame that the sink took.
#[derive(Debug, Clone, Copy)]
pub(super) struct Hit {
    pub bits: i32,
    pub bytes: [u8; 14],
    /// Index of the preamble in the 4 Msps stream.
    pub q: u64,
}

impl Demod {
    /// True when a frame at `q` with these first bytes is what is left of a frame that was subtracted.
    pub(super) fn is_cut(&self, q: u64, bytes: &[u8; 14]) -> bool {
        self.cuts
            .iter()
            .any(|&(cq, head)| q.abs_diff(cq) <= 12 && head == bytes[..4])
    }

    /// True when another reply is likely on the air during the candidate at `p`: it lies inside a subtracted frame, it is
    /// tried again after a subtraction, or it is strong (10 dB over the noise) and fails the other slicers.
    pub(super) fn suspect(&self, p: u64, pulse: f32) -> bool {
        self.overlap && (p < self.cut_end || self.retrying || pulse >= 3.2 * self.noise)
    }

    /// A candidate failed: remember it for a retry after a later frame is subtracted.
    pub(super) fn note_failed(&mut self, p: u64, pulse: f32) {
        if !self.overlap {
            return;
        }
        self.failed.retain(|&(f, _)| f + FRAME as u64 >= p);
        if self.failed.len() < MAX_FAILED {
            self.failed.push((p, pulse));
        }
    }

    /// A frame was taken: subtract it. Returns the index at which the search goes on, and true when the frame
    /// was subtracted.
    pub(super) fn after_good(
        &mut self,
        hit: &Hit,
        sink: &mut dyn FnMut(&super::RawFrame) -> bool,
    ) -> (u64, bool) {
        let end = hit.q + 32 + 4 * hit.bits as u64;
        if !self.overlap || !self.cancel_frame(hit) {
            return (end - 8, false);
        }
        // candidates that started before this frame and failed while it was on the air: again, on what is left
        let list = std::mem::take(&mut self.failed);
        self.retrying = true;
        for (fb, pulse) in list {
            if fb < hit.q && fb + FRAME as u64 > hit.q && fb >= self.base {
                if let Some(h) = self.try_frame(fb, pulse, sink) {
                    self.good += 1;
                    self.recovered += 1;
                    self.cancel_frame(&h);
                }
            } else if fb + FRAME as u64 >= hit.q {
                self.failed.push((fb, pulse));
            }
        }
        self.retrying = false;
        // look on inside the frame: a second reply in its data is found on what is left
        (hit.q + 8, true)
    }

    /// Subtract the frame from the samples. False (and nothing changed) when it cannot be done.
    fn cancel_frame(&mut self, hit: &Hit) -> bool {
        let q = hit.q;
        let nb: usize = if hit.bits == 56 { 56 } else { 112 };
        let nh = 16 + 2 * nb;
        if self.noise <= 0.0 || q < self.base + 4 {
            return false;
        }
        let (s0, s1) = (q - 3, q + 2 * (nh as u64 + 1) + 2);
        if s1 + 2 >= self.base + self.z.len() as u64 {
            return false;
        }
        // occ[j]: a pulse in half bit j
        let mut occ = [false; NH];
        for j in [0, 2, 7, 9] {
            occ[j] = true;
        }
        for k in 0..nb {
            let one = (hit.bytes[k >> 3] >> (7 - (k & 7))) & 1 != 0;
            occ[16 + 2 * k + usize::from(!one)] = true;
        }
        let o = (s0 - self.base) as usize;
        let len = (s1 - s0) as usize;
        let zs: Vec<C64> = self.z[o..o + len]
            .iter()
            .map(|v| C64::new(f64::from(v.re), f64::from(v.im)))
            .collect();
        // the first sample of half bit j
        let at = |j: usize| 3 + 2 * j;
        let pulses: Vec<usize> = (0..nh).filter(|&j| occ[j]).collect();
        // coarse carrier: radians per sample
        let r: C64 = pulses
            .iter()
            .map(|&j| zs[at(j) + 1] * zs[at(j)].conj())
            .sum();
        let om = if r.norm_sqr() > 0.0 { r.arg() } else { 0.0 };
        let mut rot = vec![C64::default(); len];
        let mut y = vec![C64::default(); len];
        let turn = |w: f64, rot: &mut [C64], y: &mut [C64]| {
            let st = C64::from_polar(1.0, -w);
            let mut ph = C64::new(1.0, 0.0);
            for n in 0..len {
                rot[n] = ph;
                y[n] = zs[n] * ph;
                ph *= st;
                if n & 255 == 255 {
                    ph /= ph.norm();
                }
            }
        };
        // the mean of the two samples of each pulse
        let phasors = |y: &[C64]| -> Vec<C64> {
            pulses
                .iter()
                .map(|&j| 0.5 * (y[at(j)] + y[at(j) + 1]))
                .collect()
        };
        turn(om, &mut rot, &mut y);
        let p = phasors(&y);
        // fine offset: the turn per microsecond that lines up the pulses (half bit j is at 0.5 j us)
        let mut v: Vec<C64> = p
            .iter()
            .zip(&pulses)
            .map(|(&x, &j)| {
                x * C64::from_polar(1.0, f64::from(FINE_STEPS) * FINE_STEP * 0.5 * j as f64)
            })
            .collect();
        let w: Vec<C64> = pulses
            .iter()
            .map(|&j| C64::from_polar(1.0, -FINE_STEP * 0.5 * j as f64))
            .collect();
        let mut pw = [0.0f64; 2 * FINE_STEPS as usize + 1];
        for x in pw.iter_mut() {
            *x = v.iter().sum::<C64>().norm_sqr();
            for (a, b) in v.iter_mut().zip(&w) {
                *a *= b;
            }
        }
        let bi = (0..pw.len()).fold(0, |b, i| if pw[i] > pw[b] { i } else { b });
        let mut kf = bi as f64 - f64::from(FINE_STEPS);
        if bi > 0 && bi + 1 < pw.len() {
            let den = pw[bi - 1] - 2.0 * pw[bi] + pw[bi + 1];
            if den < 0.0 {
                kf += 0.5 * (pw[bi - 1] - pw[bi + 1]) / den;
            }
        }
        // rad/us to rad/sample (4 samples per microsecond)
        turn(om + kf * FINE_STEP / 4.0, &mut rot, &mut y);
        let p = phasors(&y);
        // the gain of every half bit: the mean pulse within +-40 half bits
        let mut sum = vec![C64::default(); nh + 1];
        let mut cnt = vec![0usize; nh + 1];
        let mut pi = 0;
        for j in 0..nh {
            sum[j + 1] = sum[j];
            cnt[j + 1] = cnt[j];
            if occ[j] {
                sum[j + 1] += p[pi];
                cnt[j + 1] += 1;
                pi += 1;
            }
        }
        let gain = |j: i64| -> C64 {
            let j = j.clamp(0, nh as i64 - 1) as usize;
            let (lo, hi) = (j.saturating_sub(40), (j + 41).min(nh));
            (sum[hi] - sum[lo]) / (cnt[hi] - cnt[lo]).max(1) as f64
        };
        // the place of sample n: (half bit, pattern of three half bits, sample of the half bit)
        let q_of = |j: i64| j >= 0 && (j as usize) < nh && occ[j as usize];
        let place = |n: usize| -> Option<(i64, usize, usize)> {
            let rel = n as i64 - 3;
            let j = rel.div_euclid(2);
            if j < -1 || j > nh as i64 {
                return None;
            }
            let pat = usize::from(q_of(j - 1)) << 2
                | usize::from(q_of(j)) << 1
                | usize::from(q_of(j + 1));
            (pat != 0).then_some((j, pat, rel.rem_euclid(2) as usize))
        };
        // the pulse shape
        let mut shape = [[C64::default(); 2]; 8];
        let mut shape_n = [[0u32; 2]; 8];
        for (n, &yv) in y.iter().enumerate() {
            let Some((j, pat, ph)) = place(n) else {
                continue;
            };
            let g = gain(j);
            let gn = g.norm_sqr();
            if gn > 0.0 {
                shape[pat][ph] += yv * g.conj() / gn;
                shape_n[pat][ph] += 1;
            }
        }
        for (s, n) in shape.iter_mut().flatten().zip(shape_n.iter().flatten()) {
            if *n > 0 {
                *s /= f64::from(*n);
            }
        }
        // subtract
        let (mut before, mut after) = (0.0, 0.0);
        let mut left = zs.clone();
        for (n, v) in left.iter_mut().enumerate() {
            before += v.norm_sqr();
            if let Some((j, pat, ph)) = place(n)
                && shape_n[pat][ph] > 0
            {
                *v -= gain(j) * shape[pat][ph] * rot[n].conj();
            }
            after += v.norm_sqr();
        }
        // (a NaN is not a success)
        if after.is_nan() || after >= 0.5 * before {
            return false;
        }
        for (n, v) in left.iter().enumerate() {
            let c = Complex32::new(v.re as f32, v.im as f32);
            self.z[o + n] = c;
            self.mag[o + n] = c.norm();
        }
        self.cancelled += 1;
        self.cuts[self.cut_pos & 3] = (q, [hit.bytes[0], hit.bytes[1], hit.bytes[2], hit.bytes[3]]);
        self.cut_pos = self.cut_pos.wrapping_add(1);
        true
    }
}
