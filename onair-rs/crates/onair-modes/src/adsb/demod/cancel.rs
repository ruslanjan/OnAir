// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Overlapping replies: subtraction of a decoded frame (port of `AdsbDemod::cancelFrame` and step 6 of `tryFrame`,
//! core/src/adsb/adsb_demod.cpp).
//!
//! A stronger reply hides the preamble of a weaker one in its data, where the preamble test cannot see it. So a frame that
//! decodes is rebuilt from its bits and subtracted from the samples: its carrier (lag-1 products in its pulses, then the
//! turn per microsecond that lines up all of its pulses), its complex gain (the mean of its pulses over +-40 half bits, which
//! follows a slow drift) and its pulse shape, learnt from the frame itself: the mean of the turned-back samples divided by
//! the gain, for each pattern of three neighbouring half bits and each of the two samples of a half bit. The search then
//! continues inside the frame on what is left, and the candidates that failed while the frame was on the air are tried
//! again. The subtraction is undone when it takes away less than half of the energy (the frame was not where it seemed).

use super::coherent::{C64, fine_turn};
use super::{Demod, FRAME, RawFrame};

/// Failed candidates kept for a retry.
const MAX_FAILED: usize = 16;
/// A frame of the same address and format within this time of a subtracted one is what is left of it.
const CUT_SEC: f64 = 3e-6;

/// One subtracted frame: its time and its first four bytes.
#[derive(Clone, Copy, Default)]
pub(super) struct Cut {
    t: f64,
    head: [u8; 4],
}

/// The state of the overlap search.
#[derive(Default)]
pub(super) struct Overlap {
    /// The last four subtracted frames.
    cuts: [Cut; 4],
    cut_pos: usize,
    /// Candidates (4 Msps index, pulse level) that failed, newest last.
    failed: Vec<(u64, f32)>,
    /// The end (4 Msps index) of the last subtracted frame.
    cancel_end: u64,
    /// Failed candidates are being tried again.
    retrying: bool,
    /// Frames that were subtracted, and frames that decoded only after a subtraction.
    pub cancelled: u64,
    pub recovered: u64,
}

impl Demod {
    /// Frames that were subtracted, and frames that decoded only after a subtraction.
    pub fn overlap_counts(&self) -> (u64, u64) {
        (self.ov.cancelled, self.ov.recovered)
    }

    /// True when `f` is what is left of a frame that was subtracted.
    pub(super) fn is_cut(&self, f: &RawFrame) -> bool {
        self.ov
            .cuts
            .iter()
            .any(|c| (f.time_s - c.t).abs() < CUT_SEC && f.bytes[..4] == c.head)
    }

    /// True when another reply is likely on the air during the candidate at `p`: it lies inside a subtracted frame, it is
    /// tried again after a subtraction, or it is strong (10 dB over the noise) and fails the other slicers.
    pub(super) fn suspect(&self, p: u64, pulse: f32) -> bool {
        self.overlap && (p < self.ov.cancel_end || self.ov.retrying || pulse >= 3.2 * self.noise)
    }

    /// Keeps a candidate that failed, for a retry after a subtraction.
    pub(super) fn note_failed(&mut self, p: u64, pulse: f32) {
        let f = &mut self.ov.failed;
        f.retain(|&(q, _)| q + FRAME as u64 > p);
        if f.len() < MAX_FAILED && f.last().is_none_or(|&(q, _)| q != p) {
            f.push((p, pulse));
        }
    }

    /// After the frame `f` (preamble at `q`) decoded: subtracts it and tries again the candidates that failed while it was on
    /// the air. Returns the next 4 Msps index to examine.
    pub(super) fn after_good(&mut self, q: u64, f: &RawFrame, sink: &mut dyn FnMut(&RawFrame) -> bool) -> u64 {
        let skip = q + 32 + 4 * f.bits as u64 - 8;
        if !self.overlap || !self.cut(q, f) {
            return skip;
        }
        let failed = std::mem::take(&mut self.ov.failed);
        self.ov.retrying = true;
        for (fb, pulse) in failed {
            if fb < q && fb + FRAME as u64 > q {
                if let Some((q2, f2)) = self.try_frame(fb, pulse, sink) {
                    self.good += 1;
                    self.ov.recovered += 1;
                    // no retries from a retry
                    self.cut(q2, &f2);
                }
            } else if fb + FRAME as u64 >= q {
                self.ov.failed.push((fb, pulse));
            }
        }
        self.ov.retrying = false;
        q + 8
    }

    /// Subtracts the frame `f` with its preamble at `q`; true when it was done.
    fn cut(&mut self, q: u64, f: &RawFrame) -> bool {
        if !self.cancel_frame(q, &f.bytes, f.bits) {
            return false;
        }
        self.ov.cancelled += 1;
        self.ov.cancel_end = self.ov.cancel_end.max(q + 32 + 4 * f.bits as u64);
        let c = &mut self.ov.cuts[self.ov.cut_pos & 3];
        c.t = f.time_s;
        c.head.copy_from_slice(&f.bytes[..4]);
        self.ov.cut_pos += 1;
        true
    }

    /// Rebuilds the frame (`bits` long, preamble at the 4 Msps index `p`) and subtracts it from the samples.
    pub(super) fn cancel_frame(&mut self, p: u64, bytes: &[u8; 14], bits: i32) -> bool {
        if self.noise <= 0.0 {
            return false;
        }
        let nb = if bits == 56 { 56 } else { 112 };
        let nh = 16 + 2 * nb; // half bits: 16 of the preamble, two per bit; a half bit is two samples
        let s0 = p.saturating_sub(3);
        let s1 = p + 2 * (nh as u64 + 1) + 2;
        if s0 < self.base || s1 > self.base + self.z.len() as u64 {
            return false;
        }
        let mut qb = [false; 16 + 224];
        for j in [0, 2, 7, 9] {
            qb[j] = true;
        }
        for k in 0..nb {
            let one = (bytes[k >> 3] >> (7 - (k & 7))) & 1 != 0;
            qb[16 + 2 * k + usize::from(!one)] = true;
        }
        let qat = |j: i64| j >= 0 && (j as usize) < nh && qb[j as usize];
        let o = (s0 - self.base) as usize;
        let len = (s1 - s0) as usize;
        let at = |n: usize| -> C64 {
            let v = self.z[o + n];
            C64::new(v.re as f64, v.im as f64)
        };
        let ps = (p - s0) as usize; // start of half bit 0 in local samples
        // coarse carrier offset (rad per sample) from the two samples of every pulse
        let mut r = C64::default();
        for j in (0..nh).filter(|&j| qb[j]) {
            let a = ps + 2 * j;
            r += at(a + 1) * at(a).conj();
        }
        let phasors = |w: f64| -> Vec<C64> {
            (0..nh)
                .map(|j| {
                    if !qb[j] {
                        return C64::default();
                    }
                    let a = ps + 2 * j;
                    let y = |n: usize| at(n) * C64::from_polar(1.0, -w * n as f64);
                    0.5 * (y(a) + y(a + 1))
                })
                .collect()
        };
        let om = if r.norm_sqr() > 0.0 { r.arg() } else { 0.0 };
        let pp = phasors(om);
        // the fine offset over the pulse centres (half bit j at (2 j + 1) / 4 us)
        let qs: Vec<(C64, f64)> = (0..nh)
            .filter(|&j| qb[j])
            .map(|j| (pp[j], (2 * j + 1) as f64 / 4.0))
            .collect();
        let w = om + fine_turn(&qs) / 4.0;
        let pp = phasors(w);
        // the gain of every half bit: the mean pulse within +-40 half bits
        let mut sum = vec![C64::default(); nh + 1];
        let mut cnt = vec![0u32; nh + 1];
        for j in 0..nh {
            sum[j + 1] = sum[j] + if qb[j] { pp[j] } else { C64::default() };
            cnt[j + 1] = cnt[j] + u32::from(qb[j]);
        }
        let g: Vec<C64> = (0..nh)
            .map(|j| {
                let (lo, hi) = (j.saturating_sub(40), (j + 41).min(nh));
                (sum[hi] - sum[lo]) / f64::from((cnt[hi] - cnt[lo]).max(1))
            })
            .collect();
        let gain = |j: i64| g[j.clamp(0, nh as i64 - 1) as usize];
        // pattern of three half bits and sample of the half bit of every local sample
        let place = |n: usize| -> Option<(i64, usize, usize)> {
            let t = n as i64 - ps as i64;
            let j = t.div_euclid(2);
            if j < -1 || j > nh as i64 {
                return None;
            }
            let pat = usize::from(qat(j - 1)) << 2 | usize::from(qat(j)) << 1 | usize::from(qat(j + 1));
            (pat != 0).then_some((j, pat, t.rem_euclid(2) as usize))
        };
        let mut shape = [[C64::default(); 2]; 8];
        let mut count = [[0u32; 2]; 8];
        for n in 0..len {
            let Some((j, pat, ph)) = place(n) else { continue };
            let gj = gain(j);
            let gn = gj.norm_sqr();
            if gn > 0.0 {
                shape[pat][ph] += at(n) * C64::from_polar(1.0, -w * n as f64) * gj.conj() / gn;
                count[pat][ph] += 1;
            }
        }
        for (s, c) in shape.iter_mut().flatten().zip(count.iter().flatten()) {
            if *c > 0 {
                *s /= f64::from(*c);
            }
        }
        // subtract, and keep the samples in case it does not work out
        let keep: Vec<_> = self.z[o..o + len].to_vec();
        let (mut eb, mut ea) = (0.0, 0.0);
        for n in 0..len {
            let v = self.z[o + n];
            let v = C64::new(v.re as f64, v.im as f64);
            eb += v.norm_sqr();
            let v = match place(n) {
                Some((j, pat, ph)) if count[pat][ph] > 0 => {
                    v - gain(j) * shape[pat][ph] * C64::from_polar(1.0, w * n as f64)
                }
                _ => v,
            };
            ea += v.norm_sqr();
            self.z[o + n] = onair_core::Complex32::new(v.re as f32, v.im as f32);
        }
        if ea >= 0.5 * eb {
            self.z[o..o + len].copy_from_slice(&keep);
            return false;
        }
        for n in o..o + len {
            self.mag[n] = self.z[n].norm();
        }
        true
    }
}
