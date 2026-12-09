// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn rrc_tap(t: f64, a: f64) -> f64 {
    crate::util::rrc(t, a)
}

impl Fir {
    pub(super) fn new(h: Vec<f32>, d: usize) -> Self {
        let n = h.len().max(1);
        Fir {
            h,
            buf: vec![Complex32::new(0.0, 0.0); 2 * n],
            n,
            pos: 0,
            d: d.max(1),
            ph: 0,
        }
    }
    pub(super) fn push(&mut self, x: Complex32) -> Option<Complex32> {
        self.buf[self.pos] = x;
        self.buf[self.pos + self.n] = x;
        self.pos = if self.pos + 1 == self.n {
            0
        } else {
            self.pos + 1
        };
        self.ph += 1;
        if self.ph < self.d {
            return None;
        }
        self.ph = 0;
        let b = &self.buf[self.pos..self.pos + self.n];
        let (mut re, mut im) = (0f32, 0f32);
        for (v, h) in b.iter().zip(&self.h) {
            re += v.re * h;
            im += v.im * h;
        }
        Some(Complex32::new(re, im))
    }
}

#[inline]
pub(super) fn sgn(v: f32) -> f32 {
    if v >= 0.0 { 1.0 } else { -1.0 }
}

#[inline]
pub(super) fn diff_soft(x: i32, px: i32) -> i32 {
    let m = x.abs().min(px.abs());
    if (x >= 0) == (px >= 0) { m } else { -m }
}

/// The transform on the raw pairs that matches transform t found in the difference domain (N2-x).
pub(super) fn raw_transform(t: usize) -> Option<usize> {
    (0..8).find(|&r| {
        (0..16).all(|s| {
            let a = if s & 1 != 0 { 1 } else { -1 };
            let b = if s & 2 != 0 { 1 } else { -1 };
            let pa = if s & 4 != 0 { 1 } else { -1 };
            let pb = if s & 8 != 0 { 1 } else { -1 };
            let (ta, tb) = xform(t, diff_soft(a, pa), -diff_soft(b, pb));
            let (ra, rb) = xform(r, a, b);
            let (pra, prb) = xform(r, pa, pb);
            (ta > 0) == ((ra > 0) != (pra > 0)) && (tb > 0) == ((rb > 0) != (prb > 0))
        })
    })
}
