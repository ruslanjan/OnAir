// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Search {
    pub(super) fn new(n: usize) -> Search {
        Search {
            n,
            fft: FftF::new(n),
            win: (0..n)
                .map(|i| 0.5 - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / n as f32).cos())
                .collect(),
            pw: vec![0.0; n],
            blocks: 0,
        }
    }
    pub(super) fn clear(&mut self) {
        self.pw.iter_mut().for_each(|v| *v = 0.0);
        self.blocks = 0;
    }
    pub(super) fn accumulate(&mut self, x: &[C], count: usize, z: &mut Vec<C>) {
        z.resize(self.n, C::new(0.0, 0.0));
        for blk in 0..count {
            for i in 0..self.n {
                let v = x[blk * self.n + i];
                z[i] = v * v * self.win[i];
            }
            self.fft.forward(z);
            for i in 0..self.n {
                let p = z[i].norm_sqr();
                self.pw[i] += if p.is_finite() { p } else { 0.0 };
            }
            self.blocks += 1;
        }
    }
}
