// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Streaming FFT frames for the explorer and the analyser: the input is cut
//! into frames of N samples, windowed and transformed; each frame gives a
//! power spectrum (linear, DC in the middle, a tone of amplitude 1 reads 1).
//! At most `max_rate` samples a second go through the FFT; the rest between
//! frames is skipped (as the C++ explorer does above 4 Msps).

use crate::common::{FftBox, Win, finite, window_sums};
use rusty_air_sdr_core::Complex32;

pub struct Framer {
    n: usize,
    win: Vec<f32>,
    norm: f64,
    enbw: f64,
    fft: FftBox,
    buf: Vec<Complex32>,
    work: Vec<Complex32>,
    gap: usize,
    skip: usize,
    pow: Vec<f64>,
}

impl Framer {
    /// Frames of `n` samples at `rate`; `max_rate` caps the samples a second transformed.
    pub fn new(n: usize, w: Win, rate: f64, max_rate: f64) -> Framer {
        let n = n.clamp(16, 1 << 17);
        let win = w.make(n);
        let (s, enbw) = window_sums(&win);
        let gap = if rate > max_rate && max_rate > 0.0 {
            (n as f64 * (rate / max_rate - 1.0)) as usize
        } else {
            0
        };
        Framer {
            n,
            norm: 1.0 / (s * s).max(1e-30),
            enbw,
            win,
            fft: FftBox::new(n),
            buf: Vec::with_capacity(n),
            work: vec![Complex32::default(); n],
            gap,
            skip: 0,
            pow: vec![0.0; n],
        }
    }

    pub fn size(&self) -> usize {
        self.n
    }

    /// Samples skipped after each frame.
    pub fn gap(&self) -> usize {
        self.gap
    }

    /// Noise bandwidth of the window in bins.
    pub fn enbw(&self) -> f64 {
        self.enbw
    }

    /// Feed samples; `each` gets every finished frame's power spectrum.
    /// Non-finite samples are counted as zero.
    pub fn push(&mut self, x: &[Complex32], mut each: impl FnMut(&[f64])) {
        let mut i = 0;
        while i < x.len() {
            if self.skip > 0 {
                let d = self.skip.min(x.len() - i);
                self.skip -= d;
                i += d;
                continue;
            }
            let m = (self.n - self.buf.len()).min(x.len() - i);
            self.buf.extend(
                x[i..i + m]
                    .iter()
                    .map(|&v| if finite(v) { v } else { Complex32::default() }),
            );
            i += m;
            if self.buf.len() < self.n {
                break;
            }
            for k in 0..self.n {
                self.work[k] = self.buf[k] * self.win[k];
            }
            self.buf.clear();
            self.fft.run(&mut self.work);
            let n = self.n;
            for k in 0..n {
                self.pow[k] = self.work[(k + n / 2) % n].norm_sqr() as f64 * self.norm;
            }
            each(&self.pow);
            self.skip = self.gap;
        }
    }

    pub fn reset(&mut self) {
        self.buf.clear();
        self.skip = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn block_sizes_give_the_same_frames() {
        let x: Vec<Complex32> = (0..20000)
            .map(|i| Complex32::new((i as f32 * 0.1).cos(), (i as f32 * 0.1).sin()))
            .collect();
        let run = |blk: usize| {
            let mut f = Framer::new(1024, Win::Hann, 1e6, 0.5e6);
            let mut out = Vec::new();
            for c in x.chunks(blk) {
                f.push(c, |p| out.push(p.to_vec()));
            }
            out
        };
        let a = run(4096);
        assert_eq!(a.len(), 10);
        assert_eq!(a, run(1));
        assert_eq!(a, run(37));
    }
}
