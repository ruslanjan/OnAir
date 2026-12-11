// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl LineFinder {
    pub(super) fn new(fs: f64) -> Self {
        LineFinder {
            fs,
            fft: FftPlanner::new().plan_fft_forward(LF_N),
            win: hann(LF_N),
            buf: Vec::with_capacity(LF_N),
            psd: vec![0.0; LF_N],
            n_avg: 0,
            lines: Vec::new(),
            n0: 0.0,
        }
    }

    /// True when a new list of lines is ready.
    pub(super) fn push(&mut self, x: &[Complex32]) -> bool {
        let mut ready = false;
        for &v in x {
            self.buf.push(v);
            if self.buf.len() == LF_N {
                let mut b: Vec<Complex32> = self
                    .buf
                    .iter()
                    .zip(&self.win)
                    .map(|(v, w)| v * *w)
                    .collect();
                self.fft.process(&mut b);
                for (p, v) in self.psd.iter_mut().zip(&b) {
                    *p += v.norm_sqr() as f64;
                }
                self.buf.clear();
                self.n_avg += 1;
                // the first list early (a quarter of a second), then one a second
                if self.n_avg == LF_AVG || (self.lines.is_empty() && self.n_avg == 8) {
                    self.analyse();
                    self.psd.iter_mut().for_each(|p| *p = 0.0);
                    self.n_avg = 0;
                    ready = true;
                }
            }
        }
        ready
    }

    pub(super) fn analyse(&mut self) {
        let n = LF_N;
        let p: Vec<f64> = self.psd.iter().map(|v| v / self.n_avg as f64).collect();
        let mut s = p.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let median = s[n / 2].max(1e-30);
        let sw: f64 = self.win.iter().map(|&w| w as f64).sum();
        let sw2: f64 = self.win.iter().map(|&w| (w * w) as f64).sum();
        // the mean of an averaged noise bin is close to its median for 30 averages
        self.n0 = median / (sw2 * self.fs);
        let bin = self.fs / n as f64;
        let mut cand: Vec<(f64, usize)> = Vec::new();
        for k in 2..n - 2 {
            let v = p[k];
            if v > median * 30.0 && v >= p[k - 1] && v > p[k + 1] && v >= p[k - 2] && v > p[k + 2] {
                cand.push((v, k));
            }
        }
        cand.sort_by(|a, b| b.0.total_cmp(&a.0));
        self.lines.clear();
        for (v, k) in cand {
            // parabolic interpolation on the log
            let (a, b, c) = (p[k - 1].max(1e-30).ln(), v.ln(), p[k + 1].max(1e-30).ln());
            let d = (a - c) / (2.0 * (a - 2.0 * b + c)).min(-1e-12);
            let d = if d.is_finite() {
                d.clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let kk = k as f64 + d;
            let f = if kk >= n as f64 / 2.0 {
                kk - n as f64
            } else {
                kk
            } * bin;
            if self.lines.iter().any(|l| (l.hz - f).abs() < 2000.0) {
                continue;
            }
            // the peak with the Hann scalloping corrected
            let pk = (b - 0.25 * (a - c) * d).exp() * (1.0 / (PI * d).sinc_or_one()).powi(2);
            let amp2 = pk / (sw * sw);
            self.lines.push(Line {
                hz: f,
                level_db: 10.0 * amp2.max(1e-30).log10(),
                cn0_dbhz: 10.0 * (amp2 / self.n0).max(1e-30).log10(),
            });
            if self.lines.len() >= MAX_LINES {
                break;
            }
        }
    }
}

impl Framer {
    pub(super) fn push(&mut self, b: u8) {
        let pos = self.base + self.bits.len() as u64;
        self.bits.push_back(b);
        self.reg = (self.reg << 1) | b as u64;
        for (i, &(_, n, w)) in SYNC_WORDS.iter().enumerate() {
            let mask = (1u64 << n) - 1;
            let v = (self.reg & mask) as u32;
            let tol = if n >= 24 { 1 } else { 0 };
            for inv in [false, true] {
                let x = if inv { !v & mask as u32 } else { v };
                if (x ^ w).count_ones() <= tol && pos + 1 >= n as u64 {
                    let start = pos + 1 - n as u64;
                    if self.syncs.back().is_none_or(|s| s.0 != start) {
                        self.syncs.push_back((start, i, inv));
                        if self.syncs.len() > 32 {
                            self.syncs.pop_front();
                        }
                        // a sync word of the frames being cut, near where the next frame should start: follow it
                        match self.next_start {
                            Some(ns)
                                if self.sync_idx == Some(i)
                                    && inv == self.inverted
                                    && start.abs_diff(ns) <= 2 =>
                            {
                                self.next_start = Some(start);
                            }
                            _ => self.learn(),
                        }
                    }
                }
            }
        }
        // cut frames
        if let Some(s) = self.next_start {
            let l = self.frame_bits as u64;
            if l > 0 && pos + 1 >= s + l {
                if s >= self.base {
                    self.cut(s);
                }
                self.next_start = Some(s + l);
            }
        }
        while self.bits.len() > 2 * MAX_FRAME_BITS + 64 {
            self.bits.pop_front();
            self.base += 1;
        }
    }

    pub(super) fn learn(&mut self) {
        // the frame length: the most common distance between sync words of the same kind
        let v: Vec<(u64, usize, bool)> = self.syncs.iter().copied().collect();
        let mut best: Option<(usize, usize, usize)> = None;
        for w in v.windows(2) {
            if w[0].1 != w[1].1 {
                continue;
            }
            let d = (w[1].0 - w[0].0) as usize;
            if !(64..=MAX_FRAME_BITS).contains(&d) || !d.is_multiple_of(8) {
                continue;
            }
            let n = v
                .windows(2)
                .filter(|x| x[0].1 == x[1].1 && (x[1].0 - x[0].0) as usize == d)
                .count();
            if best.is_none_or(|b| n > b.1) {
                best = Some((d, n, w[1].1));
            }
        }
        let Some((d, n, i)) = best else { return };
        // a long sync word is rarely matched by chance: one repetition is enough
        if n < 2 && SYNC_WORDS[i].1 < 24 {
            return;
        }
        let last = *self.syncs.back().unwrap_or(&(0, 0, false));
        if self.frame_bits != d || self.next_start.is_none() || self.sync_idx != Some(i) {
            self.frame_bits = d;
            self.sync_idx = Some(i);
            self.inverted = last.2;
            if last.1 == i {
                self.next_start = Some(last.0);
            }
        }
    }

    pub(super) fn cut(&mut self, s: u64) {
        let l = self.frame_bits;
        let o = (s - self.base) as usize;
        if o + l > self.bits.len() {
            return;
        }
        let mut bytes = vec![0u8; l / 8];
        for (k, byte) in bytes.iter_mut().enumerate() {
            let mut v = 0u8;
            for j in 0..8 {
                v = (v << 1) | (self.bits[o + 8 * k + j] ^ self.inverted as u8);
            }
            *byte = v;
        }
        let n = bytes.len();
        let sum = bytes[..n - 1].iter().fold(0u8, |a, &b| a.wrapping_add(b));
        let sync = self.sync_idx.map_or("", |i| SYNC_WORDS[i].0);
        if self.frames.len() < 64 {
            self.frames.push(BeaconFrame {
                checksum_ok: sum == bytes[n - 1],
                bytes,
                sync,
            });
        }
    }
}
