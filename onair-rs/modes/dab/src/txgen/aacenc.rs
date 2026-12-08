// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A small AAC-LC encoder with the 960 sample transform of DAB+ (port of `AacLcEncoder` in `core/src/dab/dab_gen_aac.cpp`): one raw_data_block of a
//! channel pair (or single channel) element, long blocks, sine window, one scale factor (the global gain) for all bands, no TNS / M/S / prediction.
//! 48 kHz only (the 960 band table of 48 kHz). The Huffman code words come from `rusty_aac::encode`. For the test signal only.

use rustfft::num_complex::Complex32;
use rustfft::{Fft, FftPlanner};
use rusty_aac::encode::{BitWriter, spectral_bits, spectral_emit};
use std::sync::Arc;

const N: usize = 960;
const W: usize = 1920;
/// Scale factor bands of the 960 transform at 48 kHz (49 bands).
const SWB: [usize; 50] = [
    0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 48, 56, 64, 72, 80, 88, 96, 108, 120, 132, 144, 160,
    176, 196, 216, 240, 264, 292, 320, 352, 384, 416, 448, 480, 512, 544, 576, 608, 640, 672, 704,
    736, 768, 800, 832, 864, 896, 928, 960,
];
const NSFB: usize = 49;

pub struct AacEncoder {
    ch: usize,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    pre: Vec<Complex32>,
    post: Vec<Complex32>,
    prev: Vec<Vec<f32>>,
    spec: Vec<Vec<f32>>,
    buf: Vec<Complex32>,
}

impl AacEncoder {
    pub fn new(channels: usize) -> Self {
        let ch = channels.clamp(1, 2);
        let fft = FftPlanner::new().plan_fft_forward(W);
        let pi = std::f64::consts::PI;
        let win = (0..W)
            .map(|n| (pi * (n as f64 + 0.5) / W as f64).sin() as f32)
            .collect();
        let pre = (0..W)
            .map(|n| Complex32::from_polar(1.0, (-pi * n as f64 / W as f64) as f32))
            .collect();
        let n0 = (N as f64 + 1.0) / 2.0;
        let post = (0..N)
            .map(|k| {
                Complex32::from_polar(1.0, (-2.0 * pi * n0 * (k as f64 + 0.5) / W as f64) as f32)
            })
            .collect();
        AacEncoder {
            ch,
            fft,
            win,
            pre,
            post,
            prev: vec![vec![0.0; N]; ch],
            spec: vec![vec![0.0; N]; ch],
            buf: vec![Complex32::new(0.0, 0.0); W],
        }
    }

    fn mdct(&mut self, c: usize, cur: &[f32]) {
        for n in 0..W {
            let x = if n < N { self.prev[c][n] } else { cur[n - N] };
            self.buf[n] = self.pre[n] * (x * self.win[n] * 32768.0);
        }
        self.fft.process(&mut self.buf);
        for k in 0..N {
            self.spec[c][k] = 2.0 * (self.buf[k] * self.post[k]).re;
        }
        self.prev[c].copy_from_slice(cur);
    }

    /// The individual channel stream of channel `c` at global gain `gg`; `None` when a value is too large.
    fn channel_stream(&self, c: usize, gg: u32, w: &mut BitWriter) -> Option<()> {
        let g = 2f64.powf((gg as f64 - 100.0) / 4.0);
        let q: Vec<i32> = self.spec[c]
            .iter()
            .map(|&x| {
                let v = ((x.abs() as f64 / g).powf(0.75) + 0.4054) as i32;
                if x < 0.0 { -v } else { v }
            })
            .collect();
        if q.iter().any(|v| v.abs() > 8191) {
            return None;
        }
        let mut max_sfb = 0;
        for b in 0..NSFB {
            if q[SWB[b]..SWB[b + 1]].iter().any(|&v| v != 0) {
                max_sfb = b + 1;
            }
        }
        let mut cb_of = [0usize; NSFB];
        for b in 0..max_sfb {
            let band = &q[SWB[b]..SWB[b + 1]];
            let mx = band.iter().map(|v| v.abs()).max().unwrap_or(0);
            if mx == 0 {
                continue;
            }
            let (mut best, mut best_bits) = (0usize, usize::MAX);
            const LAV: [i32; 12] = [0, 1, 1, 2, 2, 4, 4, 7, 7, 12, 12, 8191];
            for (cb, &lav) in LAV.iter().enumerate().skip(1) {
                if mx > lav {
                    continue;
                }
                let dim = if cb <= 4 { 4 } else { 2 };
                let mut bits = 0usize;
                let mut ok = true;
                for t in band.chunks_exact(dim) {
                    match spectral_bits(cb, t) {
                        Some(b) => bits += b,
                        None => {
                            ok = false;
                            break;
                        }
                    }
                }
                if ok && bits < best_bits {
                    best_bits = bits;
                    best = cb;
                }
            }
            if best == 0 {
                return None;
            }
            cb_of[b] = best;
        }
        w.write(gg, 8);
        w.write(0, 1); // ics_reserved_bit
        w.write(0, 2); // ONLY_LONG_SEQUENCE
        w.write(0, 1); // sine window
        w.write(max_sfb as u32, 6);
        w.write(0, 1); // predictor_data_present
        let mut b = 0;
        while b < max_sfb {
            let mut e = b;
            while e < max_sfb && cb_of[e] == cb_of[b] {
                e += 1;
            }
            w.write(cb_of[b] as u32, 4);
            let mut len = e - b;
            while len >= 31 {
                w.write(31, 5);
                len -= 31;
            }
            w.write(len as u32, 5);
            b = e;
        }
        for &cb in cb_of.iter().take(max_sfb) {
            if cb != 0 {
                w.write(0, 1); // scale factor difference 0 (code word "0")
            }
        }
        w.write(0, 3); // pulse, TNS, gain control
        for (b, &cb) in cb_of.iter().enumerate().take(max_sfb) {
            if cb == 0 {
                continue;
            }
            let dim = if cb <= 4 { 4 } else { 2 };
            for t in q[SWB[b]..SWB[b + 1]].chunks_exact(dim) {
                spectral_emit(cb, t, w);
            }
        }
        Some(())
    }

    fn fit(&self, c: usize, bits: usize) -> Option<BitWriter> {
        let try_gg = |gg: u32| {
            let mut w = BitWriter::new();
            self.channel_stream(c, gg, &mut w)
                .filter(|_| w.bit_len() <= bits)
                .map(|_| w)
        };
        let (mut lo, mut hi) = (40u32, 255u32);
        while lo < hi {
            let mid = (lo + hi) / 2;
            if try_gg(mid).is_some() {
                hi = mid;
            } else {
                lo = mid + 1;
            }
        }
        (lo..=255).find_map(try_gg)
    }

    /// Encodes 960 interleaved samples per channel (in -1..1) into exactly `budget` bytes.
    pub fn encode(&mut self, pcm: &[f32], budget: usize) -> Vec<u8> {
        let mut one = vec![0f32; N];
        for c in 0..self.ch {
            for (i, v) in one.iter_mut().enumerate() {
                *v = pcm.get(i * self.ch + c).copied().unwrap_or(0.0);
            }
            self.mdct(c, &one);
        }
        let total = budget * 8;
        let head = |w: &mut BitWriter, ch: usize| {
            w.write(if ch == 1 { 0 } else { 1 }, 3);
            w.write(0, 4);
            if ch == 2 {
                w.write(0, 1); // common_window
            }
        };
        let mut out = BitWriter::new();
        head(&mut out, self.ch);
        let overhead = out.bit_len() + 3;
        let mut left = total.saturating_sub(overhead);
        let mut ok = true;
        for c in 0..self.ch {
            let share = if c == self.ch - 1 {
                left
            } else {
                left / self.ch
            };
            match self.fit(c, share) {
                Some(s) => {
                    left -= s.bit_len();
                    out.append(&s);
                }
                None => {
                    ok = false;
                    break;
                }
            }
        }
        if !ok {
            out = BitWriter::new();
            head(&mut out, self.ch);
            for _ in 0..self.ch {
                out.write(100, 8);
                out.write(0, 11);
                out.write(0, 3);
            }
        }
        out.write(7, 3); // ID_END
        let mut bytes = out.into_bytes();
        bytes.resize(budget, 0);
        bytes
    }
}
