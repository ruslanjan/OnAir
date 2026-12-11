// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Polyphase analysis filter bank (a uniform channeliser).
//!
//! The bank divides the span (rate `fs`) into `M` bins that are `fs / M`
//! apart. Bin `k` is the signal near `k * fs / M` Hz (`k` from `-M/2` to
//! `M/2 - 1`), mixed to 0 Hz, low-pass filtered and decimated by `M / 2`.
//! The output rate of each bin is thus `2 * fs / M` (two times oversampled),
//! so a signal that is not on a bin centre is still clean in the nearest bin.
//!
//! For each hop of `M / 2` input samples the bank folds the last `L`
//! samples, multiplied by the prototype filter, into `M` sums and does one
//! inverse FFT of size `M`. Then it corrects the phase of each used bin, so
//! the output of a bin is the same as a mixer, a FIR filter and a
//! decimator in sequence (with a continuous phase).
//!
//! Prototype filter: pass band to `0.8 * fs / M`, stop band from
//! `1.2 * fs / M` (the alias of the stop band edge falls on the pass band
//! edge), 70 dB, unity gain at 0 Hz.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// The fewest bins of a bank.
pub const MIN_BINS: usize = 4;
/// The most bins of a bank.
pub const MAX_BINS: usize = 256;

/// Pass band edge, as a fraction of the bin spacing `fs / M`.
pub const PASS_FRAC: f64 = 0.8;

/// A polyphase analysis filter bank (see the module text).
pub struct Pfb {
    m: usize,
    hop: usize,
    rate: f64,
    /// The prototype filter, reversed (`h[n]` at index `L - 1 - n`), zero
    /// padded to a multiple of `M`.
    taps_rev: Vec<f32>,
    /// Input history: the last `L - 1` samples, then the new ones.
    hist: Vec<Complex32>,
    /// Samples of `hist` that are not yet part of a hop.
    fill: usize,
    /// Count of input samples modulo `M` at the newest sample of the next output.
    t_mod: usize,
    fft: Arc<dyn Fft<f32>>,
    fold: Vec<Complex32>,
    scratch: Vec<Complex32>,
    /// `exp(-j 2 pi i / M)`.
    twiddle: Vec<Complex32>,
}

impl std::fmt::Debug for Pfb {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Pfb")
            .field("bins", &self.m)
            .field("rate", &self.rate)
            .field("taps", &self.taps_rev.len())
            .finish()
    }
}

impl Pfb {
    /// A bank of `bins` bins (a power of two, clamped to `MIN_BINS ..= MAX_BINS`)
    /// for input at `rate` samples per second.
    pub fn new(bins: usize, rate: f64) -> Pfb {
        let m = bins
            .clamp(MIN_BINS, MAX_BINS)
            .next_power_of_two()
            .min(MAX_BINS);
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            1.0
        };
        let cutoff = 1.0 / m as f32; // between 0.8 and 1.2 bin spacings
        let transition = 0.4 / m as f32;
        let mut h = rusty_air_sdr_dsp::fir::lowpass_taps(cutoff, transition);
        let l = h.len().div_ceil(m) * m;
        h.resize(l, 0.0);
        let taps_rev: Vec<f32> = h.iter().rev().copied().collect();
        let fft = FftPlanner::new().plan_fft_inverse(m);
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        let twiddle = (0..m)
            .map(|i| {
                let a = -std::f64::consts::TAU * i as f64 / m as f64;
                Complex32::new(a.cos() as f32, a.sin() as f32)
            })
            .collect();
        Pfb {
            m,
            hop: m / 2,
            rate,
            hist: vec![Complex32::default(); l - 1],
            fill: 0,
            t_mod: 0,
            taps_rev,
            fft,
            fold: vec![Complex32::default(); m],
            scratch,
            twiddle,
        }
    }

    /// The number of bins.
    pub fn bins(&self) -> usize {
        self.m
    }

    /// The input rate.
    pub fn rate(&self) -> f64 {
        self.rate
    }

    /// The output rate of each bin (`2 * fs / M`).
    pub fn bin_rate(&self) -> f64 {
        self.rate * 2.0 / self.m as f64
    }

    /// The spacing of the bins (`fs / M`).
    pub fn bin_spacing(&self) -> f64 {
        self.rate / self.m as f64
    }

    /// Length of the prototype filter.
    pub fn taps(&self) -> usize {
        self.taps_rev.len()
    }

    /// The bin nearest to `offset_hz` (from the span centre), as an index
    /// `0..M` (negative bins wrap), and the bin's centre in Hz.
    pub fn nearest_bin(&self, offset_hz: f64) -> (usize, f64) {
        let sp = self.bin_spacing();
        let k = (offset_hz / sp).round();
        let k = if k.is_finite() { k as i64 } else { 0 };
        let idx = k.rem_euclid(self.m as i64) as usize;
        (idx, k as f64 * sp)
    }

    /// Forget the history.
    pub fn reset(&mut self) {
        self.hist.truncate(self.taps_rev.len() - 1);
        self.hist.iter_mut().for_each(|x| *x = Complex32::default());
        self.fill = 0;
        self.t_mod = 0;
    }

    /// Feed `input`. For each wanted bin (`wanted[i]` is a bin index), the
    /// new output samples are appended to `out[i]` (not cleared here).
    /// Non-finite input samples count as zero.
    pub fn process(&mut self, input: &[Complex32], wanted: &[usize], out: &mut [Vec<Complex32>]) {
        let l = self.taps_rev.len();
        let m = self.m;
        for &x in input {
            let x = if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                Complex32::default()
            };
            self.hist.push(x);
            self.fill += 1;
            if self.fill < self.hop {
                continue;
            }
            self.fill = 0;
            // the newest sample of this output is at global index t; t mod M:
            self.t_mod = (self.t_mod + self.hop) % m;
            let base = self.hist.len() - l;
            let win = &self.hist[base..];
            // fold: u[r] = sum_l h[r + lM] x[t - r - lM]. win[L-1-n] = x[t-n],
            // taps_rev[L-1-n] = h[n], so the product at index j has n = L-1-j.
            self.fold.iter_mut().for_each(|v| *v = Complex32::default());
            for (j, (&hv, &xv)) in self.taps_rev.iter().zip(win).enumerate() {
                let n = l - 1 - j;
                self.fold[n % m] += xv * hv;
            }
            self.fft
                .process_with_scratch(&mut self.fold, &mut self.scratch);
            // y_k = exp(-j 2 pi k t / M) * IDFT(u)[k]
            let t = self.t_mod;
            for (i, &k) in wanted.iter().enumerate() {
                if k >= m {
                    continue;
                }
                let tw = self.twiddle[(k * t) % m];
                if let Some(o) = out.get_mut(i) {
                    o.push(self.fold[k] * tw);
                }
            }
            // keep the history short: move the last L-1 samples to the front
            if self.hist.len() > 4 * l + 4096 {
                let keep = self.hist.len() - (l - 1);
                self.hist.drain(..keep);
            }
        }
    }
}

/// The best number of bins for a channel of `bandwidth_hz` that its
/// receiver wants at `rate_hz`, in a span of `span_rate`: the most bins
/// where the bin rate is at least `rate_hz` and the pass band holds the
/// channel wherever it sits between two bins. `None` when even
/// [`MIN_BINS`] bins are too narrow (use the direct path then).
pub fn bins_for(span_rate: f64, rate_hz: f64, bandwidth_hz: f64) -> Option<usize> {
    if !(span_rate > 0.0 && rate_hz > 0.0 && bandwidth_hz >= 0.0) {
        return None;
    }
    // bin rate 2 fs / M >= rate; residual (fs / 2M) + bw / 2 <= PASS_FRAC fs / M
    let by_rate = 2.0 * span_rate / rate_hz;
    let by_bw = if bandwidth_hz > 0.0 {
        (PASS_FRAC - 0.5) * 2.0 * span_rate / bandwidth_hz
    } else {
        f64::INFINITY
    };
    let lim = by_rate.min(by_bw).min(MAX_BINS as f64);
    if lim < MIN_BINS as f64 {
        return None;
    }
    let mut m = MIN_BINS;
    while m * 2 <= lim as usize {
        m *= 2;
    }
    Some(m)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(fs: f64, f: f64, n: usize) -> Vec<Complex32> {
        (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * f * i as f64 / fs;
                Complex32::new(a.cos() as f32, a.sin() as f32)
            })
            .collect()
    }

    fn power(v: &[Complex32]) -> f64 {
        v.iter().map(|x| x.norm_sqr() as f64).sum::<f64>() / v.len().max(1) as f64
    }

    #[test]
    fn a_tone_shows_in_its_bin_only() {
        let fs = 1.0e6;
        let mut p = Pfb::new(32, fs);
        assert_eq!(p.bins(), 32);
        assert_eq!(p.bin_rate(), 62_500.0);
        // tone 3 bins up plus a quarter of a bin
        let f = 3.25 * p.bin_spacing();
        let x = tone(fs, f, 200_000);
        let wanted = [3usize, 4, 2, 29];
        let mut out = vec![Vec::new(); 4];
        p.process(&x, &wanted, &mut out);
        let skip = p.taps() / p.hop + 4;
        let pw: Vec<f64> = out.iter().map(|o| power(&o[skip..])).collect();
        assert!((pw[0] - 1.0).abs() < 0.02, "bin 3 power {}", pw[0]);
        // bin 4: the tone is 0.75 bin spacings away, inside its pass band too
        assert!(pw[1] > 0.9, "bin 4 power {}", pw[1]);
        // bin 2: 1.25 spacings away, in the stop band
        assert!(10.0 * pw[2].log10() < -60.0, "bin 2 {}", pw[2]);
        assert!(10.0 * pw[3].log10() < -60.0, "bin -3 {}", pw[3]);
        // the output of bin 3 is a tone at +0.25 spacings, with a continuous phase
        let o = &out[0][skip..];
        let want = std::f64::consts::TAU * 0.25 * p.bin_spacing() / p.bin_rate();
        for w in o.windows(2).take(500) {
            let d = (w[1] * w[0].conj()).arg() as f64;
            assert!((d - want).abs() < 0.01, "phase step {d} want {want}");
        }
    }

    #[test]
    fn negative_bins_and_block_sizes_agree() {
        let fs = 2.4e6;
        let mut a = Pfb::new(64, fs);
        let mut b = Pfb::new(64, fs);
        let (k, c) = a.nearest_bin(-310e3);
        assert_eq!(k, 64 - 8);
        assert!((c + 300e3).abs() < 1e-6);
        let x = tone(fs, -310e3, 30_000);
        let mut oa = vec![Vec::new()];
        a.process(&x, &[k], &mut oa);
        let mut ob = vec![Vec::new()];
        for ch in x.chunks(37) {
            b.process(ch, &[k], &mut ob);
        }
        assert_eq!(oa[0].len(), ob[0].len());
        for (u, v) in oa[0].iter().zip(&ob[0]) {
            assert!((u - v).norm() < 1e-4);
        }
        let skip = a.taps() / 32 + 2;
        assert!((power(&oa[0][skip..]) - 1.0).abs() < 0.02);
    }

    #[test]
    fn bad_input_and_sizes() {
        let mut p = Pfb::new(3, f64::NAN);
        assert_eq!(p.bins(), 4);
        let mut out = vec![Vec::new(); 2];
        p.process(
            &[Complex32::new(f32::NAN, 1.0); 100],
            &[0, 99],
            &mut out[..1],
        );
        assert!(out[0].iter().all(|x| x.re.is_finite()));
        p.process(&[], &[], &mut []);
        assert_eq!(Pfb::new(100_000, 1e6).bins(), MAX_BINS);
    }

    #[test]
    fn choosing_the_number_of_bins() {
        // POCSAG: 48 kHz, 12.5 kHz wide, in 2.4 Msps
        assert_eq!(bins_for(2.4e6, 48e3, 12.5e3), Some(64));
        // AIS: 96 kHz
        assert_eq!(bins_for(2.4e6, 96e3, 25e3), Some(32));
        // DVB-T in 10 Msps: too wide
        assert_eq!(bins_for(10e6, 9.14e6, 7.6e6), None);
        assert_eq!(bins_for(0.0, 1.0, 1.0), None);
        assert_eq!(bins_for(100e6, 1e3, 1e3), Some(MAX_BINS));
    }
}
