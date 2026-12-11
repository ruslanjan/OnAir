// SPDX-License-Identifier: GPL-3.0-or-later
//! Power spectrum for the spectrum plot and the waterfall.
//!
//! Blackman-Harris (4-term) window, `rustfft`, exponential averaging in
//! linear power, output in dBFS with DC in the middle (index `size / 2`).
//! Scale: a complex tone of amplitude 1 reads 0 dBFS in its bin.

use crate::util::power_to_db;
use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// Smallest FFT size.
pub const MIN_SIZE: usize = 256;
/// Largest FFT size.
pub const MAX_SIZE: usize = 65536;
/// Equivalent noise bandwidth of the window, in bins (4-term
/// Blackman-Harris).
pub const WINDOW_ENBW_BINS: f64 = 2.0044;

/// Streaming averaged power spectrum.
pub struct Spectrum {
    size: usize,
    sample_rate: f64,
    fps: f32,
    hop: usize,
    fft: Arc<dyn Fft<f32>>,
    window: Vec<f32>,
    norm: f32,
    ring: Vec<Complex32>,
    wpos: usize,
    filled: usize,
    since: usize,
    buf: Vec<Complex32>,
    scratch: Vec<Complex32>,
    avg: Vec<f32>,
    alpha: f32,
    have_avg: bool,
    ready: bool,
}

impl std::fmt::Debug for Spectrum {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Spectrum")
            .field("size", &self.size)
            .field("sample_rate", &self.sample_rate)
            .field("fps", &self.fps)
            .field("alpha", &self.alpha)
            .finish()
    }
}

/// Round to a power of two in `MIN_SIZE ..= MAX_SIZE`.
pub fn sane_size(size: usize) -> usize {
    size.clamp(MIN_SIZE, MAX_SIZE)
        .next_power_of_two()
        .min(MAX_SIZE)
}

/// The 4-term Blackman-Harris window of `size` points and the factor that
/// makes a complex tone of amplitude 1 read power 1 in its bin.
pub fn blackman_harris(size: usize) -> (Vec<f32>, f32) {
    let n = size as f64;
    let window: Vec<f32> = (0..size)
        .map(|i| {
            let x = std::f64::consts::TAU * i as f64 / n;
            (0.35875 - 0.48829 * x.cos() + 0.14128 * (2.0 * x).cos()
                - 0.01168 * (3.0 * x).cos()) as f32
        })
        .collect();
    let sum: f32 = window.iter().sum();
    (window, 1.0 / (sum * sum))
}

impl Spectrum {
    /// Spectrum of `size` bins (rounded up to a power of two, 256 ..= 65536)
    /// for input at `sample_rate`, producing about `fps` frames per second.
    /// Averaging starts at 0.3 (see [`Spectrum::set_averaging`]).
    pub fn new(size: usize, sample_rate: f64, fps: f32) -> Self {
        let size = sane_size(size);
        let fft = FftPlanner::new().plan_fft_forward(size);
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        let (window, norm) = blackman_harris(size);
        let mut s = Spectrum {
            size,
            sample_rate: 1.0,
            fps: 1.0,
            hop: size,
            fft,
            window,
            norm,
            ring: vec![Complex32::default(); size],
            wpos: 0,
            filled: 0,
            since: 0,
            buf: vec![Complex32::default(); size],
            scratch,
            avg: vec![0.0; size],
            alpha: 0.3,
            have_avg: false,
            ready: false,
        };
        s.set_rate(sample_rate, fps);
        s
    }

    /// Change the input rate and the frame rate (frames per second, 0.1 ..= 1000).
    pub fn set_rate(&mut self, sample_rate: f64, fps: f32) {
        self.sample_rate = if sample_rate.is_finite() && sample_rate > 0.0 {
            sample_rate
        } else {
            1.0
        };
        self.fps = if fps.is_finite() {
            fps.clamp(0.1, 1000.0)
        } else {
            25.0
        };
        self.hop = ((self.sample_rate / self.fps as f64).round() as usize).max(1);
        // a lower rate gives a shorter hop: the count of the old one must not pass it
        self.since = self.since.min(self.hop - 1);
    }

    /// Weight of a new frame in the average: 1.0 = no averaging, 0.05 = heavy.
    pub fn set_averaging(&mut self, alpha: f32) {
        self.alpha = if alpha.is_finite() {
            alpha.clamp(0.001, 1.0)
        } else {
            0.3
        };
    }

    /// FFT size (bins per frame).
    pub fn size(&self) -> usize {
        self.size
    }
    /// Input sample rate.
    pub fn sample_rate(&self) -> f64 {
        self.sample_rate
    }
    /// Resolution bandwidth of one bin in Hz (the bin width times the
    /// window's noise bandwidth): `db - 10 log10(rbw)` is dBFS/Hz.
    pub fn rbw_hz(&self) -> f64 {
        self.bin_hz() * WINDOW_ENBW_BINS
    }
    /// Width of one bin in Hz.
    pub fn bin_hz(&self) -> f64 {
        self.sample_rate / self.size as f64
    }
    /// Frequency offset from the centre (Hz) of output index `i`.
    pub fn bin_offset_hz(&self, i: usize) -> f64 {
        (i as f64 - (self.size / 2) as f64) * self.bin_hz()
    }

    /// Feed samples. Non-finite samples count as zero.
    pub fn push(&mut self, input: &[Complex32]) {
        let mut rest = input;
        while !rest.is_empty() {
            let n = rest.len().min(self.hop - self.since);
            let (chunk, tail) = rest.split_at(n);
            rest = tail;
            // Only the newest `size` samples can matter.
            let keep = &chunk[chunk.len().saturating_sub(self.size)..];
            // two block copies (the ring wraps one time at most); a bad
            // sample is made zero in `frame`, only for the frames in use
            let first = keep.len().min(self.size - self.wpos);
            self.ring[self.wpos..self.wpos + first].copy_from_slice(&keep[..first]);
            self.ring[..keep.len() - first].copy_from_slice(&keep[first..]);
            self.wpos = (self.wpos + keep.len()) % self.size;
            self.filled = (self.filled + keep.len()).min(self.size);
            self.since += n;
            if self.since >= self.hop {
                self.since = 0;
                if self.filled >= self.size {
                    self.frame();
                }
            }
        }
    }

    fn frame(&mut self) {
        let n = self.size;
        // Oldest sample is at wpos.
        let (new, old) = self.ring.split_at(self.wpos);
        for ((b, &x), &w) in self
            .buf
            .iter_mut()
            .zip(old.iter().chain(new))
            .zip(&self.window)
        {
            *b = if x.re.is_finite() && x.im.is_finite() {
                x * w
            } else {
                Complex32::default()
            };
        }
        self.fft
            .process_with_scratch(&mut self.buf, &mut self.scratch);
        let half = n / 2;
        for (k, v) in self.buf.iter().enumerate() {
            let p = v.norm_sqr() * self.norm;
            let p = if p.is_finite() { p } else { 0.0 };
            let i = (k + half) % n;
            if self.have_avg {
                self.avg[i] += self.alpha * (p - self.avg[i]);
            } else {
                self.avg[i] = p;
            }
        }
        self.have_avg = true;
        self.ready = true;
    }

    /// The newest averaged frame in dBFS (`size` values, DC at `size / 2`),
    /// or None when no new frame was made since the last call.
    pub fn take(&mut self) -> Option<Vec<f32>> {
        if !self.ready {
            return None;
        }
        self.ready = false;
        Some(self.avg.iter().map(|&p| power_to_db(p)).collect())
    }

    /// Forget the input and the average.
    pub fn reset(&mut self) {
        self.ring.iter_mut().for_each(|v| *v = Complex32::default());
        self.wpos = 0;
        self.filled = 0;
        self.since = 0;
        self.have_avg = false;
        self.ready = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    #[test]
    fn sizes() {
        assert_eq!(sane_size(0), 256);
        assert_eq!(sane_size(1000), 1024);
        assert_eq!(sane_size(4096), 4096);
        assert_eq!(sane_size(usize::MAX), 65536);
    }

    #[test]
    fn peak_at_right_bin() {
        let fs = 2.4e6;
        for (size, bin) in [(1024usize, 100i64), (4096, -700), (16384, 3)] {
            let mut s = Spectrum::new(size, fs, 25.0);
            let f = bin as f64 * fs / size as f64;
            let x: Vec<Complex32> = (0..200_000)
                .map(|i| {
                    let ph = TAU * f * i as f64 / fs;
                    Complex32::new(ph.cos() as f32, ph.sin() as f32)
                })
                .collect();
            assert!(s.take().is_none());
            s.push(&x);
            let frame = s.take().expect("frame");
            assert!(s.take().is_none());
            assert_eq!(frame.len(), size);
            let (imax, &pmax) = frame
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(b.1))
                .unwrap();
            assert_eq!(imax as i64, size as i64 / 2 + bin);
            assert!(pmax.abs() < 0.1, "peak {pmax} dBFS");
            assert!((s.bin_offset_hz(imax) - f).abs() < 1e-6);
            // Far from the tone: window side lobes are below -90 dB.
            let far = (imax + size / 4) % size;
            assert!(frame[far] < -90.0, "{}", frame[far]);
        }
    }

    #[test]
    fn lower_rate_in_the_middle_of_a_hop() {
        let mut s = Spectrum::new(512, 2.4e6, 25.0);
        s.push(&vec![Complex32::new(0.5, 0.0); 90_000]);
        s.set_rate(1.024e6, 25.0);
        s.push(&[Complex32::new(0.5, 0.0); 50_000]);
        assert!(s.take().is_some());
    }

    #[test]
    fn frame_rate_and_bad_input() {
        let mut s = Spectrum::new(512, 48_000.0, 10.0);
        let mut frames = 0;
        for _ in 0..100 {
            s.push(&[Complex32::new(0.5, 0.0); 480]);
            if s.take().is_some() {
                frames += 1;
            }
        }
        assert_eq!(frames, 10);
        s.push(&[Complex32::new(f32::NAN, f32::INFINITY); 10_000]);
        s.push(&[]);
        let f = s.take().unwrap();
        assert!(f.iter().all(|v| v.is_finite()));
        let mut s = Spectrum::new(300, f64::NAN, f32::NAN);
        s.push(&[Complex32::new(1.0, 0.0); 1000]);
    }

    /// The noise floor per bin is the noise power times ENBW / N: a larger
    /// FFT shows weak stations further above it (finding F7).
    #[test]
    fn noise_floor_follows_the_size_and_the_rbw() {
        let mut seed = 99u64;
        let noise: Vec<Complex32> = (0..400_000)
            .map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                let u = ((seed & 0xffff_ffff) as f64 + 0.5) / 4_294_967_296.0;
                let v = (seed >> 32) as f64 / 4_294_967_296.0;
                let r = (-u.ln()).sqrt(); // power 1
                Complex32::new((r * (TAU * v).cos()) as f32, (r * (TAU * v).sin()) as f32)
            })
            .collect();
        for n in [2048usize, 32768] {
            let mut s = Spectrum::new(n, 2.4e6, 10.0);
            s.set_averaging(0.05);
            let mut last = None;
            for c in noise.chunks(24_000) {
                s.push(c);
                if let Some(f) = s.take() {
                    last = Some(f);
                }
            }
            let mut f = last.expect("frames");
            f.sort_by(f32::total_cmp);
            let mean_db = f[f.len() / 2] + 1.6; // the median of an exponential is 1.6 dB low
            let want = 10.0 * (WINDOW_ENBW_BINS / n as f64).log10();
            assert!(
                (f64::from(mean_db) - want).abs() < 1.0,
                "{n}: {mean_db} dB, want {want}"
            );
            assert!((s.rbw_hz() - 2.4e6 / n as f64 * 2.0044).abs() < 1e-6);
        }
    }
}
