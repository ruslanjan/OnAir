// SPDX-License-Identifier: GPL-3.0-or-later
//! Power spectrum with a size that follows the zoom of the plot.
//!
//! [`Spectrum`](crate::Spectrum) has one size for the whole band. A plot
//! that shows 1/64 of the band then has 1/64 of the bins, and a zoom only
//! makes them wider. This block keeps the newest samples (up to its
//! capacity) and makes a frame of any size from them at once, so the plot
//! can ask for more bins when it shows less of the band. The scale is the
//! one of `Spectrum`: Blackman-Harris window, a complex tone of amplitude 1
//! reads 0 dBFS in its bin, DC in the middle.

use crate::spectrum::{MIN_SIZE, blackman_harris};
use crate::util::power_to_db;
use rustfft::{Fft, FftPlanner};
use rusty_air_sdr_core::Complex32;
use std::ops::Range;
use std::sync::Arc;

/// Largest frame (bins) of a [`ZoomSpectrum`].
pub const MAX_ZOOM_SIZE: usize = 1 << 18;

/// The newest samples of the band and a spectrum of a size that can change.
pub struct ZoomSpectrum {
    ring: Vec<Complex32>,
    wpos: usize,
    filled: usize,
    size: usize,
    fft: Arc<dyn Fft<f32>>,
    window: Vec<f32>,
    norm: f32,
    buf: Vec<Complex32>,
    scratch: Vec<Complex32>,
    avg: Vec<f32>,
    alpha: f32,
    have_avg: bool,
}

impl std::fmt::Debug for ZoomSpectrum {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ZoomSpectrum")
            .field("capacity", &self.ring.len())
            .field("size", &self.size)
            .finish()
    }
}

/// A power of two in `MIN_SIZE ..= capacity`.
fn sane(size: usize, capacity: usize) -> usize {
    let mut n = size.clamp(MIN_SIZE, capacity).next_power_of_two();
    if n > capacity {
        n /= 2;
    }
    n
}

impl ZoomSpectrum {
    /// Keeps `capacity` samples (a power of two, 256 ..= [`MAX_ZOOM_SIZE`]);
    /// that is also the largest frame. The first size is 256.
    pub fn new(capacity: usize) -> Self {
        let capacity = sane(capacity, MAX_ZOOM_SIZE);
        let mut z = ZoomSpectrum {
            ring: vec![Complex32::default(); capacity],
            wpos: 0,
            filled: 0,
            size: 0,
            fft: FftPlanner::new().plan_fft_forward(MIN_SIZE),
            window: Vec::new(),
            norm: 1.0,
            buf: Vec::new(),
            scratch: Vec::new(),
            avg: Vec::new(),
            alpha: 0.3,
            have_avg: false,
        };
        z.set_size(MIN_SIZE);
        z
    }

    /// Most samples kept (the largest frame).
    pub fn capacity(&self) -> usize {
        self.ring.len()
    }

    /// Bins of a frame.
    pub fn size(&self) -> usize {
        self.size
    }

    /// Change the size of the frames (rounded to a power of two that the
    /// capacity holds). The average starts again; the samples stay, so the
    /// next frame can be made at once.
    pub fn set_size(&mut self, size: usize) {
        let size = sane(size, self.ring.len());
        if size == self.size {
            return;
        }
        self.size = size;
        self.fft = FftPlanner::new().plan_fft_forward(size);
        self.scratch = vec![Complex32::default(); self.fft.get_inplace_scratch_len()];
        (self.window, self.norm) = blackman_harris(size);
        self.buf = vec![Complex32::default(); size];
        self.avg = vec![0.0; size];
        self.have_avg = false;
    }

    /// Weight of a new frame in the average: 1.0 = no averaging.
    pub fn set_averaging(&mut self, alpha: f32) {
        self.alpha = if alpha.is_finite() { alpha.clamp(0.001, 1.0) } else { 0.3 };
    }

    /// Feed samples. Non-finite samples count as zero.
    pub fn push(&mut self, input: &[Complex32]) {
        let cap = self.ring.len();
        let keep = &input[input.len().saturating_sub(cap)..];
        let first = keep.len().min(cap - self.wpos);
        self.ring[self.wpos..self.wpos + first].copy_from_slice(&keep[..first]);
        self.ring[..keep.len() - first].copy_from_slice(&keep[first..]);
        self.wpos = (self.wpos + keep.len()) % cap;
        self.filled = (self.filled + keep.len()).min(cap);
    }

    /// Forget the samples and the average.
    pub fn reset(&mut self) {
        self.wpos = 0;
        self.filled = 0;
        self.have_avg = false;
    }

    /// Make a frame from the newest `size` samples and add it to the
    /// average. False (and nothing done) while fewer samples are there.
    pub fn frame(&mut self) -> bool {
        let (n, cap) = (self.size, self.ring.len());
        if self.filled < n {
            return false;
        }
        // the newest n samples end at wpos
        let start = (self.wpos + cap - n) % cap;
        let first = n.min(cap - start);
        let (a, b) = (&self.ring[start..start + first], &self.ring[..n - first]);
        for ((d, &x), &w) in self.buf.iter_mut().zip(a.iter().chain(b)).zip(&self.window) {
            *d = if x.re.is_finite() && x.im.is_finite() { x * w } else { Complex32::default() };
        }
        self.fft.process_with_scratch(&mut self.buf, &mut self.scratch);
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
        true
    }

    /// The bins `range` of the averaged frame in dBFS (DC is bin
    /// `size / 2`). Empty before the first frame of this size.
    pub fn db(&self, range: Range<usize>) -> Vec<f32> {
        if !self.have_avg {
            return Vec::new();
        }
        let end = range.end.min(self.size);
        self.avg[range.start.min(end)..end].iter().map(|&p| power_to_db(p)).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Spectrum;
    use std::f64::consts::TAU;

    fn tones(freqs: &[f64], fs: f64, n: usize) -> Vec<Complex32> {
        (0..n)
            .map(|i| {
                let mut s = Complex32::default();
                for f in freqs {
                    let ph = TAU * f * i as f64 / fs;
                    s += Complex32::new(ph.cos() as f32, ph.sin() as f32) * 0.25;
                }
                s
            })
            .collect()
    }

    fn peaks(db: &[f32], over: f32) -> usize {
        (1..db.len() - 1).filter(|&i| db[i] > over && db[i] >= db[i - 1] && db[i] > db[i + 1]).count()
    }

    /// Two carriers 100 Hz apart at 2.4 Msps: one lump in 8192 bins (293 Hz
    /// each), two peaks in 262144 bins.
    #[test]
    fn a_larger_frame_separates_close_carriers() {
        let fs = 2.4e6;
        let x = tones(&[100_000.0, 100_100.0], fs, 300_000);
        let mut coarse = Spectrum::new(8192, fs, 25.0);
        coarse.push(&x);
        assert_eq!(peaks(&coarse.take().unwrap(), -40.0), 1);

        let mut z = ZoomSpectrum::new(1 << 18);
        z.set_size(1 << 18);
        for c in x.chunks(24_000) {
            z.push(c);
        }
        assert!(z.frame());
        let n = z.size();
        let bin = |f: f64| (n as f64 / 2.0 + f / fs * n as f64).round() as usize;
        let part = z.db(bin(99_000.0)..bin(101_000.0));
        assert_eq!(peaks(&part, -40.0), 2);
        // the level of each carrier is right: amplitude 0.25 is -12 dBFS
        let top = part.iter().copied().fold(f32::MIN, f32::max);
        assert!((top + 12.04).abs() < 1.5, "{top}");
    }

    #[test]
    fn the_size_changes_without_a_wait_and_agrees_with_spectrum() {
        let fs = 1.0e6;
        let x = tones(&[-125_000.0], fs, 70_000);
        let mut z = ZoomSpectrum::new(65536);
        assert_eq!((z.capacity(), z.size()), (65536, 256));
        assert!(!z.frame());
        assert!(z.db(0..256).is_empty());
        z.push(&x);
        for n in [1024usize, 65536, 4096] {
            z.set_size(n);
            assert!(z.db(0..n).is_empty(), "a new size has no frame yet");
            assert!(z.frame());
            let db = z.db(0..n);
            let imax = (0..n).max_by(|&a, &b| db[a].total_cmp(&db[b])).unwrap();
            assert_eq!(imax, n / 2 - n / 8);
            assert!((db[imax] + 12.04).abs() < 0.1, "{}", db[imax]);
            // the same samples through Spectrum give the same frame
            let mut s = Spectrum::new(n, fs, 1000.0);
            s.set_averaging(1.0);
            s.push(&x);
            let want = s.take().unwrap();
            assert!((want[imax] - db[imax]).abs() < 0.01);
            assert_eq!(z.db(imax..imax + 1), vec![db[imax]]);
        }
        // sizes are held to the capacity; ranges to the size
        z.set_size(1 << 20);
        assert_eq!(z.size(), 65536);
        z.set_size(0);
        assert_eq!(z.size(), 256);
        assert!(z.frame());
        assert_eq!(z.db(250..9999).len(), 6);
        assert!(z.db(9000..9999).is_empty());
    }

    #[test]
    fn reset_and_bad_samples() {
        let mut z = ZoomSpectrum::new(1000); // 1024
        assert_eq!(z.capacity(), 1024);
        z.set_size(1024);
        z.push(&[Complex32::new(f32::NAN, f32::INFINITY); 5000]);
        z.push(&[]);
        assert!(z.frame());
        assert!(z.db(0..1024).iter().all(|v| v.is_finite()));
        z.reset();
        assert!(!z.frame());
        z.push(&[Complex32::new(0.5, 0.0); 1023]);
        assert!(!z.frame());
        z.push(&[Complex32::new(0.5, 0.0); 1]);
        assert!(z.frame());
        assert!((z.db(512..513)[0] + 6.02).abs() < 0.1);
    }
}
