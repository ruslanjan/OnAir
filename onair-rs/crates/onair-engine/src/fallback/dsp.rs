// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SEAM: the engine's own small DSP blocks (spectrum, mixer, resampler,
//! audio resampler). They are simple and correct, not fast. The integrator
//! replaces them with the `onair-dsp` blocks through `crate::deps`.

use onair_core::{AudioBlock, Complex32};
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

// ---------------------------------------------------------------- spectrum

/// At most this many FFT frames are averaged into one published spectrum;
/// the samples in between are skipped (the display is statistical).
const MAX_FRAMES_PER_PUBLISH: u32 = 16;

/// Power spectrum in dBFS with DC in the middle, averaged over the frames of
/// one publish interval. A full-scale complex tone reads 0 dBFS.
pub struct Spectrum {
    size: usize,
    fft: Arc<dyn Fft<f32>>,
    window: Vec<f32>,
    norm: f32,
    buf: Vec<Complex32>,
    scratch: Vec<Complex32>,
    fill: usize,
    acc: Vec<f32>,
    frames: u32,
    since: f64,
    every: f64,
    fps: f64,
    out: Vec<f32>,
}

impl Spectrum {
    pub fn new(size: usize, rate: f64, fps: f32) -> Spectrum {
        let size = size.clamp(16, 1 << 16);
        let fft = FftPlanner::<f32>::new().plan_fft_forward(size);
        let window: Vec<f32> = (0..size)
            .map(|i| {
                let x = std::f64::consts::TAU * i as f64 / size as f64;
                (0.5 - 0.5 * x.cos()) as f32
            })
            .collect();
        let sum: f32 = window.iter().sum();
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        let mut s = Spectrum {
            size,
            fft,
            window,
            norm: 1.0 / (sum * sum).max(1e-30),
            buf: vec![Complex32::default(); size],
            scratch,
            fill: 0,
            acc: vec![0.0; size],
            frames: 0,
            since: 0.0,
            every: 1.0,
            fps: 25.0,
            out: Vec::new(),
        };
        s.fps = if fps.is_finite() && fps > 0.0 {
            fps as f64
        } else {
            25.0
        };
        s.set_rate(rate);
        s
    }

    pub fn size(&self) -> usize {
        self.size
    }

    pub fn set_rate(&mut self, rate: f64) {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            1.0
        };
        self.every = (rate / self.fps).max(1.0);
    }

    /// Feed samples. Returns true when `frame()` holds a new spectrum.
    pub fn push(&mut self, x: &[Complex32]) -> bool {
        let mut ready = false;
        let mut i = 0;
        while i < x.len() {
            let take = (self.size - self.fill).min(x.len() - i);
            self.buf[self.fill..self.fill + take].copy_from_slice(&x[i..i + take]);
            self.fill += take;
            i += take;
            self.since += take as f64;
            if self.fill == self.size {
                self.fill = 0;
                if self.frames < MAX_FRAMES_PER_PUBLISH {
                    self.add_frame();
                }
            }
            if self.since >= self.every && self.frames > 0 {
                self.publish();
                ready = true;
            }
        }
        ready
    }

    fn add_frame(&mut self) {
        for (v, w) in self.buf.iter_mut().zip(&self.window) {
            *v = if v.re.is_finite() && v.im.is_finite() {
                *v * *w
            } else {
                Complex32::default()
            };
        }
        self.fft
            .process_with_scratch(&mut self.buf, &mut self.scratch);
        for (a, v) in self.acc.iter_mut().zip(&self.buf) {
            *a += v.norm_sqr();
        }
        self.frames += 1;
    }

    fn publish(&mut self) {
        let k = self.norm / self.frames as f32;
        let half = self.size / 2;
        self.out.clear();
        self.out.reserve(self.size);
        for i in 0..self.size {
            let p = self.acc[(i + half) % self.size] * k;
            self.out.push(10.0 * (p + 1e-20).log10());
        }
        self.acc.iter_mut().for_each(|a| *a = 0.0);
        self.frames = 0;
        self.since = 0.0;
    }

    pub fn frame(&self) -> &[f32] {
        &self.out
    }
}

// ---------------------------------------------------------------- mixer

/// Shifts the signal by `shift` Hz (multiplies by e^{j 2 pi shift t}).
pub struct Mixer {
    rot: (f64, f64),
    step: (f64, f64),
    on: bool,
    count: u32,
}

impl Mixer {
    pub fn new(shift: f64, rate: f64) -> Mixer {
        let w = if rate > 0.0 && shift.is_finite() {
            std::f64::consts::TAU * shift / rate
        } else {
            0.0
        };
        Mixer {
            rot: (1.0, 0.0),
            step: (w.cos(), w.sin()),
            on: w != 0.0,
            count: 0,
        }
    }

    pub fn process(&mut self, x: &mut [Complex32]) {
        if !self.on {
            return;
        }
        for v in x {
            let (c, s) = self.rot;
            let (re, im) = (v.re as f64, v.im as f64);
            *v = Complex32::new((re * c - im * s) as f32, (re * s + im * c) as f32);
            self.rot = (
                c * self.step.0 - s * self.step.1,
                c * self.step.1 + s * self.step.0,
            );
            self.count += 1;
            if self.count >= 1024 {
                self.count = 0;
                let m = (self.rot.0 * self.rot.0 + self.rot.1 * self.rot.1).sqrt();
                if m > 0.0 && m.is_finite() {
                    self.rot = (self.rot.0 / m, self.rot.1 / m);
                } else {
                    self.rot = (1.0, 0.0);
                }
            }
        }
    }
}

// ---------------------------------------------------------------- resampler

const PHASES: usize = 256;
/// Zero crossings of the windowed sinc on each side.
const ZERO_CROSSINGS: f64 = 6.0;

/// Arbitrary-ratio complex resampler: windowed-sinc (Blackman) low-pass at
/// 0.45 of the lower rate, evaluated from a polyphase table (nearest phase).
pub struct Resampler {
    bypass: bool,
    step: f64,
    half: usize,
    table: Vec<f32>,
    hist: Vec<Complex32>,
    t: f64,
}

impl Resampler {
    pub fn new(in_rate: f64, out_rate: f64) -> Resampler {
        let ok = in_rate.is_finite() && out_rate.is_finite() && in_rate > 0.0 && out_rate > 0.0;
        if !ok || (in_rate - out_rate).abs() < 1e-6 {
            return Resampler {
                bypass: true,
                step: 1.0,
                half: 0,
                table: Vec::new(),
                hist: Vec::new(),
                t: 0.0,
            };
        }
        let step = in_rate / out_rate;
        let fc = 0.45 / step.max(1.0); // cycles per input sample
        let half = ((ZERO_CROSSINGS / (2.0 * fc)).ceil() as usize).max(2);
        let taps = 2 * half;
        let mut table = vec![0.0f32; (PHASES + 1) * taps];
        for p in 0..=PHASES {
            let mu = p as f64 / PHASES as f64;
            let row = &mut table[p * taps..(p + 1) * taps];
            let mut sum = 0.0;
            for (k, r) in row.iter_mut().enumerate() {
                let x = k as f64 - (half as f64 - 1.0) - mu;
                let h = kernel(x, fc, half as f64);
                *r = h as f32;
                sum += h;
            }
            if sum.abs() > 1e-12 {
                row.iter_mut().for_each(|r| *r = (*r as f64 / sum) as f32);
            }
        }
        Resampler {
            bypass: false,
            step,
            half,
            table,
            hist: vec![Complex32::default(); half - 1],
            t: (half - 1) as f64,
        }
    }

    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        if self.bypass {
            out.extend_from_slice(x);
            return;
        }
        self.hist.extend_from_slice(x);
        let taps = 2 * self.half;
        loop {
            let n = self.t.floor() as usize;
            if n + self.half >= self.hist.len() {
                break;
            }
            let mu = self.t - n as f64;
            let p = ((mu * PHASES as f64).round() as usize).min(PHASES);
            let row = &self.table[p * taps..(p + 1) * taps];
            let base = n + 1 - self.half;
            let mut acc = Complex32::default();
            for (h, v) in row.iter().zip(&self.hist[base..base + taps]) {
                acc += *v * *h;
            }
            out.push(acc);
            self.t += self.step;
        }
        let keep_from = (self.t.floor() as usize).saturating_sub(self.half - 1);
        if keep_from > 0 {
            let keep_from = keep_from.min(self.hist.len());
            self.hist.drain(..keep_from);
            self.t -= keep_from as f64;
        }
    }
}

fn kernel(x: f64, fc: f64, half: f64) -> f64 {
    if x.abs() >= half {
        return 0.0;
    }
    let a = 2.0 * fc * x;
    let sinc = if a.abs() < 1e-12 {
        1.0
    } else {
        (std::f64::consts::PI * a).sin() / (std::f64::consts::PI * a)
    };
    let n = (x + half) / (2.0 * half); // 0..1
    let tau = std::f64::consts::TAU;
    let w = 0.42 - 0.5 * (tau * n).cos() + 0.08 * (2.0 * tau * n).cos();
    2.0 * fc * sinc * w
}

// ---------------------------------------------------------------- audio

/// Linear-interpolating resampler for audio, to stereo frames at the device rate.
pub struct AudioResampler {
    out_rate: u32,
    in_rate: u32,
    pos: f64,
    prev: [f32; 2],
    frames: Vec<[f32; 2]>,
}

impl AudioResampler {
    pub fn new(out_rate: u32) -> AudioResampler {
        AudioResampler {
            out_rate: out_rate.max(1),
            in_rate: 0,
            pos: 0.0,
            prev: [0.0; 2],
            frames: Vec::new(),
        }
    }

    pub fn process(&mut self, block: &AudioBlock, out: &mut Vec<[f32; 2]>) {
        if block.rate == 0 || block.channels == 0 {
            return;
        }
        if block.rate != self.in_rate {
            self.in_rate = block.rate;
            self.pos = 0.0;
            self.prev = [0.0; 2];
        }
        let ch = block.channels as usize;
        self.frames.clear();
        for f in block.samples.chunks_exact(ch) {
            let clean = |v: f32| {
                if v.is_finite() {
                    v.clamp(-1.0, 1.0)
                } else {
                    0.0
                }
            };
            let l = clean(f[0]);
            let r = if ch > 1 { clean(f[1]) } else { l };
            self.frames.push([l, r]);
        }
        let n = self.frames.len();
        if n == 0 {
            return;
        }
        let step = self.in_rate as f64 / self.out_rate as f64;
        let at = |i: usize, s: &Self| if i == 0 { s.prev } else { s.frames[i - 1] };
        while self.pos + 1.0 <= n as f64 {
            let i = self.pos.floor() as usize;
            let fr = (self.pos - i as f64) as f32;
            let (a, b) = (at(i, self), at(i + 1, self));
            out.push([a[0] + (b[0] - a[0]) * fr, a[1] + (b[1] - a[1]) * fr]);
            self.pos += step;
        }
        self.pos -= n as f64;
        self.prev = self.frames[n - 1];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(f: f64, rate: f64, n: usize) -> Vec<Complex32> {
        (0..n)
            .map(|i| {
                let p = std::f64::consts::TAU * f * i as f64 / rate;
                Complex32::new(p.cos() as f32, p.sin() as f32)
            })
            .collect()
    }

    #[test]
    fn spectrum_peak_and_level() {
        let mut s = Spectrum::new(1024, 1024.0 * 25.0, 25.0);
        let x = tone(1024.0 * 25.0 / 8.0, 1024.0 * 25.0, 1024 * 25);
        assert!(s.push(&x));
        let f = s.frame();
        let (peak, v) = f
            .iter()
            .enumerate()
            .fold((0, f32::MIN), |a, (i, &v)| if v > a.1 { (i, v) } else { a });
        assert_eq!(peak, 512 + 128);
        assert!(v.abs() < 0.5, "full-scale tone reads {v} dBFS");
    }

    #[test]
    fn mixer_moves_tone_to_dc() {
        let mut x = tone(1000.0, 48000.0, 4800);
        Mixer::new(-1000.0, 48000.0).process(&mut x);
        for v in &x[100..] {
            assert!((v.re - 1.0).abs() < 1e-3 && v.im.abs() < 1e-3);
        }
    }

    #[test]
    fn resampler_keeps_inband_tone_and_rejects_out_of_band() {
        let (fi, fo) = (240_000.0, 48_000.0);
        let mut r = Resampler::new(fi, fo);
        let mut out = Vec::new();
        for chunk in tone(3000.0, fi, 240_000).chunks(4567) {
            r.process(chunk, &mut out);
        }
        assert!((out.len() as i64 - 48_000).abs() < 200, "{}", out.len());
        let p: f32 =
            out[1000..].iter().map(|v| v.norm_sqr()).sum::<f32>() / (out.len() - 1000) as f32;
        assert!((p - 1.0).abs() < 0.02, "in-band power {p}");
        // a tone at 60 kHz is outside the 48 kHz output band
        let mut r = Resampler::new(fi, fo);
        let mut out = Vec::new();
        r.process(&tone(60_000.0, fi, 240_000), &mut out);
        let p: f32 =
            out[1000..].iter().map(|v| v.norm_sqr()).sum::<f32>() / (out.len() - 1000) as f32;
        assert!(p < 1e-4, "alias power {p}");
    }

    #[test]
    fn resampler_upsamples() {
        let mut r = Resampler::new(48_000.0, 96_000.0);
        let mut out = Vec::new();
        r.process(&tone(1000.0, 48_000.0, 48_000), &mut out);
        assert!((out.len() as i64 - 96_000).abs() < 100);
    }

    #[test]
    fn audio_resampler_ratio() {
        let mut a = AudioResampler::new(48_000);
        let mut out = Vec::new();
        let b = AudioBlock {
            rate: 24_000,
            channels: 1,
            samples: vec![0.5; 2400],
        };
        for _ in 0..10 {
            a.process(&b, &mut out);
        }
        assert!((out.len() as i64 - 48_000).abs() < 4);
        assert!(
            out[100..]
                .iter()
                .all(|f| (f[0] - 0.5).abs() < 1e-6 && (f[1] - 0.5).abs() < 1e-6)
        );
    }
}
