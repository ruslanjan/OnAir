// SPDX-License-Identifier: GPL-3.0-or-later
//! Channelizer: frequency shift and rate change in one block.
//!
//! It replaces a [`crate::Mixer`] followed by a [`Resampler`] and gives the
//! same output (the same filters; only the rounding is different), with
//! fewer passes over the full-rate samples:
//!
//! * The oscillator is a table of 64 rotations and one start phase for each
//!   group of 64 samples. There is no dependency from sample to sample, so
//!   the compiler can use vector instructions (the `Mixer` does one 64-bit
//!   complex rotation for each sample).
//! * The shift is done while the samples are copied into the history of
//!   the first decimator. There is no mixed copy of the block.
//! * The first decimator reads its window from that contiguous history. It
//!   does not push each sample two times into a delay line.
//!
//! The input must be finite ([`crate::condition`] does that for the engine).
//! An input that is not finite cannot damage the state: an output that is
//! not finite becomes zero, and the bad sample leaves the history after one
//! filter length.

use crate::fir::dot;
use crate::resample::Resampler;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::TAU;

/// Samples that share one start phase of the oscillator.
const OSC_GROUP: usize = 64;

/// Oscillator for blocks: `out[i] = in[i] * exp(j (phase + step * i))`.
#[derive(Debug, Clone)]
struct BlockOsc {
    sample_rate: f64,
    shift_hz: f64,
    /// Radians for each sample, 0 ..< 2 pi.
    step: f64,
    /// Phase of the next sample, 0 ..< 2 pi (64-bit: no drift).
    phase: f64,
    /// `exp(j step i)` for `i` in `0 .. OSC_GROUP`.
    table: Vec<Complex32>,
}

fn cis32(ph: f64) -> Complex32 {
    let (s, c) = ph.sin_cos();
    Complex32::new(c as f32, s as f32)
}

impl BlockOsc {
    fn new(sample_rate: f64, shift_hz: f64) -> Self {
        let sample_rate = if sample_rate.is_finite() && sample_rate > 0.0 {
            sample_rate
        } else {
            1.0
        };
        let mut o = BlockOsc {
            sample_rate,
            shift_hz: 0.0,
            step: 0.0,
            phase: 0.0,
            table: vec![Complex32::new(1.0, 0.0); OSC_GROUP],
        };
        o.set_shift(shift_hz);
        o
    }

    /// Change the frequency; the phase stays continuous.
    fn set_shift(&mut self, shift_hz: f64) {
        self.shift_hz = if shift_hz.is_finite() { shift_hz } else { 0.0 };
        self.step = (TAU * self.shift_hz / self.sample_rate).rem_euclid(TAU);
        for (i, t) in self.table.iter_mut().enumerate() {
            *t = cis32(self.step * i as f64);
        }
    }

    /// True when the oscillator is the constant 1 (no shift, no phase).
    fn idle(&self) -> bool {
        self.step == 0.0 && self.phase == 0.0
    }

    /// Shift `input` into `out` (the same length).
    fn mix(&mut self, input: &[Complex32], out: &mut [Complex32]) {
        if self.idle() {
            out.copy_from_slice(input);
            return;
        }
        for (x, y) in input.chunks(OSC_GROUP).zip(out.chunks_mut(OSC_GROUP)) {
            let start = cis32(self.phase);
            for ((x, y), t) in x.iter().zip(y.iter_mut()).zip(&self.table) {
                *y = *x * (*t * start);
            }
            self.phase = (self.phase + self.step * x.len() as f64) % TAU;
        }
    }
}

/// The first decimator stage, with the oscillator in its input copy.
#[derive(Debug, Clone)]
struct ShiftDecimator {
    /// The taps, reversed: the oldest sample of a window comes first.
    rev: Vec<f32>,
    factor: usize,
    /// Inputs since the last output.
    count: usize,
    /// The last `rev.len() - 1` mixed samples, then the mixed block.
    hist: Vec<Complex32>,
}

impl ShiftDecimator {
    fn new(factor: usize, taps: &[f32]) -> Self {
        let rev: Vec<f32> = taps.iter().rev().copied().collect();
        ShiftDecimator {
            hist: vec![Complex32::default(); rev.len() - 1],
            rev,
            factor: factor.max(1),
            count: 0,
        }
    }

    fn process(&mut self, osc: &mut BlockOsc, input: &[Complex32], out: &mut Vec<Complex32>) {
        out.clear();
        let n = self.rev.len();
        let keep = n - 1;
        self.hist.resize(keep + input.len(), Complex32::default());
        osc.mix(input, &mut self.hist[keep..]);
        out.reserve(input.len() / self.factor + 1);
        // the window of the output after input sample `i` is hist[i .. i + n]
        let mut i = self.factor - 1 - self.count;
        while i < input.len() {
            let y = dot(&self.hist[i..i + n], &self.rev);
            let ok = y.re.is_finite() && y.im.is_finite();
            out.push(if ok { y } else { Complex32::default() });
            i += self.factor;
        }
        self.count = (self.count + input.len()) % self.factor;
        self.hist.copy_within(input.len().., 0);
        self.hist.truncate(keep);
    }

    fn reset(&mut self) {
        self.hist.iter_mut().for_each(|v| *v = Complex32::default());
        self.count = 0;
    }
}

/// Frequency shift, then resampling from `in_rate` to `out_rate`: the
/// channel of a receiver, cut from the capture of the radio.
#[derive(Debug, Clone)]
pub struct Channelizer {
    osc: BlockOsc,
    /// The first integer stage of `rs`, when it has one.
    first: Option<ShiftDecimator>,
    rs: Resampler,
    scratch: Vec<Complex32>,
}

impl Channelizer {
    /// Channelizer that moves the signal by `shift_hz` (to bring a signal
    /// at +f Hz to the centre, use -f) and resamples with
    /// [`Resampler::new`]. Bad rates give a pass-through.
    pub fn new(in_rate: f64, out_rate: f64, shift_hz: f64) -> Self {
        let rs: Resampler = Resampler::new(in_rate, out_rate);
        let first = rs
            .first_stage()
            .map(|(factor, taps)| ShiftDecimator::new(factor, taps));
        Channelizer {
            osc: BlockOsc::new(rs.in_rate(), shift_hz),
            first,
            rs,
            scratch: Vec::new(),
        }
    }

    /// Change the shift (the phase stays continuous).
    pub fn set_shift(&mut self, shift_hz: f64) {
        self.osc.set_shift(shift_hz);
    }
    /// The shift in Hz.
    pub fn shift(&self) -> f64 {
        self.osc.shift_hz
    }
    /// Input rate in Hz.
    pub fn in_rate(&self) -> f64 {
        self.rs.in_rate()
    }
    /// Output rate in Hz.
    pub fn out_rate(&self) -> f64 {
        self.rs.out_rate()
    }

    /// Shift and resample a block into `out` (cleared first). The input
    /// must be finite (see the module text).
    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        let mut tmp = std::mem::take(&mut self.scratch);
        match &mut self.first {
            Some(f) => {
                f.process(&mut self.osc, input, &mut tmp);
                self.rs.process_after_first(&tmp, out);
            }
            None if self.osc.idle() => self.rs.process(input, out),
            None => {
                tmp.clear();
                tmp.resize(input.len(), Complex32::default());
                self.osc.mix(input, &mut tmp);
                self.rs.process(&tmp, out);
            }
        }
        self.scratch = tmp;
    }

    /// Clear the filters (the oscillator keeps its phase).
    pub fn reset(&mut self) {
        if let Some(f) = &mut self.first {
            f.reset();
        }
        self.rs.reset();
    }
}

#[cfg(test)]
mod tests;
