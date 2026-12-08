// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ADS-B / Mode S pulse demodulator (port of the idea of core/src/adsb/adsb_demod.cpp, much simplified).
//!
//! Input: complex baseband at 2 Msps. The magnitude is taken at every input sample and, through a 12-tap
//! windowed-sinc half-sample interpolator, between them: a 4 Msps magnitude stream, so a 0.5 us chip is two
//! samples. A preamble (pulses at 0, 1, 3.5 and 4.5 us) is searched with level checks against the noise
//! floor (lower quartile of 256-sample block means) and against the quiet parts of the preamble. Each
//! candidate is sliced at its best quarter-microsecond phase and the two neighbouring phases (the "other
//! sample phase" of a 2 Msps signal); the first slicing whose CRC is right wins, a single-bit repair is only
//! tried when no phase gives a clean CRC.

use onair_adsb::crc;
use onair_core::Complex32;

/// Samples of the 4 Msps magnitude stream per microsecond.
const SPUS: usize = 4;
/// Preamble (8 us) plus the longest frame (112 us), in 4 Msps samples, plus slack for the phase tries.
const FRAME: usize = (8 + 112) * SPUS + 8;
/// Noise blocks.
const BLOCK: usize = 256;
const NBLOCKS: usize = 16;
/// Pulse windows of the preamble (sample offsets of the first sample of each 2-sample pulse).
const PULSES: [usize; 4] = [0, 4, 14, 18];
/// Quiet samples of the preamble, away from the pulse edges.
const QUIET: [usize; 14] = [7, 8, 9, 10, 11, 12, 22, 23, 24, 25, 26, 27, 28, 29];

/// One frame that passed the parity check.
#[derive(Debug, Clone)]
pub struct RawFrame {
    pub bytes: [u8; 14],
    pub bits: i32,
    /// Stream time of the start of the preamble, seconds.
    pub time_s: f64,
    /// Bits repaired by the single-bit correction.
    pub fixed: u32,
    /// Pulse level (linear magnitude) and noise level (mean magnitude of noise).
    pub level: f32,
    pub noise: f32,
}

/// Halfband interpolation taps (Blackman-windowed sinc over 12 samples, centred between sample 5 and 6).
fn interp_taps() -> [f32; 12] {
    let mut c = [0f64; 12];
    let mut sum = 0.0;
    for (k, ck) in c.iter_mut().enumerate() {
        let u = k as f64 - 5.5;
        let sinc = (std::f64::consts::PI * u).sin() / (std::f64::consts::PI * u);
        let w = 0.42
            + 0.5 * (std::f64::consts::PI * u / 6.0).cos()
            + 0.08 * (2.0 * std::f64::consts::PI * u / 6.0).cos();
        *ck = sinc * w;
        sum += *ck;
    }
    let mut t = [0f32; 12];
    for (tk, ck) in t.iter_mut().zip(c) {
        *tk = (ck / sum) as f32;
    }
    t
}

pub struct Demod {
    taps: [f32; 12],
    /// The last 12 input samples (oldest first).
    hist: [Complex32; 12],
    /// Input samples seen.
    n_in: u64,
    /// 4 Msps magnitude, absolute index of mag[0] is `base`.
    mag: Vec<f32>,
    base: u64,
    /// Next absolute 4 Msps index to examine for a preamble.
    scan: u64,
    // noise floor
    block_sum: f64,
    block_n: usize,
    blocks: [f32; NBLOCKS],
    nblocks: usize,
    block_pos: usize,
    noise: f32,
    /// Preambles that passed the level checks.
    pub preambles: u64,
    /// Frames that passed the CRC.
    pub good: u64,
}

impl Default for Demod {
    fn default() -> Self {
        Self::new()
    }
}

impl Demod {
    pub fn new() -> Self {
        Demod {
            taps: interp_taps(),
            hist: [Complex32::default(); 12],
            n_in: 0,
            mag: Vec::with_capacity(16384 + FRAME),
            base: 0,
            scan: 0,
            block_sum: 0.0,
            block_n: 0,
            blocks: [0.0; NBLOCKS],
            nblocks: 0,
            block_pos: 0,
            noise: 0.0,
            preambles: 0,
            good: 0,
        }
    }

    /// Mean noise magnitude (linear), 0 until known.
    pub fn noise(&self) -> f32 {
        self.noise
    }

    fn push_mag(&mut self, m: f32) {
        self.mag.push(m);
        self.block_sum += m as f64;
        self.block_n += 1;
        if self.block_n == BLOCK {
            self.blocks[self.block_pos] = (self.block_sum / BLOCK as f64) as f32;
            self.block_pos = (self.block_pos + 1) % NBLOCKS;
            self.nblocks = (self.nblocks + 1).min(NBLOCKS);
            self.block_sum = 0.0;
            self.block_n = 0;
            if self.nblocks >= 4 {
                let mut v = [0f32; NBLOCKS];
                v[..self.nblocks].copy_from_slice(&self.blocks[..self.nblocks]);
                let v = &mut v[..self.nblocks];
                v.sort_by(|a, b| a.total_cmp(b));
                let est = v[self.nblocks / 4].max(1e-9);
                self.noise = if self.noise > 0.0 {
                    self.noise + 0.5 * (est - self.noise)
                } else {
                    est
                };
            }
        }
    }

    /// Feed input samples. Every slicing that passes the parity check is offered to `sink`, best first;
    /// `sink` returns true when it takes the frame (an address / parity format is only taken for an
    /// aircraft that is known), and the search moves past it.
    pub fn feed(&mut self, iq: &[Complex32], sink: &mut dyn FnMut(&RawFrame) -> bool) {
        for chunk in iq.chunks(8192) {
            for &x in chunk {
                let x =
                    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e6 && x.im.abs() < 1e6
                    {
                        x
                    } else {
                        Complex32::default()
                    };
                self.hist.copy_within(1.., 0);
                self.hist[11] = x;
                self.n_in += 1;
                // hist[5] and hist[6] are the samples either side of the interpolated point
                let mut mid = Complex32::default();
                for (h, t) in self.hist.iter().zip(self.taps.iter()) {
                    mid += h * *t;
                }
                let on = self.hist[5].norm();
                self.push_mag(on);
                self.push_mag(mid.norm());
                // examined as soon as the data is there: the outcome does not depend on how the input is split
                self.scan_frames(sink);
            }
            self.compact();
        }
    }

    /// Time (seconds) of the absolute 4 Msps index `i` (mag[2n] is input sample n - 6).
    fn time_of(&self, i: u64) -> f64 {
        (i as f64 / 2.0 - 6.0).max(0.0) / 2.0e6
    }

    fn compact(&mut self) {
        // keep what the scanner may still need
        let keep_from = self.scan.saturating_sub(4);
        if keep_from > self.base + 32768 {
            let drop = (keep_from - self.base) as usize;
            let drop = drop.min(self.mag.len());
            self.mag.drain(..drop);
            self.base += drop as u64;
        }
    }

    #[inline]
    fn at(&self, i: u64) -> f32 {
        self.mag
            .get((i - self.base) as usize)
            .copied()
            .unwrap_or(0.0)
    }

    /// Preamble score at absolute index `p`: (pulse mean, quiet mean) or None.
    fn preamble(&self, p: u64, thr: f32) -> Option<(f32, f32)> {
        let m = |k: usize| self.at(p + k as u64);
        // cheapest rejection first: the first two pulses
        if m(0) + m(1) < 2.0 * thr || m(4) + m(5) < 2.0 * thr {
            return None;
        }
        let mut pulse = 0.0;
        let mut min_pulse = f32::MAX;
        for &o in &PULSES {
            let v = 0.5 * (m(o) + m(o + 1));
            pulse += v;
            min_pulse = min_pulse.min(v);
        }
        pulse *= 0.25;
        if min_pulse < thr {
            return None;
        }
        // (the 0.5 us gaps between the pulses of a pair are not checked: at 2 Msps a pulse that falls between two
        // samples fills them)
        let quiet = QUIET.iter().map(|&o| m(o)).sum::<f32>() / QUIET.len() as f32;
        if pulse < 2.2 * quiet || min_pulse < 1.6 * quiet {
            return None;
        }
        Some((pulse, quiet))
    }

    /// Slices 112 bits starting with the preamble at `p`: each bit compares the energy of its two halves.
    /// `tie` > 0: a bit whose halves differ by less than `tie` (the pulses fell between the samples and filled
    /// both halves) takes the value of the bit before it, which is right for a run of equal bits.
    fn slice(&self, p: u64, tie: f32, out: &mut [u8; 14]) {
        *out = [0; 14];
        let mut prev = true; // the guard time before the data is quiet, as after a 1
        for k in 0..112 {
            let s = p + 32 + 4 * k as u64;
            let a = self.at(s) + self.at(s + 1);
            let b = self.at(s + 2) + self.at(s + 3);
            let bit = if (a - b).abs() < tie { prev } else { a > b };
            if bit {
                out[k >> 3] |= 0x80 >> (k & 7);
            }
            prev = bit;
        }
    }

    /// Response of a true sample to a chip whose centre is `x` us away (box chip seen by a box sampler).
    #[inline]
    fn tri(x: f64) -> f64 {
        (1.0 - x.abs() * 2.0).max(0.0)
    }

    /// Sequence (Viterbi) slicer. The pulses are modelled as seen through the 2 Msps sampling: a chip of 0.5 us
    /// gives a triangle 1 us wide at the true samples. The amplitude and the timing (to 1/32 us) are fitted on
    /// the preamble, then the two-state trellis (state = the previous bit) picks the bit sequence that fits the
    /// samples best. This decodes the frames whose pulses fall between the samples, where comparing the halves
    /// of a bit sees two equal halves.
    fn viterbi(&self, p: u64, out: &mut [u8; 14]) -> bool {
        let c0 = self.noise as f64;
        // the true (not interpolated) samples have even indices
        let first = p.saturating_sub(4).max(self.base);
        let even0 = first + (first & 1);
        let t_of = |i: u64| (i as f64 - p as f64) * 0.25;
        const PRE: [f64; 4] = [0.25, 1.25, 3.75, 4.75];
        // timing and amplitude on the preamble (samples before 7.75 us, where no data chip reaches)
        let (mut best_d, mut best_a, mut best_r) = (0.0, 0.0, f64::MAX);
        for step in -12..=12 {
            let d = step as f64 / 32.0;
            let (mut st, mut tt) = (0.0, 0.0);
            let mut i = even0;
            while t_of(i) < 7.7 {
                let t = t_of(i);
                let tm = PRE.iter().map(|&c| Self::tri(t - c - d)).sum::<f64>();
                st += (self.at(i) as f64 - c0) * tm;
                tt += tm * tm;
                i += 2;
            }
            if tt <= 0.0 {
                continue;
            }
            let a = st / tt;
            let mut r = 0.0;
            let mut i = even0;
            while t_of(i) < 7.7 {
                let t = t_of(i);
                let tm = PRE.iter().map(|&c| Self::tri(t - c - d)).sum::<f64>();
                let e = self.at(i) as f64 - c0 - a * tm;
                r += e * e;
                i += 2;
            }
            if r < best_r {
                (best_d, best_a, best_r) = (d, a, r);
            }
        }
        if best_a <= 0.0 {
            return false;
        }
        let (d, a) = (best_d, best_a);
        // trellis: metric and bits of the paths ending in bit 0 and bit 1; before the data the line is quiet,
        // which is what a previous bit of 1 leaves (its second chip is off)
        let mut metric = [f64::MAX, 0.0];
        let mut path = [0u128; 2];
        let c1 = |k: usize| 8.25 + k as f64 + d;
        let c2 = |k: usize| 8.75 + k as f64 + d;
        // the even samples with time in [from, to)
        let samples = |from: f64, to: f64| {
            let lo = (p as f64 + from * 4.0).ceil().max(0.0) as u64;
            let lo = lo + (lo & 1);
            (lo..).step_by(2).take_while(move |&i| t_of(i) < to)
        };
        for k in 0..112 {
            let from = c2(k) - 1.0;
            let to = c2(k);
            let mut next = [f64::MAX; 2];
            let mut next_path = [0u128; 2];
            for (prev, &m0) in metric.iter().enumerate() {
                if m0 == f64::MAX {
                    continue;
                }
                let prev_chip2 = if prev == 1 { 0.0 } else { 1.0 };
                for bit in 0..2 {
                    let (ch1, ch2) = if bit == 1 { (1.0, 0.0) } else { (0.0, 1.0) };
                    let mut m = m0;
                    for i in samples(from, to) {
                        let t = t_of(i);
                        let e = c0
                            + a * (prev_chip2 * Self::tri(t - c2(k) + 1.0)
                                + ch1 * Self::tri(t - c1(k))
                                + ch2 * Self::tri(t - c2(k)));
                        let r = self.at(i) as f64 - e;
                        m += r * r;
                    }
                    if m < next[bit] {
                        next[bit] = m;
                        next_path[bit] = (path[prev] << 1) | bit as u128;
                    }
                }
            }
            metric = next;
            path = next_path;
        }
        // the tail: the second chip of the last bit
        for (b, m) in metric.iter_mut().enumerate() {
            if *m == f64::MAX {
                continue;
            }
            let ch2 = if b == 1 { 0.0 } else { 1.0 };
            for i in samples(c2(111), c2(111) + 0.5) {
                let r = self.at(i) as f64 - c0 - a * ch2 * Self::tri(t_of(i) - c2(111));
                *m += r * r;
            }
        }
        let best = if metric[0] <= metric[1] {
            path[0]
        } else {
            path[1]
        };
        *out = [0; 14];
        for k in 0..112 {
            if (best >> (111 - k)) & 1 != 0 {
                out[k >> 3] |= 0x80 >> (k & 7);
            }
        }
        true
    }

    /// Mean contrast of the halves of the first 56 bits, relative to the pulse level.
    fn contrast(&self, p: u64) -> f32 {
        let mut c = 0.0;
        for k in 0..56u64 {
            let s = p + 32 + 4 * k;
            let a = self.at(s) + self.at(s + 1);
            let b = self.at(s + 2) + self.at(s + 3);
            c += (a - b).abs();
        }
        c / (56.0 * 2.0)
    }

    fn scan_frames(&mut self, sink: &mut dyn FnMut(&RawFrame) -> bool) {
        let end = self.base + self.mag.len() as u64;
        if self.scan < self.base {
            self.scan = self.base;
        }
        if self.noise <= 0.0 {
            // no noise estimate yet: nothing can be judged
            self.scan = end.saturating_sub(FRAME as u64).max(self.scan);
            return;
        }
        let thr = self.noise * 2.0;
        while self.scan + FRAME as u64 + 4 <= end {
            let p = self.scan;
            let Some((s0, _)) = self.preamble(p, thr) else {
                self.scan += 1;
                continue;
            };
            // the best alignment within the next 3 samples
            let (mut best, mut best_s) = (p, s0);
            for q in p + 1..p + 4 {
                if let Some((s, _)) = self.preamble(q, thr)
                    && s > best_s
                {
                    best = q;
                    best_s = s;
                }
            }
            let (pulse, _quiet) = self.preamble(best, thr).unwrap_or((best_s, 0.0));
            if self.contrast(best) < 0.35 * pulse {
                self.scan = p + 1;
                continue;
            }
            self.preambles += 1;
            match self.try_frame(best, pulse, sink) {
                Some(bits) => {
                    self.good += 1;
                    self.scan = best + 32 + 4 * bits as u64 - 8;
                }
                None => self.scan = p + 1,
            }
        }
    }

    /// Slices at the best phase and its two neighbours; returns the length of the frame that was taken.
    fn try_frame(
        &self,
        p: u64,
        pulse: f32,
        sink: &mut dyn FnMut(&RawFrame) -> bool,
    ) -> Option<i32> {
        let pm = p.saturating_sub(1).max(self.base);
        // the best phase, the two neighbouring quarter-microsecond phases, then the tie rule (2 x pulse: a and b are sums of two samples)
        let tries = [
            (p, 0.0),
            (pm, 0.0),
            (p + 1, 0.0),
            (p, 0.5 * pulse),
            (p, 0.8 * pulse),
            (pm, 0.6 * pulse),
            (p + 1, 0.6 * pulse),
        ];
        let mut repaired: Vec<RawFrame> = Vec::new();
        // (tie < 0: the sequence slicer)
        for &(q, tie) in tries.iter().chain(std::iter::once(&(p, -1.0))) {
            let mut b = [0u8; 14];
            if tie >= 0.0 {
                self.slice(q, tie, &mut b);
            } else if !self.viterbi(q, &mut b) {
                continue;
            }
            let df = (b[0] >> 3) as i32;
            let bits = crc::df_length(df);
            if bits == 0 {
                continue;
            }
            let rem = crc::crc24(&b, bits);
            let frame = |bytes: [u8; 14], fixed: u32| RawFrame {
                bytes,
                bits,
                time_s: self.time_of(q),
                fixed,
                level: pulse,
                noise: self.noise,
            };
            match df {
                17 | 18 => {
                    if rem == 0 {
                        if sink(&frame(b, 0)) {
                            return Some(bits);
                        }
                    } else {
                        let pos = crc::single_bit_position(bits, rem);
                        // never repair the format field itself
                        if pos >= 5 {
                            let mut fixed = b;
                            fixed[(pos >> 3) as usize] ^= 0x80 >> (pos & 7);
                            if crc::crc24(&fixed, bits) == 0 {
                                repaired.push(frame(fixed, 1));
                            }
                        }
                    }
                }
                // DF11: only the acquisition squitter / replies with interrogator code 0 can be checked
                11 => {
                    if rem == 0 && sink(&frame(b, 0)) {
                        return Some(bits);
                    }
                }
                // address / parity formats: the remainder is the address; the sink knows whether it is an aircraft heard
                0 | 4 | 5 | 16 | 20 | 21 if sink(&frame(b, 0)) => return Some(bits),
                _ => {}
            }
        }
        // a single-bit repair only when no phase gave a clean frame
        for f in &repaired {
            if sink(f) {
                return Some(f.bits);
            }
        }
        None
    }
}
