// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared helpers of the modes of this crate: a deterministic random generator and white noise (tests and generators), the FM
//! discriminator front end in Hz, a sample ring with absolute indices, correlation and least-squares level fits, audio output and
//! an FSK modulator for the generators.

use onair_core::{AudioBlock, Complex32, RxOutput};
use onair_dsp::fir::lowpass_taps;
use onair_dsp::{AudioResampler, ComplexFir};
use std::f64::consts::PI;

/// xorshift64* generator: deterministic, the same on every platform.
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        let mut r = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x2545_F491_4F6C_DD1D);
        if r.0 == 0 {
            r.0 = 1;
        }
        r.next_u64();
        r
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [0, 1).
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0)
    }
    pub fn byte(&mut self) -> u8 {
        (self.next_u64() >> 40) as u8
    }
    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f32 {
        let u = self.uni().max(1e-300);
        let v = self.uni();
        ((-2.0 * u.ln()).sqrt() * (2.0 * PI * v).cos()) as f32
    }
}

/// Adds complex white Gaussian noise of total power `var` to `x`.
pub fn add_noise(rng: &mut Rng, x: &mut [Complex32], var: f32) {
    if var <= 0.0 || !var.is_finite() {
        return;
    }
    let s = (var / 2.0).sqrt();
    for v in x {
        *v += Complex32::new(rng.gauss() * s, rng.gauss() * s);
    }
}

/// Noise power (whole band of `fs`) that gives `snr_db` for a carrier of amplitude `amp` measured in `bw` Hz.
pub fn noise_var(amp: f32, snr_db: f32, bw: f64, fs: f64) -> f32 {
    let n_bw = f64::from(amp * amp) / 10f64.powf(f64::from(snr_db) / 10.0);
    (n_bw * fs / bw) as f32
}

/// Pearson correlation of `v` with the pattern `s` (0 when either is flat).
pub fn pearson(v: &[f32], s: &[i8]) -> f32 {
    let n = v.len().min(s.len());
    if n == 0 {
        return 0.0;
    }
    let mv = v[..n].iter().map(|&x| f64::from(x)).sum::<f64>() / n as f64;
    let ms = s[..n].iter().map(|&x| f64::from(x)).sum::<f64>() / n as f64;
    let (mut c, mut a, mut b) = (0.0, 0.0, 0.0);
    for i in 0..n {
        let x = f64::from(v[i]) - mv;
        let y = f64::from(s[i]) - ms;
        c += x * y;
        a += x * x;
        b += y * y;
    }
    if a > 0.0 && b > 0.0 {
        let r = c / (a * b).sqrt();
        if r.is_finite() {
            return r as f32;
        }
    }
    0.0
}

/// Least squares `v = g * s + d`; returns (g, d).
pub fn ls_fit(s: &[f32], v: &[f32]) -> (f64, f64) {
    let n = v.len().min(s.len());
    if n == 0 {
        return (0.0, 0.0);
    }
    let ms = s[..n].iter().map(|&x| f64::from(x)).sum::<f64>() / n as f64;
    let mv = v[..n].iter().map(|&x| f64::from(x)).sum::<f64>() / n as f64;
    let (mut c, mut a) = (0.0, 0.0);
    for i in 0..n {
        let ds = f64::from(s[i]) - ms;
        c += ds * (f64::from(v[i]) - mv);
        a += ds * ds;
    }
    let g = if a > 0.0 { c / a } else { 0.0 };
    if !g.is_finite() {
        return (0.0, 0.0);
    }
    (g, mv - g * ms)
}

/// A ring of the last `2^bits` values with absolute indices.
#[derive(Clone, Debug)]
pub struct Ring {
    buf: Vec<f32>,
    mask: usize,
    /// Values pushed so far.
    pub n: i64,
}

impl Ring {
    pub fn new(bits: u32) -> Ring {
        Ring {
            buf: vec![0.0; 1 << bits],
            mask: (1 << bits) - 1,
            n: 0,
        }
    }
    pub fn push(&mut self, v: f32) {
        self.buf[(self.n as usize) & self.mask] = v;
        self.n += 1;
    }
    /// The value at absolute index `i` (0 for indices before the start).
    pub fn at(&self, i: i64) -> f32 {
        if i < 0 {
            return 0.0;
        }
        self.buf[(i as usize) & self.mask]
    }
    /// Linear interpolation at a fractional index.
    pub fn at_f(&self, t: f64) -> f32 {
        let i = t.floor();
        let f = (t - i) as f32;
        let i = i as i64;
        self.at(i) * (1.0 - f) + self.at(i + 1) * f
    }
    pub fn clear(&mut self) {
        self.buf.iter_mut().for_each(|v| *v = 0.0);
        self.n = 0;
    }
}

/// Channel filter and FM discriminator: complex baseband in, the instantaneous frequency in Hz out.
pub struct FmFront {
    fir: ComplexFir,
    prev: Complex32,
    k: f32,
    buf: Vec<Complex32>,
    /// Channel power (mean |x|^2 after the filter), smoothed over about 10 ms.
    pub pwr: f32,
    pwr_k: f32,
    /// |x|^2 of each filtered sample of the last block.
    pub inst: Vec<f32>,
}

impl FmFront {
    /// `cut_hz`: the filter's -6 dB point, `trans_hz` its transition width.
    pub fn new(fs: f64, cut_hz: f64, trans_hz: f64) -> FmFront {
        FmFront {
            fir: ComplexFir::new(lowpass_taps((cut_hz / fs) as f32, (trans_hz / fs) as f32)),
            prev: Complex32::default(),
            k: (fs / (2.0 * PI)) as f32,
            buf: Vec::new(),
            pwr: 0.0,
            pwr_k: (1.0 / (0.01 * fs)) as f32,
            inst: Vec::new(),
        }
    }
    /// Filters and demodulates a block; the frequencies (Hz) go to `f`.
    pub fn process(&mut self, iq: &[Complex32], f: &mut Vec<f32>) {
        f.clear();
        self.buf.clear();
        self.buf.extend(iq.iter().map(|&x| {
            if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                Complex32::default()
            }
        }));
        let mut tmp = std::mem::take(&mut self.buf);
        self.fir.process_in_place(&mut tmp);
        self.inst.clear();
        for &z in &tmp {
            let p = z.norm_sqr();
            self.inst.push(if p.is_finite() { p } else { 0.0 });
            self.pwr += ((if p.is_finite() { p } else { 0.0 }) - self.pwr) * self.pwr_k;
            if !self.pwr.is_finite() {
                self.pwr = 0.0;
            }
            let d = z * self.prev.conj();
            self.prev = if z.re.is_finite() && z.im.is_finite() {
                z
            } else {
                Complex32::default()
            };
            let v = d.im.atan2(d.re) * self.k;
            f.push(if v.is_finite() { v } else { 0.0 });
        }
        self.buf = tmp;
    }
    /// |x|^2 of filtered sample `i` of the last block.
    pub fn pwr_inst(&self, i: usize) -> f32 {
        self.inst.get(i).copied().unwrap_or(0.0)
    }
    pub fn reset(&mut self) {
        self.fir.reset();
        self.prev = Complex32::default();
        self.pwr = 0.0;
    }
}

/// Signal level in dBFS, smoothed per block.
#[derive(Clone, Debug)]
pub struct Level {
    pub db: f32,
}

impl Default for Level {
    fn default() -> Self {
        Level { db: -200.0 }
    }
}

impl Level {
    pub fn update(&mut self, iq: &[Complex32]) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0.0f64;
        let mut n = 0usize;
        for x in iq {
            let v = f64::from(x.norm_sqr());
            if v.is_finite() {
                p += v;
                n += 1;
            }
        }
        if n == 0 {
            return;
        }
        let db = (10.0 * (p / n as f64 + 1e-20).log10()) as f32;
        self.db = if self.db <= -199.0 {
            db
        } else {
            self.db + 0.3 * (db - self.db)
        };
        if !self.db.is_finite() {
            self.db = -200.0;
        }
    }
}

/// Appends mono 48 kHz audio to the block's output.
pub fn push_audio(out: &mut RxOutput, audio: &[f32]) {
    if audio.is_empty() {
        return;
    }
    match &mut out.audio {
        Some(a) if a.rate == 48_000 && a.channels == 1 => a.samples.extend_from_slice(audio),
        _ => {
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: audio.to_vec(),
            })
        }
    }
}

/// Speech at 8 kHz to 48 kHz audio.
pub struct Up8k {
    rs: AudioResampler,
    buf: Vec<f32>,
}

impl Default for Up8k {
    fn default() -> Self {
        Up8k {
            rs: AudioResampler::new(8_000.0, 48_000.0),
            buf: Vec::new(),
        }
    }
}

impl Up8k {
    /// Resamples `pcm` (8 kHz, [-1, 1]) and appends it to the output's audio.
    pub fn push(&mut self, pcm: &[f32], out: &mut RxOutput) {
        if pcm.is_empty() {
            return;
        }
        self.rs.process(pcm, &mut self.buf);
        for v in self.buf.iter_mut() {
            *v = if v.is_finite() {
                v.clamp(-1.0, 1.0)
            } else {
                0.0
            };
        }
        push_audio(out, &self.buf);
    }
    pub fn reset(&mut self) {
        self.rs.reset();
    }
}

/// Phase-continuous FM modulator for the generators: a queue of instantaneous frequencies (Hz at the output rate, NaN = carrier
/// off) turned into complex samples of amplitude `amp`.
pub struct FmMod {
    q: std::collections::VecDeque<f32>,
    ph: f64,
    fs: f64,
    pub amp: f32,
}

impl FmMod {
    pub fn new(fs: f64, amp: f32) -> FmMod {
        FmMod {
            q: std::collections::VecDeque::new(),
            ph: 0.0,
            fs,
            amp,
        }
    }
    pub fn len(&self) -> usize {
        self.q.len()
    }
    pub fn is_empty(&self) -> bool {
        self.q.is_empty()
    }
    pub fn push(&mut self, f: f32) {
        self.q.push_back(f);
    }
    pub fn silence(&mut self, n: usize) {
        self.q.extend(std::iter::repeat_n(f32::NAN, n));
    }
    /// Fills `out`; `refill` is called whenever the queue runs dry.
    pub fn generate(&mut self, out: &mut [Complex32], mut refill: impl FnMut(&mut FmMod)) {
        for o in out.iter_mut() {
            let mut guard = 0;
            while self.q.is_empty() && guard < 4 {
                refill(self);
                guard += 1;
            }
            let f = self.q.pop_front().unwrap_or(f32::NAN);
            if f.is_nan() {
                *o = Complex32::default();
                continue;
            }
            self.ph = (self.ph + 2.0 * PI * f64::from(f) / self.fs).rem_euclid(2.0 * PI);
            *o = Complex32::from_polar(self.amp, self.ph as f32);
        }
    }
}

/// Root-raised-cosine taps (`alpha`) at `sps` samples per symbol over `span` symbols, unit energy.
pub fn rrc_taps(sps: usize, span: usize, alpha: f64) -> Vec<f32> {
    let n = sps * span + 1;
    let c = n / 2;
    let mut h = vec![0.0f64; n];
    let a = alpha;
    for (i, hv) in h.iter_mut().enumerate() {
        let t = (i as f64 - c as f64) / sps as f64;
        *hv = if i == c {
            1.0 - a + 4.0 * a / PI
        } else if ((4.0 * a * t).abs() - 1.0).abs() < 1e-9 {
            a / 2f64.sqrt()
                * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                    + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos())
        } else {
            ((PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos())
                / (PI * t * (1.0 - (4.0 * a * t) * (4.0 * a * t)))
        };
    }
    let e: f64 = h.iter().map(|v| v * v).sum::<f64>().sqrt();
    h.iter().map(|v| (v / e) as f32).collect()
}

/// Printable ASCII of `p` (other bytes dropped).
pub fn printable(p: &[u8]) -> String {
    p.iter()
        .filter(|&&c| (32..127).contains(&c))
        .map(|&c| c as char)
        .collect()
}

/// Bits (one per byte) MSB first from bytes.
pub fn bytes_to_bits_msb(b: &[u8], nbits: usize, out: &mut [u8]) {
    for i in 0..nbits.min(out.len()).min(b.len() * 8) {
        out[i] = (b[i >> 3] >> (7 - (i & 7))) & 1;
    }
}

/// Bytes from bits (one per byte) MSB first.
pub fn bits_to_bytes_msb(bits: &[u8], out: &mut [u8]) {
    out.iter_mut().for_each(|v| *v = 0);
    for (i, &b) in bits.iter().enumerate() {
        if i / 8 < out.len() && b != 0 {
            out[i / 8] |= 0x80 >> (i % 8);
        }
    }
}

#[cfg(test)]
pub mod test_util {
    use super::*;
    use onair_core::{Decode, Generator, Receiver};

    #[allow(clippy::too_many_arguments)]
    /// Runs `secs` of a generator's signal (shifted by `cfo` Hz, with noise of `var`) through a receiver in blocks of `block`.
    pub fn run(
        g: &mut dyn Generator,
        rx: &mut dyn Receiver,
        fs: f64,
        secs: f64,
        cfo: f64,
        var: f32,
        block: usize,
        seed: u64,
    ) -> (Vec<Decode>, usize) {
        let mut rng = Rng::new(seed);
        let total = (secs * fs) as usize;
        let mut out = RxOutput::default();
        let mut decodes = Vec::new();
        let mut audio = 0usize;
        let mut buf = vec![Complex32::default(); 4096];
        let mut done = 0;
        let mut ph = 0.0f64;
        let w = 2.0 * PI * cfo / fs;
        while done < total {
            let n = 4096.min(total - done);
            g.generate(&mut buf[..n]);
            for v in buf[..n].iter_mut() {
                *v *= Complex32::from_polar(1.0, ph as f32);
                ph = (ph + w).rem_euclid(2.0 * PI);
            }
            add_noise(&mut rng, &mut buf[..n], var);
            for c in buf[..n].chunks(block.max(1)) {
                out.clear();
                rx.process(c, &mut out);
                decodes.append(&mut out.decodes);
                audio += out.audio.as_ref().map_or(0, |a| a.samples.len());
            }
            done += n;
        }
        (decodes, audio)
    }

    /// Resamples a generator's output by `ratio` (a clock-rate error: 1.0001 = 100 ppm fast) with linear interpolation.
    pub struct Stretch<'a> {
        pub g: &'a mut dyn Generator,
        pub ratio: f64,
        pos: f64,
        buf: Vec<Complex32>,
    }

    impl<'a> Stretch<'a> {
        pub fn new(g: &'a mut dyn Generator, ratio: f64) -> Self {
            Stretch {
                g,
                ratio,
                pos: 0.0,
                buf: Vec::new(),
            }
        }
    }

    impl Generator for Stretch<'_> {
        fn mode(&self) -> onair_core::ModeId {
            self.g.mode()
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            for o in out.iter_mut() {
                while self.buf.len() < self.pos as usize + 2 {
                    let mut b = vec![Complex32::default(); 1024];
                    self.g.generate(&mut b);
                    self.buf.extend_from_slice(&b);
                }
                let k = self.pos as usize;
                let f = (self.pos - k as f64) as f32;
                *o = self.buf[k] * (1.0 - f) + self.buf[k + 1] * f;
                self.pos += self.ratio;
                if self.pos > 8192.0 {
                    let drop = self.pos as usize - 4;
                    self.buf.drain(..drop);
                    self.pos -= drop as f64;
                }
            }
        }
    }
}
