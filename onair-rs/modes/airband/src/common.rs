// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Helpers that the modes of this crate share: f64 biquads, windowed-sinc low-pass design, a complex FIR decimator, an FFT,
//! the Goertzel power, the International Morse table, a deterministic noise source and small numeric helpers.

use onair_core::Complex32;
use std::f64::consts::PI;

pub type C32 = Complex32;
pub type C64 = num_complex::Complex64;

pub const TWO_PI: f64 = 2.0 * PI;

/// Power in dB, floored at -200 dB.
pub fn db(p: f64) -> f64 {
    10.0 * p.max(1e-20).log10()
}

/// Angle in degrees wrapped to 0 ..< 360.
pub fn wrap360(d: f64) -> f64 {
    if !d.is_finite() {
        return 0.0;
    }
    let v = d.rem_euclid(360.0);
    if v >= 360.0 { 0.0 } else { v }
}

/// Smallest difference of two angles in degrees (-180 ..= 180).
pub fn ang_diff(a: f64, b: f64) -> f64 {
    let d = wrap360(a - b);
    if d > 180.0 { d - 360.0 } else { d }
}

/// A sample with NaN / infinity replaced by 0 and the parts clamped to +-lim.
#[inline]
pub fn clean(x: C32, lim: f32) -> C32 {
    let ok = x.re.is_finite() && x.im.is_finite();
    if !ok {
        return C32::new(0.0, 0.0);
    }
    C32::new(x.re.clamp(-lim, lim), x.im.clamp(-lim, lim))
}

/// RBJ biquad in f64 (transposed direct form II).
#[derive(Clone, Debug)]
pub struct Bq {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl Default for Bq {
    fn default() -> Self {
        Bq {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        }
    }
}

impl Bq {
    fn make(kind: u8, f: f64, q: f64, fs: f64) -> Bq {
        let fs = if fs > 0.0 && fs.is_finite() { fs } else { 1.0 };
        let f = f.clamp(fs * 1e-7, fs * 0.499);
        let q = q.max(0.01);
        let w = TWO_PI * f / fs;
        let (c, al) = (w.cos(), w.sin() / (2.0 * q));
        let a0 = 1.0 + al;
        let (b0, b1, b2) = match kind {
            0 => ((1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0),
            1 => ((1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0),
            2 => (al, 0.0, -al),
            _ => (1.0, -2.0 * c, 1.0),
        };
        Bq {
            b0: b0 / a0,
            b1: b1 / a0,
            b2: b2 / a0,
            a1: -2.0 * c / a0,
            a2: (1.0 - al) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }
    pub fn lowpass(f: f64, q: f64, fs: f64) -> Bq {
        Bq::make(0, f, q, fs)
    }
    pub fn highpass(f: f64, q: f64, fs: f64) -> Bq {
        Bq::make(1, f, q, fs)
    }
    /// Band-pass with 0 dB peak gain.
    pub fn bandpass(f: f64, q: f64, fs: f64) -> Bq {
        Bq::make(2, f, q, fs)
    }
    pub fn notch(f: f64, q: f64, fs: f64) -> Bq {
        Bq::make(3, f, q, fs)
    }
    #[inline]
    pub fn run(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        if !y.is_finite() {
            self.reset();
            return 0.0;
        }
        y
    }
    pub fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
}

/// Windowed-sinc (Blackman) low-pass, cutoff in cycles per sample, odd length, unity DC gain.
pub fn lowpass(fc: f64, n: usize) -> Vec<f64> {
    let n = n.clamp(3, 8191) | 1;
    let m = (n / 2) as i64;
    let mut h = vec![0f64; n];
    let mut s = 0.0;
    for (i, hv) in h.iter_mut().enumerate() {
        let k = i as i64 - m;
        let sinc = if k == 0 {
            2.0 * fc
        } else {
            (TWO_PI * fc * k as f64).sin() / (PI * k as f64)
        };
        let w = 0.42 - 0.5 * (TWO_PI * i as f64 / (n - 1) as f64).cos()
            + 0.08 * (2.0 * TWO_PI * i as f64 / (n - 1) as f64).cos();
        *hv = sinc * w;
        s += *hv;
    }
    if s.abs() > 1e-30 {
        for v in h.iter_mut() {
            *v /= s;
        }
    }
    h
}

/// Complex FIR decimator in f64: push every input, the filter runs only for the outputs.
#[derive(Clone, Debug, Default)]
pub struct DecimFir {
    h: Vec<f64>,
    buf: Vec<C64>,
    pos: usize,
    dec: usize,
    cnt: usize,
}

impl DecimFir {
    pub fn new(taps: Vec<f64>, d: usize) -> DecimFir {
        let taps = if taps.is_empty() { vec![1.0] } else { taps };
        let l = taps.len();
        // reversed so that the oldest sample meets the last tap
        let mut h = taps;
        h.reverse();
        DecimFir {
            h,
            buf: vec![C64::new(0.0, 0.0); 2 * l],
            pos: 0,
            dec: d.max(1),
            cnt: 0,
        }
    }
    pub fn clear(&mut self) {
        self.buf.iter_mut().for_each(|v| *v = C64::new(0.0, 0.0));
        self.pos = 0;
        self.cnt = 0;
    }
    #[inline]
    pub fn push(&mut self, x: C64) -> Option<C64> {
        let l = self.h.len();
        self.buf[self.pos] = x;
        self.buf[self.pos + l] = x;
        self.pos += 1;
        if self.pos == l {
            self.pos = 0;
        }
        self.cnt += 1;
        if self.cnt < self.dec {
            return None;
        }
        self.cnt = 0;
        let w = &self.buf[self.pos..self.pos + l];
        let (mut re, mut im) = (0.0, 0.0);
        for (v, h) in w.iter().zip(self.h.iter()) {
            re += v.re * h;
            im += v.im * h;
        }
        Some(C64::new(re, im))
    }
}

/// Real FIR filter in f32 (no decimation), taps in natural order.
#[derive(Clone, Debug, Default)]
pub struct RealFir {
    h: Vec<f32>,
    buf: Vec<f32>,
    pos: usize,
}

impl RealFir {
    pub fn new(taps: &[f64]) -> RealFir {
        let mut h: Vec<f32> = taps.iter().map(|&v| v as f32).collect();
        if h.is_empty() {
            h.push(1.0);
        }
        h.reverse();
        let l = h.len();
        RealFir {
            h,
            buf: vec![0.0; 2 * l],
            pos: 0,
        }
    }
    #[inline]
    pub fn run(&mut self, x: f32) -> f32 {
        let l = self.h.len();
        self.buf[self.pos] = x;
        self.buf[self.pos + l] = x;
        self.pos += 1;
        if self.pos == l {
            self.pos = 0;
        }
        let w = &self.buf[self.pos..self.pos + l];
        let mut s = 0f32;
        for (v, h) in w.iter().zip(self.h.iter()) {
            s += v * h;
        }
        s
    }
    pub fn clear(&mut self) {
        self.buf.iter_mut().for_each(|v| *v = 0.0);
        self.pos = 0;
    }
}

/// In-place radix-2 FFT (forward, unnormalised); other lengths are left alone.
pub fn fft(a: &mut [C64]) {
    let n = a.len();
    if n < 2 || !n.is_power_of_two() {
        return;
    }
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            a.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = -TWO_PI / len as f64;
        let wl = C64::new(ang.cos(), ang.sin());
        let mut i = 0;
        while i < n {
            let mut w = C64::new(1.0, 0.0);
            for k in 0..len / 2 {
                let u = a[i + k];
                let v = a[i + k + len / 2] * w;
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
                w *= wl;
            }
            i += len;
        }
        len <<= 1;
    }
}

/// Goertzel power |X(f)|^2 of `x`.
pub fn goertzel(x: &[f32], f: f64, fs: f64) -> f64 {
    let coeff = 2.0 * (TWO_PI * f / fs).cos();
    let (mut s1, mut s2) = (0f64, 0f64);
    for &v in x {
        let s0 = v as f64 + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    (s1 * s1 + s2 * s2 - coeff * s1 * s2).max(0.0)
}

/// Median of a copy of `v` (0 for empty).
pub fn median(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut s = v.to_vec();
    let k = s.len() / 2;
    s.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    s[k]
}

const MORSE_L: [&str; 26] = [
    ".-", "-...", "-.-.", "-..", ".", "..-.", "--.", "....", "..", ".---", "-.-", ".-..", "--",
    "-.", "---", ".--.", "--.-", ".-.", "...", "-", "..-", "...-", ".--", "-..-", "-.--", "--..",
];
const MORSE_D: [&str; 10] = [
    "-----", ".----", "..---", "...--", "....-", ".....", "-....", "--...", "---..", "----.",
];

/// International Morse of a letter or digit ('.' and '-'), None for anything else.
pub fn morse(c: char) -> Option<&'static str> {
    let c = c.to_ascii_uppercase();
    if c.is_ascii_uppercase() {
        Some(MORSE_L[(c as u8 - b'A') as usize])
    } else if c.is_ascii_digit() {
        Some(MORSE_D[(c as u8 - b'0') as usize])
    } else {
        None
    }
}

/// The letter of a Morse pattern, '?' when there is none.
pub fn morse_letter(code: &str) -> char {
    for (i, m) in MORSE_L.iter().enumerate() {
        if *m == code {
            return (b'A' + i as u8) as char;
        }
    }
    for (i, m) in MORSE_D.iter().enumerate() {
        if *m == code {
            return (b'0' + i as u8) as char;
        }
    }
    '?'
}

/// A Morse key schedule in seconds, (on, off) pairs of one word from its start; `len` gets the word's length with the
/// trailing letter gap. Unit = 1.2 / wpm seconds.
pub fn morse_schedule(word: &str, wpm: f64) -> (Vec<(f64, f64)>, f64) {
    let u = 1.2 / wpm.max(1.0);
    let mut v = Vec::new();
    let mut t = 0.0;
    for ch in word.chars() {
        let Some(m) = morse(ch) else {
            t += 4.0 * u;
            continue;
        };
        for e in m.chars() {
            let d = if e == '-' { 3.0 * u } else { u };
            v.push((t, t + d));
            t += d + u;
        }
        t += 2.0 * u;
    }
    (v, t)
}

/// Deterministic normal noise (xorshift64* and Box-Muller).
#[derive(Clone, Debug)]
pub struct Noise {
    s: u64,
    spare: Option<f64>,
}

impl Noise {
    pub fn new(seed: u64) -> Noise {
        Noise {
            s: 0x9E37_79B9_7F4A_7C15 ^ seed.wrapping_mul(0xD1B5_4A32_D192_ED03) | 1,
            spare: None,
        }
    }
    /// Uniform in (0, 1).
    pub fn uniform(&mut self) -> f64 {
        self.s ^= self.s >> 12;
        self.s ^= self.s << 25;
        self.s ^= self.s >> 27;
        let v = self.s.wrapping_mul(2_685_821_657_736_338_717) >> 11;
        (v as f64 + 0.5) * (1.0 / 9_007_199_254_740_992.0)
    }
    pub fn gauss(&mut self) -> f64 {
        if let Some(s) = self.spare.take() {
            return s;
        }
        let r = (-2.0 * self.uniform().ln()).sqrt();
        let a = TWO_PI * self.uniform();
        self.spare = Some(r * a.sin());
        r * a.cos()
    }
    /// Complex noise with `sigma` per component.
    pub fn cgauss(&mut self, sigma: f64) -> C64 {
        C64::new(sigma * self.gauss(), sigma * self.gauss())
    }
}

/// Linear interpolation of a mono stream from `in_rate` to 48 kHz (streaming; `tanh` soft clip optional).
#[derive(Clone, Debug, Default)]
pub struct ToAudio {
    ph: f64,
    prev: f32,
}

impl ToAudio {
    pub fn reset(&mut self) {
        self.ph = 0.0;
        self.prev = 0.0;
    }
    pub fn push(&mut self, x: &[f32], in_rate: f64, soft: bool, out: &mut Vec<f32>) {
        if in_rate.is_nan() || in_rate <= 0.0 {
            return;
        }
        let step = in_rate / 48_000.0;
        for &v in x {
            let v = if v.is_finite() { v } else { 0.0 };
            while self.ph < 1.0 {
                let s = self.prev + (v - self.prev) * self.ph as f32;
                out.push(if soft { s.tanh() } else { s.clamp(-1.0, 1.0) });
                self.ph += step;
            }
            self.ph -= 1.0;
            self.prev = v;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn morse_round_trip() {
        for c in "ABCXYZ0129".chars() {
            assert_eq!(morse_letter(morse(c).unwrap()), c);
        }
        assert_eq!(morse_letter("......."), '?');
        let (s, len) = morse_schedule("E", 12.0);
        assert_eq!(s.len(), 1);
        assert!((len - 0.4).abs() < 1e-9);
    }

    #[test]
    fn angles() {
        assert!((wrap360(-10.0) - 350.0).abs() < 1e-9);
        assert!((ang_diff(5.0, 355.0) - 10.0).abs() < 1e-9);
        assert_eq!(wrap360(f64::NAN), 0.0);
    }

    #[test]
    fn decim_passes_dc() {
        let mut d = DecimFir::new(lowpass(0.1, 31), 2);
        let mut last = C64::new(0.0, 0.0);
        for _ in 0..200 {
            if let Some(y) = d.push(C64::new(1.0, 0.5)) {
                last = y;
            }
        }
        assert!((last.re - 1.0).abs() < 1e-6 && (last.im - 0.5).abs() < 1e-6);
    }
}
