// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: a deterministic noise source, CRCs, the channel front end
//! (windowed-sinc low-pass and linear interpolation to the demodulator rate), hex text.

use onair_core::Complex32;
use std::f64::consts::PI;

/// SplitMix64 with Box-Muller: deterministic white noise for the generators and the tests.
#[derive(Clone, Debug)]
pub struct Rng {
    s: u64,
    spare: Option<f64>,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng {
            s: seed ^ 0x9E37_79B9_7F4A_7C15,
            spare: None,
        }
    }
    pub fn next_u64(&mut self) -> u64 {
        self.s = self.s.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.s;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    pub fn next_u32(&mut self) -> u32 {
        (self.next_u64() >> 32) as u32
    }
    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        self.spare = Some(r * (2.0 * PI * u2).sin());
        r * (2.0 * PI * u2).cos()
    }
    /// Complex noise of standard deviation `sigma` per component.
    pub fn noise(&mut self, sigma: f64) -> Complex32 {
        Complex32::new((self.gauss() * sigma) as f32, (self.gauss() * sigma) as f32)
    }
}

/// Noise sigma per component for a signal of power `sig_power` at `snr_db` in `noise_bw` Hz, sampled at `rate`.
pub fn noise_sigma(sig_power: f64, snr_db: f64, noise_bw: f64, rate: f64) -> f64 {
    if snr_db >= 99.0 || !snr_db.is_finite() {
        return 0.0;
    }
    let nb = sig_power / 10f64.powf(snr_db / 10.0);
    (nb * rate / noise_bw / 2.0).sqrt()
}

/// CRC-16/KERMIT (x^16 + x^12 + x^5 + 1, reflected, init 0): the IEEE 802.15.4 FCS. "123456789" gives 0x2189.
pub fn crc16_kermit(d: &[u8]) -> u16 {
    let mut c: u16 = 0;
    for &b in d {
        c ^= b as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    c
}

/// CRC-32 (IEEE, reflected, init and final xor 0xFFFFFFFF).
pub fn crc32(d: &[u8]) -> u32 {
    let mut c: u32 = 0xFFFF_FFFF;
    for &b in d {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

/// "0A:1B:..." with a separator, or plain when `sep` is empty.
pub fn hex(d: &[u8], sep: &str) -> String {
    let mut s = String::with_capacity(d.len() * (2 + sep.len()));
    for (i, b) in d.iter().enumerate() {
        if i > 0 {
            s.push_str(sep);
        }
        s.push_str(&format!("{b:02X}"));
    }
    s
}

/// Printable ASCII of the bytes, others as '.'.
pub fn ascii(d: &[u8]) -> String {
    d.iter()
        .map(|&b| {
            if (32..127).contains(&b) {
                b as char
            } else {
                '.'
            }
        })
        .collect()
}

/// A windowed-sinc low-pass (Hamming), unity gain at DC; `fc` in cycles per sample.
pub fn lowpass(n: usize, fc: f64) -> Vec<f32> {
    let n = n.max(3) | 1;
    let mut t = vec![0f32; n];
    let mut sum = 0.0;
    for (i, v) in t.iter_mut().enumerate() {
        let m = i as f64 - (n - 1) as f64 / 2.0;
        let s = if m == 0.0 {
            2.0 * fc
        } else {
            (2.0 * PI * fc * m).sin() / (PI * m)
        };
        let w = 0.54 - 0.46 * (2.0 * PI * i as f64 / (n - 1) as f64).cos();
        *v = (s * w) as f32;
        sum += s * w;
    }
    if sum.abs() > 1e-12 {
        for v in t.iter_mut() {
            *v = (*v as f64 / sum) as f32;
        }
    }
    t
}

/// The front end of the C++ receivers: a low-pass FIR at the input rate (only computed where an output sample needs it) and
/// linear interpolation to the demodulator rate. Streaming, so any block split gives the same output.
#[derive(Clone, Debug)]
pub struct Front {
    taps: Vec<f32>,
    hr: Vec<f32>,
    hi: Vec<f32>,
    hp: usize,
    l: usize,
    step: f64,
    out_k: i64,
    n_in: i64,
    y_f: Complex32,
}

impl Front {
    /// `rate` in, `out_rate` out, low-pass at `cutoff` Hz.
    pub fn new(rate: f64, out_rate: f64, cutoff: f64) -> Front {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            1.0
        };
        let out_rate = if out_rate.is_finite() && out_rate > 0.0 {
            out_rate
        } else {
            rate
        };
        let l = (((3.3 * rate / (cutoff * 1.23)).ceil() as usize).clamp(15, 4001)) | 1;
        let mut taps = lowpass(l, (cutoff / rate).min(0.5));
        taps.reverse();
        Front {
            taps,
            hr: vec![0.0; 2 * l],
            hi: vec![0.0; 2 * l],
            hp: 0,
            l,
            step: rate / out_rate,
            out_k: 0,
            n_in: 0,
            y_f: Complex32::new(0.0, 0.0),
        }
    }

    /// Input samples consumed so far.
    pub fn consumed(&self) -> i64 {
        self.n_in
    }

    /// One input sample; calls `out` for each output sample it completes.
    #[inline]
    pub fn push(&mut self, x: Complex32, mut out: impl FnMut(Complex32)) {
        let (re, im) = if x.re.is_finite() && x.im.is_finite() {
            (x.re, x.im)
        } else {
            (0.0, 0.0)
        };
        let hp = self.hp;
        self.hr[hp] = re;
        self.hr[hp + self.l] = re;
        self.hi[hp] = im;
        self.hi[hp + self.l] = im;
        self.hp = if hp + 1 == self.l { 0 } else { hp + 1 };
        let i = self.n_in;
        self.n_in += 1;
        let t = self.out_k as f64 * self.step;
        let f = t.floor() as i64;
        if i != f && i != f + 1 {
            return;
        }
        let (mut a, mut b) = (0f32, 0f32);
        let wr = &self.hr[self.hp..self.hp + self.l];
        let wi = &self.hi[self.hp..self.hp + self.l];
        for ((t, r), q) in self.taps.iter().zip(wr).zip(wi) {
            a += t * r;
            b += t * q;
        }
        let y = Complex32::new(a, b);
        loop {
            let t = self.out_k as f64 * self.step;
            let f = t.floor() as i64;
            let fr = (t - f as f64) as f32;
            if i == f {
                self.y_f = y;
                if fr < 1e-6 {
                    self.out_k += 1;
                    out(y);
                    continue;
                }
                break;
            }
            if i == f + 1 {
                self.out_k += 1;
                out(self.y_f * (1.0 - fr) + y * fr);
                continue;
            }
            break;
        }
    }
}

/// A complex oscillator for mixing (phase kept in f64 so a long run does not drift).
#[derive(Clone, Debug)]
pub struct Osc {
    ph: f64,
    w: f64,
}

impl Osc {
    pub fn new(freq: f64, rate: f64) -> Osc {
        let w = if rate > 0.0 && freq.is_finite() {
            2.0 * PI * freq / rate
        } else {
            0.0
        };
        Osc { ph: 0.0, w }
    }
    #[inline]
    pub fn step(&mut self) -> Complex32 {
        let c = Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32);
        self.ph += self.w;
        if self.ph > PI {
            self.ph -= 2.0 * PI;
        } else if self.ph < -PI {
            self.ph += 2.0 * PI;
        }
        c
    }
}

/// Little-endian readers that never panic (0 past the end).
pub fn le16(d: &[u8], i: usize) -> u16 {
    if i + 2 <= d.len() {
        u16::from_le_bytes([d[i], d[i + 1]])
    } else {
        0
    }
}
pub fn le32(d: &[u8], i: usize) -> u32 {
    if i + 4 <= d.len() {
        u32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]])
    } else {
        0
    }
}
pub fn le64(d: &[u8], i: usize) -> u64 {
    if i + 8 <= d.len() {
        let mut b = [0u8; 8];
        b.copy_from_slice(&d[i..i + 8]);
        u64::from_le_bytes(b)
    } else {
        0
    }
}

/// The error function (Abramowitz and Stegun 7.1.26, error under 1.5e-7).
pub fn erf(x: f64) -> f64 {
    let s = if x < 0.0 { -1.0 } else { 1.0 };
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let y = 1.0
        - (((((1.061_405_429 * t - 1.453_152_027) * t) + 1.421_413_741) * t - 0.284_496_736) * t
            + 0.254_829_592)
            * t
            * (-x * x).exp();
    s * y
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn crcs() {
        assert_eq!(crc16_kermit(b"123456789"), 0x2189);
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }
    #[test]
    fn front_split_same() {
        let x: Vec<Complex32> = (0..5000)
            .map(|i| Complex32::new((i as f32 * 0.01).sin(), (i as f32 * 0.03).cos()))
            .collect();
        let run = |bs: usize| {
            let mut f = Front::new(4e6, 8e6, 1.3e6);
            let mut v = Vec::new();
            for c in x.chunks(bs) {
                for &s in c {
                    f.push(s, |y| v.push(y));
                }
            }
            v
        };
        assert_eq!(run(1), run(4096));
        assert!((run(37).len() as i64 - 10000).abs() <= 2);
    }
}
