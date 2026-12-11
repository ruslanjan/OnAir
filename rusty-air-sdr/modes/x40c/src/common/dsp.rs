// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signal processing helpers: the FFT, the decimator, windows, ranks and frequency text.

use super::*;

/// Power in dB, floored at -140 dB.
pub fn to_db(p: f32) -> f32 {
    10.0 * p.max(1e-14).log10()
}

/// In-place radix-2 FFT of a power-of-two length (forward, unnormalised).
pub fn fftx(a: &mut [C32]) {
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
        let ang = -2.0 * PI / len as f64;
        let wl = C32::new(ang.cos() as f32, ang.sin() as f32);
        let mut i = 0;
        while i < n {
            let mut w = C32::new(1.0, 0.0);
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

/// Windowed-sinc (Blackman) low-pass with decimation by an integer factor, complex in and out.
#[derive(Clone, Default)]
pub struct Decimator {
    pub(super) h: Vec<f32>,
    pub(super) hist: Vec<C32>,
    pub(super) d: usize,
    pub(super) pos: usize,
    pub(super) phase: usize,
    pub(super) fs: f64,
}

impl Decimator {
    /// `cutoff`: the pass edge in Hz; the output rate is fs / d. False when fs / d < 2 * cutoff.
    pub fn configure(&mut self, fs: f64, d: usize, cutoff: f64) -> bool {
        self.d = d.max(1);
        self.fs = fs;
        if !(fs > 0.0) || fs / (self.d as f64) < 2.0 * cutoff * 0.999 {
            return false;
        }
        let half = fs / self.d as f64 * 0.5;
        let taps = ((4.0 * fs / (half - cutoff + 1.0).max(50.0)) as usize).max(31) | 1;
        let n = taps.min(2047) | 1;
        let fc = (cutoff + (half - cutoff) * 0.5) / fs;
        let mut h = vec![0f32; n];
        let mut s = 0.0f64;
        for (i, hv) in h.iter_mut().enumerate() {
            let m = i as f64 - (n - 1) as f64 / 2.0;
            let sinc = if m == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * m).sin() / (PI * m)
            };
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (n - 1) as f64).cos()
                + 0.08 * (4.0 * PI * i as f64 / (n - 1) as f64).cos();
            *hv = (sinc * w) as f32;
            s += *hv as f64;
        }
        for v in h.iter_mut() {
            *v /= s as f32;
        }
        // reversed so that the newest sample meets h[n-1] as in the C++ ring walk
        self.h = h;
        self.hist = vec![C32::new(0.0, 0.0); 2 * n];
        self.pos = 0;
        self.phase = 0;
        true
    }
    pub fn reset(&mut self) {
        self.hist.iter_mut().for_each(|v| *v = C32::new(0.0, 0.0));
        self.pos = 0;
        self.phase = 0;
    }
    pub fn out_rate(&self) -> f64 {
        self.fs / self.d.max(1) as f64
    }
    #[inline]
    pub fn push(&mut self, x: C32) -> Option<C32> {
        let l = self.h.len();
        if l == 0 {
            return None;
        }
        self.hist[self.pos] = x;
        self.hist[self.pos + l] = x;
        self.pos += 1;
        if self.pos == l {
            self.pos = 0;
        }
        self.phase += 1;
        if self.phase < self.d {
            return None;
        }
        self.phase = 0;
        let b = &self.hist[self.pos..self.pos + l];
        let (mut re, mut im) = (0f32, 0f32);
        for (v, h) in b.iter().zip(self.h.iter()) {
            re += v.re * h;
            im += v.im * h;
        }
        Some(C32::new(re, im))
    }
}

/// Hann window (periodic) of n points.
pub fn hann(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
        .collect()
}

/// 4-term Blackman-Harris window (periodic) of n points.
pub fn blackman_harris(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| {
            let a = 2.0 * PI * i as f64 / n as f64;
            (0.35875 - 0.48829 * a.cos() + 0.14128 * (2.0 * a).cos() - 0.01168 * (3.0 * a).cos())
                as f32
        })
        .collect()
}

/// The element at rank `k` (0-based, clamped) of the values; reorders the slice. 0 for an empty slice.
pub fn rank_f64(v: &mut [f64], k: usize) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let k = k.min(v.len() - 1);
    *v.select_nth_unstable_by(k, |a, b| a.total_cmp(b)).1
}

/// The element at rank `k` (0-based, clamped) of the values; reorders the slice. 0 for an empty slice.
pub fn rank_f32(v: &mut [f32], k: usize) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let k = k.min(v.len() - 1);
    *v.select_nth_unstable_by(k, |a, b| a.total_cmp(b)).1
}

/// The upper median (element n / 2) of a copy of the values.
pub fn median_f64(v: &[f64]) -> f64 {
    let mut c = v.to_vec();
    let k = c.len() / 2;
    rank_f64(&mut c, k)
}

/// The upper median (element n / 2) of a copy of the values.
pub fn median_f32(v: &[f32]) -> f32 {
    let mut c = v.to_vec();
    let k = c.len() / 2;
    rank_f32(&mut c, k)
}

/// The fractional offset (-0.5 .. 0.5) of a peak from the log-parabola through three powers.
pub fn parabola(pa: f64, pb: f64, pc: f64) -> f64 {
    let (la, lb, lc) = ((pa + 1e-30).ln(), (pb + 1e-30).ln(), (pc + 1e-30).ln());
    let den = la - 2.0 * lb + lc;
    if den < -1e-12 {
        (0.5 * (la - lc) / den).clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

/// Wrap a phase into (-pi, pi].
pub fn wrap_pi(mut d: f64) -> f64 {
    if !d.is_finite() {
        return 0.0;
    }
    d %= 2.0 * PI;
    if d > PI {
        d -= 2.0 * PI;
    } else if d <= -PI {
        d += 2.0 * PI;
    }
    d
}

/// A frequency as an offset from the centre: absolute in MHz when the tuned frequency is known, else in kHz.
pub fn freq_str(centre: f64, hz: f64, mhz_decimals: usize, khz_decimals: usize) -> String {
    if centre > 0.0 {
        format!("{:.*} MHz", mhz_decimals, (centre + hz) / 1e6)
    } else {
        format!("{:+.*} kHz", khz_decimals, hz / 1000.0)
    }
}

/// FM discriminator: the instantaneous frequency in Hz from the phase step between two samples.
#[inline]
pub fn fm_hz(a: C32, prev: C32, rate: f64) -> f64 {
    let d = a * prev.conj();
    (d.im as f64).atan2(d.re as f64) * rate / (2.0 * PI)
}
