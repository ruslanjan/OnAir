// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Nfm => "NFM",
            Kind::Wfm => "WFM",
            Kind::Am => "AM",
        }
    }
    pub(super) fn dev_default(self) -> f64 {
        match self {
            Kind::Nfm => 300.0,
            Kind::Wfm => 500.0,
            Kind::Am => 2.0,
        }
    }
}

pub(super) fn pct(v: &[f64], p: f64) -> f64 {
    crate::util::pct(v, p / 100.0)
}

fn sinc_hamming(fc_norm: f64, l: usize) -> Vec<f64> {
    (0..l)
        .map(|j| {
            let t = j as f64 - (l - 1) as f64 / 2.0;
            let a = 2.0 * PI * fc_norm * t;
            let s = if a.abs() < 1e-9 { 1.0 } else { a.sin() / a };
            s * (0.54 - 0.46 * (2.0 * PI * j as f64 / (l - 1) as f64).cos())
        })
        .collect()
}

/// Zero-phase low pass; L/2 samples at each end are dropped.
pub(super) fn lowpass(x: &[f32], fs: f64, fc: f64) -> Vec<f32> {
    let l = ((6.6 * fs / fc) as usize | 1).clamp(5, 1201);
    if l * 2 > x.len() {
        return Vec::new();
    }
    let h = sinc_hamming(fc / fs, l);
    let sum: f64 = h.iter().sum();
    let h: Vec<f64> = h.iter().map(|v| v / sum).collect();
    (0..x.len() - l + 1)
        .map(|i| {
            h.iter()
                .zip(&x[i..i + l])
                .map(|(a, b)| a * *b as f64)
                .sum::<f64>() as f32
        })
        .collect()
}

/// x minus its moving average over w samples.
pub(super) fn highpass_box(x: &[f32], w: usize) -> Vec<f32> {
    if x.len() <= w + 2 || w < 2 {
        return x.to_vec();
    }
    let mut s: f64 = x[..w].iter().map(|v| *v as f64).sum();
    (0..x.len() - w)
        .map(|i| {
            let y = (x[i + w / 2] as f64 - s / w as f64) as f32;
            s += x[i + w] as f64 - x[i] as f64;
            y
        })
        .collect()
}

pub(super) fn rms(x: &[f32]) -> f64 {
    if x.is_empty() {
        return 0.0;
    }
    (x.iter().map(|v| (*v as f64).powi(2)).sum::<f64>() / x.len() as f64).sqrt()
}

/// Peak amplitude of a sine at f (Hann-windowed one-bin DFT).
pub(super) fn tone_amp(x: &[f32], fs: f64, f: f64) -> f64 {
    let n = x.len();
    if n < 16 {
        return 0.0;
    }
    let w0 = 2.0 * PI * f / fs;
    let (mut acc, mut ws) = (Cd::default(), 0.0);
    for (i, v) in x.iter().enumerate() {
        let w = 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos();
        acc += Cd::from_polar(*v as f64 * w, -w0 * i as f64);
        ws += w;
    }
    2.0 * acc.norm() / ws
}

/// Slope of the spectrum (dB per octave) between flo and fhi.
pub(super) fn tilt_of(x: &[f32], fs: f64, flo: f64, fhi: f64) -> Option<f64> {
    const N: usize = 1024;
    if x.len() < N {
        return None;
    }
    let mut p = vec![0.0; N / 2];
    let mut segs = 0;
    let mut s = 0;
    let mut buf = vec![Cd::default(); N];
    while s + N <= x.len() {
        for i in 0..N {
            let w = 0.5 - 0.5 * (2.0 * PI * i as f64 / N as f64).cos();
            buf[i] = Cd::new(x[s + i] as f64 * w, 0.0);
        }
        fft(&mut buf, false);
        for i in 0..N / 2 {
            p[i] += buf[i].norm_sqr();
        }
        segs += 1;
        s += N / 2;
    }
    let bh = fs / N as f64;
    let (mut sx, mut sy, mut sxx, mut sxy, mut n) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for (k, pk) in p.iter().enumerate().skip(1) {
        let f = k as f64 * bh;
        let pk = pk / segs as f64;
        if f < flo || f > fhi || pk <= 0.0 {
            continue;
        }
        let (xx, yy) = (f.log2(), 10.0 * pk.log10());
        sx += xx;
        sy += yy;
        sxx += xx * xx;
        sxy += xx * yy;
        n += 1.0;
    }
    let d = n * sxx - sx * sx;
    (n >= 6.0 && d > 1e-9).then(|| (n * sxy - sx * sy) / d)
}

/// Lag-1 (Kay) frequency of z[a..b], Hz, and the lag sum. `corr` removes
/// the own lag-1 term of the noise.
pub(super) fn kay(z: &[Cf], a: usize, b: usize, fs: f64, corr: f64) -> (f64, Cd) {
    let mut r = Cd::new(-corr * b.saturating_sub(a + 1) as f64, 0.0);
    for i in a..b.saturating_sub(1).max(a) {
        let p = z[i + 1] * z[i].conj();
        r += Cd::new(p.re as f64, p.im as f64);
    }
    (r.arg() * fs / (2.0 * PI), r)
}

impl Channel {
    /// `chan_bw_hz` 0: the usual width of the kind.
    pub fn new(in_rate: f64, offset_hz: f64, kind: Kind, chan_bw_hz: f64) -> Channel {
        let in_rate = if in_rate > 0.0 && in_rate.is_finite() {
            in_rate
        } else {
            1.0
        };
        let mut target = match kind {
            Kind::Wfm => 300e3,
            Kind::Nfm => 50e3,
            Kind::Am => 24e3,
        };
        if chan_bw_hz > 0.0 {
            target = f64::max(target, 2.4 * chan_bw_hz);
        }
        let dec = ((in_rate / target).floor() as usize).max(1);
        let out_rate = in_rate / dec as f64;
        let def_bw = match kind {
            Kind::Wfm => 200e3,
            Kind::Nfm => 25e3,
            Kind::Am => 10e3,
        };
        let bw = if chan_bw_hz > 0.0 { chan_bw_hz } else { def_bw };
        let fc = (0.45 * out_rate).min(bw * 0.6).min(0.45 * in_rate);
        let tw = (0.1 * out_rate).max(out_rate - 2.0 * fc);
        let l = ((3.3 * in_rate / tw).ceil() as usize | 1).clamp(9, 4001);
        let theta = 2.0 * PI * offset_hz / in_rate;
        let g = sinc_hamming(fc / in_rate, l);
        let den: f64 = g.iter().map(|v| v * v).sum();
        let num: f64 = (0..l.saturating_sub(dec)).map(|j| g[j] * g[j + dec]).sum();
        let sum: f64 = g.iter().sum();
        let mut taps = vec![Cf::new(0.0, 0.0); l];
        for j in 0..l {
            let ph = (theta * j as f64) % (2.0 * PI);
            let v = g[j] / sum;
            taps[l - 1 - j] = Cf::new((v * ph.cos()) as f32, (v * ph.sin()) as f32);
        }
        Channel {
            out_rate,
            theta,
            noise_lag1: if den > 0.0 { num / den } else { 0.0 },
            dec,
            taps,
            hist: vec![Cf::new(0.0, 0.0); l - 1],
            ph: 0.0,
            skip: 0,
        }
    }
    pub fn out_rate(&self) -> f64 {
        self.out_rate
    }
    pub fn decimation(&self) -> usize {
        self.dec
    }
    /// Lag-1 correlation of white noise after the filter.
    pub fn noise_lag1(&self) -> f64 {
        self.noise_lag1
    }
    /// Appends the new channel samples to `out`.
    pub fn push(&mut self, x: &[Cf], out: &mut Vec<Cf>) {
        let l = self.taps.len();
        let mut buf = std::mem::take(&mut self.hist);
        buf.extend(x.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() {
                *v
            } else {
                Cf::new(0.0, 0.0)
            }
        }));
        let n = x.len();
        let mut i = self.skip;
        while i < n {
            let mut acc = Cf::new(0.0, 0.0);
            for (t, b) in self.taps.iter().zip(&buf[i..i + l]) {
                acc += t * b;
            }
            let rot = Cf::new(self.ph.cos() as f32, -self.ph.sin() as f32);
            out.push(acc * rot);
            self.ph = (self.ph + self.theta * self.dec as f64) % (2.0 * PI);
            i += self.dec;
        }
        self.skip = i - n;
        self.hist = buf[buf.len() + 1 - l..].to_vec();
    }
}
