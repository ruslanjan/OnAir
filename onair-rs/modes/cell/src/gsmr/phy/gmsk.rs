// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The GMSK modulator and the channelizer.

use super::*;

pub(super) const QPER: usize = 256;
pub(super) const QHALF: usize = 4;

pub(super) static QTAB: LazyLock<Vec<f64>> = LazyLock::new(|| {
    let sigma = 2f64.ln().sqrt() / (2.0 * PI * 0.3);
    let n = 2 * QHALF * QPER + 1;
    let phi = |x: f64| 0.5 * erfc(-x / 2f64.sqrt());
    let mut q = vec![0f64; n];
    let (mut acc, mut prev) = (0.0, 0.0);
    for (i, v) in q.iter_mut().enumerate() {
        let tt = i as f64 / QPER as f64 - QHALF as f64;
        let g = phi((tt + 0.5) / sigma) - phi((tt - 0.5) / sigma);
        if i > 0 {
            acc += 0.5 * (g + prev) / QPER as f64;
        }
        prev = g;
        *v = acc;
    }
    q.iter_mut().for_each(|v| *v /= acc);
    q
});

/// Complementary error function (Numerical Recipes erfcc, relative error < 1.2e-7).
pub(super) fn erfc(x: f64) -> f64 {
    let z = x.abs();
    let t = 1.0 / (1.0 + 0.5 * z);
    let r = t
        * (-z * z - 1.265_512_23
            + t * (1.000_023_68
                + t * (0.374_091_96
                    + t * (0.096_784_18
                        + t * (-0.186_288_06
                            + t * (0.278_868_07
                                + t * (-1.135_203_98
                                    + t * (1.488_515_87
                                        + t * (-0.822_152_23 + t * 0.170_872_77)))))))))
            .exp();
    if x >= 0.0 { r } else { 2.0 - r }
}

pub(super) fn q_pulse(t: f64) -> f64 {
    if t <= -(QHALF as f64) {
        return 0.0;
    }
    if t >= QHALF as f64 {
        return 1.0;
    }
    let tab = &*QTAB;
    let p = (t + QHALF as f64) * QPER as f64;
    let i = (p as usize).min(tab.len() - 2);
    let f = p - i as f64;
    tab[i] + f * (tab[i + 1] - tab[i])
}

/// GMSK, BT = 0.3, differential encoding of 45.004. Output at `sps` samples per symbol over nb + 4 symbols: the first
/// sample is 2 symbols before the burst's first symbol. Amplitude 1 with raised-cosine ramps outside the burst.
pub fn gmsk_burst(bits: &[u8], sps: usize) -> Vec<Complex32> {
    let nb = bits.len();
    let mut alpha = vec![0f64; nb];
    let mut prev = 0u8;
    for i in 0..nb {
        alpha[i] = 1.0 - 2.0 * (bits[i] ^ prev) as f64;
        prev = bits[i];
    }
    let mut cum = vec![0f64; nb + 1];
    for i in 0..nb {
        cum[i + 1] = cum[i] + alpha[i];
    }
    let total = (nb + 4) * sps;
    let ramp = 2.0 * sps as f64;
    (0..total)
        .map(|n| {
            let t = (n as f64 - 2.0 * sps as f64) / sps as f64;
            let lo = ((t - 4.5).floor() as i64).max(0) as usize;
            let hi = ((t + 3.5).ceil() as i64).min(nb as i64 - 1);
            let mut ph = cum[lo.min(nb)];
            if hi >= 0 {
                for i in lo..=hi as usize {
                    ph += alpha[i] * q_pulse(t - (i as f64 + 0.5));
                }
            }
            ph *= PI / 2.0;
            let nn = n as f64 - 2.0 * sps as f64;
            let end = nb as f64 * sps as f64;
            let mut w = 1.0;
            if nn < 0.0 {
                w = 0.5 * (1.0 - (PI * (nn + ramp) / ramp).cos());
            } else if nn >= end {
                w = 0.5 * (1.0 + (PI * (nn - end) / ramp).cos());
            }
            if nn < -ramp || nn >= end + ramp {
                w = 0.0;
            }
            Complex32::new((w * ph.cos()) as f32, (w * ph.sin()) as f32)
        })
        .collect()
}

// ---------------------------------------------------------------- reception

/// Down-converts and decimates x[start, start + count) to one 200 kHz channel at STREAM_RATE, mixed down by shift_hz.
pub fn channelize(
    x: &[Complex32],
    fs: f64,
    shift_hz: f64,
    start: usize,
    count: usize,
) -> Vec<Complex32> {
    let n = x.len();
    if start >= n || fs <= 0.0 {
        return Vec::new();
    }
    let count = count.min(n - start);
    let d1 = ((fs / 1.2e6).floor() as usize).max(1);
    let fs1 = fs / d1 as f64;
    let s1: Vec<Complex32> = if d1 == 1 {
        let mut v = x[start..start + count].to_vec();
        mix_down(&mut v, shift_hz, fs, start as f64);
        v
    } else {
        let m = 16 * d1 + 1;
        let fc = 0.5 * 0.55 / d1 as f64;
        let mut h: Vec<f32> = (0..m)
            .map(|i| {
                let t = i as f64 - (m - 1) as f64 / 2.0;
                let a = 2.0 * fc * t;
                let s = if a.abs() < 1e-9 {
                    1.0
                } else {
                    (PI * a).sin() / (PI * a)
                };
                let u = 2.0 * i as f64 / (m - 1) as f64 - 1.0;
                (s * (0.42 + 0.5 * (PI * u).cos() + 0.08 * (2.0 * PI * u).cos())) as f32
            })
            .collect();
        let sum: f32 = h.iter().sum();
        h.iter_mut().for_each(|v| *v /= sum);
        let n_out = count / d1;
        let mut s1 = vec![Complex32::new(0.0, 0.0); n_out];
        const CHUNK: usize = 1 << 16;
        let mut o0 = 0;
        while o0 < n_out {
            let no = CHUNK.min(n_out - o0);
            let i0 = start + o0 * d1;
            let len = (no * d1 + m).min(n - i0);
            let mut mix = x[i0..i0 + len].to_vec();
            mix_down(&mut mix, shift_hz, fs, i0 as f64);
            for k in 0..no {
                let p = &mix[k * d1..];
                let mm = m.min(len - k * d1);
                let mut acc = Complex32::new(0.0, 0.0);
                for i in 0..mm {
                    acc += p[i] * h[i];
                }
                s1[o0 + k] = acc;
            }
            o0 += no;
        }
        s1
    };
    let n_out2 = (s1.len() as f64 * STREAM_RATE / fs1).floor() as i64 - 8;
    if s1.len() < 64 || n_out2 <= 0 {
        return Vec::new();
    }
    let rs = Resampler::new((0.5 * 270e3 / fs1).min(0.5), 0);
    let mut out = vec![Complex32::new(0.0, 0.0); n_out2 as usize];
    rs.run(&s1, 0.0, fs1 / STREAM_RATE, &mut out);
    out
}
