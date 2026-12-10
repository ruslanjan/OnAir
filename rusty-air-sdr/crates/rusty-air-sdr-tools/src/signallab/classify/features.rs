// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Mod {
    pub const ALL: [Mod; 8] = [
        Mod::Ook,
        Mod::Ask,
        Mod::Fsk,
        Mod::Msk,
        Mod::Gmsk,
        Mod::Psk,
        Mod::Qam,
        Mod::Ofdm,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Mod::Ook => "OOK",
            Mod::Ask => "ASK",
            Mod::Fsk => "FSK",
            Mod::Msk => "MSK",
            Mod::Gmsk => "GMSK",
            Mod::Psk => "PSK",
            Mod::Qam => "QAM",
            Mod::Ofdm => "OFDM",
            Mod::Unknown => "unknown",
        }
    }
    pub fn from_name(s: &str) -> Mod {
        Mod::ALL
            .iter()
            .copied()
            .find(|m| m.name() == s)
            .unwrap_or(Mod::Unknown)
    }
    /// The frequency-keyed families (the symbol signal is the frequency).
    pub fn is_fsk(self) -> bool {
        matches!(self, Mod::Fsk | Mod::Msk | Mod::Gmsk)
    }
}

impl ModResult {
    pub fn best(&self) -> ModGuess {
        self.ranked.first().cloned().unwrap_or_default()
    }
}

/// k-means on 1-D values: `k` level centres, ascending.
pub fn kmeans1d(v: &[f32], k: usize, iters: usize) -> Vec<f32> {
    let mut c = vec![0f32; k.max(1)];
    if v.is_empty() || k < 1 {
        return c;
    }
    let mut s: Vec<f32> = v
        .iter()
        .map(|x| if x.is_finite() { *x } else { 0.0 })
        .collect();
    s.sort_by(|a, b| a.total_cmp(b));
    for (i, ci) in c.iter_mut().enumerate() {
        let j = (((i as f64 + 0.5) / k as f64) * s.len() as f64) as usize;
        *ci = s[j.min(s.len() - 1)];
    }
    let mut sum = vec![0f64; k];
    let mut cnt = vec![0usize; k];
    for _ in 0..iters {
        sum.iter_mut().for_each(|v| *v = 0.0);
        cnt.iter_mut().for_each(|v| *v = 0);
        let mut j = 0;
        for &x in &s {
            while j + 1 < k && x > 0.5 * (c[j] + c[j + 1]) {
                j += 1;
            }
            sum[j] += x as f64;
            cnt[j] += 1;
        }
        let mut moved = false;
        for i in 0..k {
            if cnt[i] > 0 {
                let nc = (sum[i] / cnt[i] as f64) as f32;
                moved |= nc != c[i];
                c[i] = nc;
            }
        }
        c.sort_by(|a, b| a.total_cmp(b));
        if !moved {
            break;
        }
    }
    c
}

/// Instantaneous frequency (Hz) of each sample, from x[n] conj(x[n-1]).
pub fn inst_freq(x: &[Cf], fs: f64) -> Vec<f32> {
    let mut f = vec![0f32; x.len()];
    let k = fs / (2.0 * PI);
    for i in 1..x.len() {
        f[i] = ((x[i] * x[i - 1].conj()).arg() as f64 * k) as f32;
    }
    if f.len() > 1 {
        f[0] = f[1];
    }
    f
}

/// The segments to look at, with their edges trimmed (ramps, and the burst
/// detector's smoothing); all of `x` when none.
pub(crate) fn segs_of(x: &[Cf], segs: Option<&[Burst]>) -> Vec<Burst> {
    let mut s = Vec::new();
    if let Some(sg) = segs {
        for b in sg {
            let m = b.len() / 50;
            if b.end > b.start + 2 * m + 16 && b.end <= x.len() {
                s.push(Burst {
                    start: b.start + m,
                    end: b.end - m,
                });
            }
        }
    }
    if s.is_empty() {
        s.push(Burst {
            start: 0,
            end: x.len(),
        });
    }
    s
}

/// Accumulated |FFT(x^n)|^2 over the segments: the line strength
/// (peak - mean) / std and where it is, Hz.
pub(super) fn line_score(x: &[Cf], sg: &[Burst], n: usize, fs: f64) -> (f64, f64) {
    let mx = sg.iter().map(|b| b.len()).max().unwrap_or(0);
    let nn = next_pow2(mx).clamp(1024, 65536);
    let mut acc = vec![0f64; nn];
    let mut buf = vec![Complex64::new(0.0, 0.0); nn];
    let mut used = 0usize;
    for b in sg {
        let mut s = b.start;
        while s < b.end && used < (1 << 21) {
            let e = b.end.min(s + nn);
            if e - s < 64 {
                break;
            }
            buf.iter_mut().for_each(|v| *v = Complex64::new(0.0, 0.0));
            for i in s..e {
                let z = c64(x[i]);
                let mut p = Complex64::new(1.0, 0.0);
                for _ in 0..n {
                    p *= z;
                }
                // high powers: keep the phase, weight by |z|^2
                if n > 2 {
                    let a = z.norm();
                    p = if a > 0.0 {
                        p / a.powi(n as i32 - 2)
                    } else {
                        Complex64::new(0.0, 0.0)
                    };
                }
                buf[i - s] = p;
            }
            fft(&mut buf, false);
            for i in 0..nn {
                acc[i] += buf[i].norm_sqr();
            }
            used += e - s;
            s += nn;
        }
    }
    let mean = acc.iter().sum::<f64>() / nn as f64;
    let var = acc.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / nn as f64;
    let sd = var.sqrt();
    let pk = super::super::channel::argmax(&acc);
    let mut d = 0.0;
    if pk > 0 && pk + 1 < nn {
        let (a, b, c) = (acc[pk - 1], acc[pk], acc[pk + 1]);
        let den = a - 2.0 * b + c;
        if den != 0.0 {
            d = (0.5 * (a - c) / den).clamp(-0.5, 0.5);
        }
    }
    let mut bin = pk as f64 + d;
    if bin >= nn as f64 / 2.0 {
        bin -= nn as f64;
    }
    let hz = bin * fs / nn as f64;
    (if sd > 0.0 { (acc[pk] - mean) / sd } else { 0.0 }, hz)
}

/// Carrier offset from the x^m line, Hz.
pub fn power_law_offset(x: &[Cf], fs: f64, m: usize, segs: Option<&[Burst]>) -> f64 {
    let m = m.max(1);
    line_score(x, &segs_of(x, segs), m, fs).1 / m as f64
}
