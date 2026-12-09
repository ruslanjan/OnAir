// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Stage 2: the modulation family from envelope statistics, power-law
//! spectral lines (x^n), the instantaneous-frequency histogram, a
//! cyclic-prefix autocorrelation (OFDM) and the spectral flatness. Each
//! family gets a score; the scores become confidences.

use super::channel::Burst;
use crate::util::{Cf, c64, fft, next_pow2, psd};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Mod {
    #[default]
    Unknown,
    Ook,
    Ask,
    Fsk,
    Msk,
    Gmsk,
    Psk,
    Qam,
    Ofdm,
}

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

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ModFeatures {
    /// std / mean of |x| over the active samples.
    pub env_cv: f64,
    /// E|x|^4 / (E|x|^2)^2 (1 constant envelope, 2 complex Gaussian).
    pub env_kurt: f64,
    /// Fraction of active samples below 30 % of the strong level.
    pub low_frac: f64,
    /// Low level / high level of a two-level amplitude fit.
    pub ask2_ratio: f64,
    /// Power-law line strength for x^n, n = 1, 2, 4, 8 (index n).
    pub line: [f64; 9],
    /// Where the x^n line sits, Hz.
    pub line_hz: [f64; 9],
    /// Levels in the instantaneous-frequency histogram (2/4/8), 0 none.
    pub freq_clusters: usize,
    pub freq_levels: [f64; 8],
    /// Between- over within-cluster spread of the instantaneous frequency.
    pub freq_sep: f64,
    pub freq_sep_k: [f64; 9],
    /// Best normalised autocorrelation at an OFDM cyclic-prefix lag.
    pub cp_corr: f64,
    pub cp_lag: usize,
    /// Spectral flatness inside the band (1 = flat).
    pub flatness: f64,
    pub bw_hz: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ModGuess {
    pub modulation: Mod,
    pub order: usize,
    pub confidence: f64,
    pub why: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ModResult {
    pub f: ModFeatures,
    /// Best first; the confidences add up to at most 1.
    pub ranked: Vec<ModGuess>,
    /// FSK: peak deviation (half the outer tone spacing).
    pub deviation_hz: f64,
    /// FSK: spacing of adjacent tones.
    pub tone_spacing_hz: f64,
    /// FSK / MSK: tone spacing / symbol rate (set when the rate is known).
    pub mod_index: f64,
    /// Wide flat spectrum with no envelope structure: maybe DSSS.
    pub spread_hint: bool,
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
fn line_score(x: &[Cf], sg: &[Burst], n: usize, fs: f64) -> (f64, f64) {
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
    let pk = super::channel::argmax(&acc);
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

/// A power-law line stronger than this is real (noise peaks reach about
/// ln(N) ~ 11).
pub(crate) const K_LINE: f64 = 22.0;
/// x^8: the line is weaker, the bar lower.
pub(crate) const K_LINE8: f64 = 14.0;

/// Carrier offset from the x^m line, Hz.
pub fn power_law_offset(x: &[Cf], fs: f64, m: usize, segs: Option<&[Burst]>) -> f64 {
    let m = m.max(1);
    line_score(x, &segs_of(x, segs), m, fs).1 / m as f64
}

pub fn mod_features(x: &[Cf], fs: f64, bw_hz: f64, segs: Option<&[Burst]>) -> ModFeatures {
    let mut f = ModFeatures {
        bw_hz,
        ..Default::default()
    };
    if x.len() < 64 {
        return f;
    }
    let sg = segs_of(x, segs);
    let tot: usize = sg.iter().map(|b| b.len()).sum();
    let stride = (tot / 200_000).max(1);
    // envelope
    let mut amp = Vec::new();
    for b in &sg {
        amp.extend((b.start..b.end).step_by(stride).map(|i| x[i].norm()));
    }
    let na = amp.len() as f64;
    let (mut m1, mut m2, mut m4) = (0.0f64, 0.0f64, 0.0f64);
    for &a in &amp {
        let a = a as f64;
        m1 += a;
        m2 += a * a;
        m4 += a * a * a * a;
    }
    m1 /= na;
    m2 /= na;
    m4 /= na;
    f.env_cv = if m1 > 0.0 {
        (m2 - m1 * m1).max(0.0).sqrt() / m1
    } else {
        0.0
    };
    f.env_kurt = if m2 > 0.0 { m4 / (m2 * m2) } else { 0.0 };
    let lv = kmeans1d(&amp, 2, 25);
    f.ask2_ratio = if lv[1] > 0.0 {
        (lv[0] / lv[1]) as f64
    } else {
        0.0
    };
    let low = amp.iter().filter(|a| **a < 0.3 * lv[1]).count();
    f.low_frac = low as f64 / na;
    for n in [1usize, 2, 4, 8] {
        let (s, hz) = line_score(x, &sg, n, fs);
        f.line[n] = s;
        f.line_hz[n] = hz;
    }
    // instantaneous frequency, smoothed a little, where the amplitude is real
    let l = ((0.75 * fs / bw_hz.max(1.0)).round() as usize).max(1);
    let mut fr: Vec<f32> = Vec::new();
    let gate = 0.4 * lv[1];
    for b in &sg {
        let seg = &x[b.start..b.end];
        let fi = inst_freq(seg, fs);
        let sm = crate::util::moving_average(&fi, l);
        let mut i = l;
        while i < sm.len() {
            if seg[i].norm() > gate && seg[i - l / 2].norm() > gate {
                fr.push(sm[i]);
            }
            i += stride;
        }
    }
    if fr.len() > 200 {
        let mean = fr.iter().map(|v| *v as f64).sum::<f64>() / fr.len() as f64;
        let mut prev_sep = 0.0;
        for k in [2usize, 4, 8] {
            let c = kmeans1d(&fr, k, 25);
            let mut cnt = vec![0usize; k];
            let mut w = 0.0f64;
            for &v in &fr {
                let mut j = 0;
                let mut bd = (v - c[0]).abs();
                for (i, ci) in c.iter().enumerate().skip(1) {
                    if (v - ci).abs() < bd {
                        bd = (v - ci).abs();
                        j = i;
                    }
                }
                cnt[j] += 1;
                w += (bd as f64) * (bd as f64);
            }
            let bsum: f64 = (0..k)
                .map(|i| cnt[i] as f64 * (c[i] as f64 - mean).powi(2))
                .sum();
            let sep = if w > 0.0 { bsum / w } else { 0.0 };
            f.freq_sep_k[k] = sep;
            let mn = cnt.iter().copied().min().unwrap_or(0);
            let dm = (1..k).map(|i| (c[i] - c[i - 1]) as f64).sum::<f64>() / (k - 1) as f64;
            let dv = (1..k)
                .map(|i| ((c[i] - c[i - 1]) as f64 - dm).powi(2))
                .sum::<f64>();
            let unif = if dm > 0.0 {
                (dv / (k - 1) as f64).sqrt() / dm
            } else {
                1.0
            };
            let need = match k {
                2 => 5.0,
                4 => 9.0,
                _ => 16.0,
            };
            // more levels only when each is well populated, evenly spaced and
            // the split pays off
            let better = k == 2 || (unif < 0.3 && sep > 2.2 * prev_sep);
            if sep >= need && mn as f64 >= 0.5 / k as f64 * fr.len() as f64 && better {
                f.freq_clusters = k;
                f.freq_sep = sep;
                for i in 0..k {
                    f.freq_levels[i] = c[i] as f64;
                }
            } else if k > 2 && f.freq_clusters == k / 2 {
                break;
            }
            prev_sep = sep;
        }
    }
    // OFDM cyclic prefix: autocorrelation of the longest segment
    {
        let mut lb = sg[0];
        for b in &sg {
            if b.len() > lb.len() {
                lb = *b;
            }
        }
        let n = lb.len().min(65536);
        let nn = next_pow2(2 * n);
        let mut b = vec![Complex64::new(0.0, 0.0); nn];
        for i in 0..n {
            b[i] = c64(x[lb.start + i]);
        }
        fft(&mut b, false);
        for v in b.iter_mut() {
            *v = Complex64::new(v.norm_sqr(), 0.0);
        }
        fft(&mut b, true);
        let r0 = b[0].norm();
        let lmin = ((8.0 * fs / bw_hz.max(1.0)) as usize).max(16);
        let lmax = (n / 4).min(8192);
        for l in lmin..lmax {
            let c = if r0 > 0.0 {
                b[l].norm() / r0 * n as f64 / (n - l) as f64
            } else {
                0.0
            };
            if c > f.cp_corr {
                f.cp_corr = c;
                f.cp_lag = l;
            }
        }
    }
    // flatness inside the band
    {
        let mut act: Vec<Cf> = Vec::new();
        for b in &sg {
            act.extend_from_slice(&x[b.start..b.end]);
            if act.len() > 400_000 {
                break;
            }
        }
        let p = psd(&act, 1024);
        let bin = fs / 1024.0;
        let (mut lg, mut ar, mut c) = (0.0, 0.0, 0);
        for (i, pv) in p.iter().enumerate() {
            let hz = (i as f64 - 512.0) * bin;
            if hz.abs() > 0.4 * bw_hz {
                continue;
            }
            lg += pv.max(1e-30).ln();
            ar += pv;
            c += 1;
        }
        f.flatness = if c > 0 && ar > 0.0 {
            (lg / c as f64).exp() / (ar / c as f64)
        } else {
            0.0
        };
    }
    f
}

pub fn classify(x: &[Cf], fs: f64, bw_hz: f64, segs: Option<&[Burst]>) -> ModResult {
    let mut r = ModResult {
        f: mod_features(x, fs, bw_hz, segs),
        ..Default::default()
    };
    let f = r.f.clone();
    let mut g: Vec<ModGuess> = Vec::new();
    let mut add = |m: Mod, order: usize, s: f64, why: String| {
        if s > 0.0 {
            g.push(ModGuess {
                modulation: m,
                order,
                confidence: s,
                why,
            });
        }
    };
    let const_env = f.env_cv < 0.25;
    if f.low_frac > 0.12 && f.ask2_ratio < 0.3 {
        add(
            Mod::Ook,
            2,
            0.55 + 0.4 * (f.low_frac / 0.35).min(1.0),
            format!(
                "{:.0} % of the burst is near zero (two amplitude levels, low/high {:.2})",
                f.low_frac * 100.0,
                f.ask2_ratio
            ),
        );
    } else if f.ask2_ratio > 0.2
        && f.ask2_ratio < 0.75
        && f.env_cv > 0.2
        && f.line[1] > K_LINE
        && f.line_hz[1].abs() < 0.05 * bw_hz.max(1.0)
        && f.freq_clusters == 0
    {
        add(
            Mod::Ask,
            2,
            0.6,
            format!(
                "two amplitude levels ({:.2}) and a carrier line",
                f.ask2_ratio
            ),
        );
    }
    if f.freq_clusters >= 2 {
        let mut s = (0.45 + f.freq_sep / 60.0).clamp(0.45, 0.95);
        if !const_env {
            s *= 0.5;
        }
        if f.low_frac > 0.12 {
            s *= 0.3;
        }
        add(
            Mod::Fsk,
            f.freq_clusters,
            s,
            format!(
                "{} instantaneous-frequency levels, separation {:.1}, envelope variation {:.2}",
                f.freq_clusters, f.freq_sep, f.env_cv
            ),
        );
        // fewer levels stay candidates: Gaussian filtering (GMSK) splits two
        // tones into several levels
        for k in [4usize, 2] {
            if k < f.freq_clusters {
                add(
                    Mod::Fsk,
                    k,
                    s * if k == 2 { 0.6 } else { 0.7 },
                    format!(
                        "{k} instantaneous-frequency levels also fit (separation {:.1})",
                        f.freq_sep_k[k]
                    ),
                );
            }
        }
        let k = f.freq_clusters;
        r.deviation_hz = (f.freq_levels[k - 1] - f.freq_levels[0]) / 2.0;
        r.tone_spacing_hz = (f.freq_levels[k - 1] - f.freq_levels[0]) / (k - 1) as f64;
    }
    // phase-shift keying: the x^M line where x^(M/2) has none
    let ps = if (f.freq_clusters >= 2 && const_env) || f.low_frac > 0.12 {
        0.3
    } else {
        1.0
    };
    let psk_score = |m: usize| (0.5 + 0.45 * ((f.line[m] - K_LINE) / (6.0 * K_LINE)).min(1.0)) * ps;
    if f.line[2] > K_LINE {
        add(
            Mod::Psk,
            2,
            psk_score(2),
            format!("x^2 line {:.0} (carrier squared): two phases", f.line[2]),
        );
        // a two-phase preamble in front of QPSK / 8PSK data also squares to a line
        if f.line[4] > K_LINE {
            add(
                Mod::Psk,
                4,
                psk_score(2) * 0.45,
                "x^4 line too: four phases with a two-phase preamble?".into(),
            );
        }
        if f.line[8] > K_LINE8 {
            add(
                Mod::Psk,
                8,
                psk_score(2) * 0.3,
                "x^8 line too: eight phases with a two-phase preamble?".into(),
            );
        }
    } else if f.line[4] > K_LINE {
        let ringy = f.env_cv > 0.42;
        add(
            Mod::Psk,
            4,
            psk_score(4) * if ringy { 0.6 } else { 1.0 },
            format!(
                "x^4 line {:.0}, no x^2 line: four phases (or QAM)",
                f.line[4]
            ),
        );
        add(
            Mod::Qam,
            16,
            psk_score(4) * if ringy { 0.7 } else { 0.25 },
            "x^4 line with a strongly varying envelope: QAM-like".into(),
        );
    } else if f.line[8] > K_LINE8 {
        add(
            Mod::Psk,
            8,
            ps * (0.5 + 0.45 * ((f.line[8] - K_LINE8) / (6.0 * K_LINE8)).min(1.0)),
            format!("x^8 line {:.0}, none at x^4: eight phases", f.line[8]),
        );
    }
    if f.env_kurt > 1.75 && f.cp_corr > 0.1 && f.line[2] < K_LINE && f.line[4] < K_LINE {
        add(
            Mod::Ofdm,
            0,
            (0.5 + f.cp_corr * 2.0).min(0.95),
            format!(
                "Gaussian-like envelope (kurtosis {:.2}) with a cyclic-prefix echo {:.2} at lag {}",
                f.env_kurt, f.cp_corr, f.cp_lag
            ),
        );
    } else if f.env_kurt > 1.8
        && f.flatness > 0.8
        && f.line[2] < K_LINE
        && f.line[4] < K_LINE
        && f.freq_clusters == 0
    {
        add(
            Mod::Ofdm,
            0,
            0.3,
            "noise-like envelope and a flat spectrum, but no cyclic prefix seen".into(),
        );
        r.spread_hint = true;
    }
    let sum = 0.25 + g.iter().map(|m| m.confidence).sum::<f64>();
    for m in g.iter_mut() {
        m.confidence /= sum;
    }
    g.sort_by(|a, b| b.confidence.total_cmp(&a.confidence));
    r.ranked = g;
    r
}
