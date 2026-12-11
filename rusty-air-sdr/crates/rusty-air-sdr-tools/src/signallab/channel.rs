// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Stage 1: bursts, bandwidth, carrier offset, SNR, duty cycle.

use crate::util::{Cf, next_pow2, pct, psd};
use serde::{Deserialize, Serialize};

/// A sample range with signal, `[start, end)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct Burst {
    pub start: usize,
    pub end: usize,
}

impl Burst {
    pub fn len(&self) -> usize {
        self.end.saturating_sub(self.start)
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ChannelInfo {
    /// Width at -3 dB from the smoothed peak.
    pub bw3db_hz: f64,
    /// Occupied bandwidth that holds 99 % of the power.
    pub bw99_hz: f64,
    /// Centre of the 99 % band from the centre of the samples.
    pub offset_hz: f64,
    /// In-band power over the noise floor.
    pub snr_db: f64,
    /// Linear noise power per bin.
    pub noise_floor: f64,
    pub bursts: Vec<Burst>,
    /// Fraction of time on.
    pub duty_cycle: f64,
    /// Median start-to-start spacing when the bursts repeat, else 0.
    pub burst_period_sec: f64,
    pub mean_burst_sec: f64,
    /// One burst that covers nearly everything.
    pub continuous: bool,
}

#[derive(Debug, Clone)]
pub struct ChannelOptions {
    /// A pause shorter than this does not split a burst.
    pub min_gap_sec: f64,
    pub min_burst_sec: f64,
    pub nfft: usize,
}

impl Default for ChannelOptions {
    fn default() -> Self {
        ChannelOptions {
            min_gap_sec: 0.004,
            min_burst_sec: 0.0004,
            nfft: 4096,
        }
    }
}

/// The bursts (sample ranges with signal) and the noise power.
pub fn find_bursts(x: &[Cf], fs: f64, min_gap_sec: f64, min_burst_sec: f64) -> (Vec<Burst>, f64) {
    let mut out = Vec::new();
    let n = x.len();
    if n < 16 {
        return (out, 0.0);
    }
    let w = ((fs * min_burst_sec / 4.0) as usize).max(8);
    let mut p = vec![0.0f64; n];
    let mut acc = 0.0f64;
    for i in 0..n {
        acc += x[i].norm_sqr() as f64;
        if i >= w {
            acc -= x[i - w].norm_sqr() as f64;
        }
        p[i] = acc.max(0.0) / (i + 1).min(w) as f64;
    }
    // the smoothed power lags by w/2: centre it
    let pc: Vec<f64> = (0..n).map(|i| p[(i + w / 2).min(n - 1)]).collect();
    let step = (n / 20000).max(1);
    let sub: Vec<f64> = pc.iter().step_by(step).copied().collect();
    let noise = pct(&sub, 0.10).max(1e-30);
    let sig = pct(&sub, 0.995);
    if sig < noise * 6.0 {
        out.push(Burst { start: 0, end: n });
        return (out, noise);
    }
    let hi = (noise * sig).sqrt();
    let lo = noise.powf(0.6) * sig.powf(0.4);
    let mut on = false;
    let mut st = 0;
    for (i, v) in pc.iter().enumerate() {
        if !on && *v > hi {
            on = true;
            st = i;
        } else if on && *v < lo {
            on = false;
            out.push(Burst { start: st, end: i });
        }
    }
    if on {
        out.push(Burst { start: st, end: n });
    }
    let min_gap = (min_gap_sec * fs) as usize;
    let min_len = (min_burst_sec * fs) as usize;
    let mut m: Vec<Burst> = Vec::new();
    for b in out {
        match m.last_mut() {
            Some(l) if b.start - l.end < min_gap => l.end = b.end,
            _ => m.push(b),
        }
    }
    // frames separated by long silences, with short symbol-level gaps inside
    // (OOK zeros): merge gaps well below the long ones
    if m.len() >= 4 {
        let g: Vec<f64> = m
            .windows(2)
            .map(|w| (w[1].start - w[0].end) as f64)
            .collect();
        let gl = pct(&g, 0.85);
        let mut mm: Vec<Burst> = Vec::new();
        for b in m {
            match mm.last_mut() {
                Some(l) if ((b.start - l.end) as f64) < gl / 4.0 => l.end = b.end,
                _ => mm.push(b),
            }
        }
        m = mm;
    }
    let keep = min_len.max(8);
    (m.into_iter().filter(|b| b.len() >= keep).collect(), noise)
}

pub fn measure_channel(x: &[Cf], fs: f64, o: &ChannelOptions) -> ChannelInfo {
    let mut ci = ChannelInfo::default();
    if x.len() < 64 || fs <= 0.0 || !fs.is_finite() {
        return ci;
    }
    ci.bursts = find_bursts(x, fs, o.min_gap_sec, o.min_burst_sec).0;
    let on: usize = ci.bursts.iter().map(|b| b.len()).sum();
    ci.duty_cycle = on as f64 / x.len() as f64;
    ci.continuous = ci.bursts.len() == 1 && ci.duty_cycle > 0.9;
    ci.mean_burst_sec = if ci.bursts.is_empty() {
        0.0
    } else {
        on as f64 / ci.bursts.len() as f64 / fs
    };
    if ci.bursts.len() >= 3 {
        let d: Vec<f64> = ci
            .bursts
            .windows(2)
            .map(|w| (w[1].start - w[0].start) as f64)
            .collect();
        let med = pct(&d, 0.5);
        let dev: Vec<f64> = d.iter().map(|v| (v - med).abs()).collect();
        if pct(&dev, 0.5) < 0.05 * med {
            ci.burst_period_sec = med / fs;
        }
    }
    // spectrum of the active samples only, so silence does not dilute it
    let mut act: Vec<Cf> = Vec::new();
    if ci.duty_cycle < 0.9 {
        for b in &ci.bursts {
            act.extend_from_slice(&x[b.start..b.end]);
        }
    }
    let src: &[Cf] = if act.is_empty() { x } else { &act };
    let half = next_pow2(src.len()) / 2;
    let nfft = o.nfft.min(if half < 64 { 64 } else { half });
    let pw = psd(src, nfft);
    let n = pw.len();
    let sm = ((n / 512) as i64).max(1);
    let s: Vec<f64> = (0..n as i64)
        .map(|i| {
            let mut a = 0.0;
            let mut c = 0;
            for k in -sm..=sm {
                let j = i + k;
                if j >= 0 && j < n as i64 {
                    a += pw[j as usize];
                    c += 1;
                }
            }
            a / c as f64
        })
        .collect();
    let floor = pct(&s, 0.15).max(1e-30);
    ci.noise_floor = floor;
    // the occupied region comes from a wider smoothing: a strong narrow line
    // must not decide it, and a wide weak signal stands clear of the noise
    // only when averaged over more bins
    let sm2 = (n / 128).max(2);
    let mut cs = vec![0.0f64; n + 1];
    for i in 0..n {
        cs[i + 1] = cs[i] + pw[i];
    }
    let s2: Vec<f64> = (0..n)
        .map(|i| {
            let a = i.saturating_sub(sm2);
            let e = (i + sm2 + 1).min(n);
            (cs[e] - cs[a]) / (e - a) as f64
        })
        .collect();
    let floor2 = pct(&s2, 0.15).max(1e-30);
    let (lo, hi) = pick_region(&pw, &s2, floor, floor2);
    // the floor beside the signal: a radio's floor is not flat (a full-band
    // capture of an RTL-SDR is 1 to 2 dB higher near the centre), and the
    // 99 % width of the power over a floor that is too low takes the
    // neighbouring noise in (a 10 kHz DMR carrier read 73 kHz)
    let floor = local_floor(&pw, lo, hi).max(floor);
    let pk = lo + argmax(&s[lo..=hi]);
    let tot: f64 = (lo..=hi).map(|i| (pw[i] - floor).max(0.0)).sum();
    let bin_hz = fs / n as f64;
    if tot <= 0.0 {
        return ci;
    }
    let (mut a, mut b) = (lo, hi);
    let mut c = 0.0;
    for i in lo..=hi {
        c += (pw[i] - floor).max(0.0);
        if c >= 0.005 * tot {
            a = i;
            break;
        }
    }
    c = 0.0;
    for i in (lo..=hi).rev() {
        c += (pw[i] - floor).max(0.0);
        if c >= 0.005 * tot {
            b = i;
            break;
        }
    }
    if b < a {
        std::mem::swap(&mut a, &mut b);
    }
    ci.bw99_hz = (b - a + 1) as f64 * bin_hz;
    ci.offset_hz = ((a + b) as f64 / 2.0 - n as f64 / 2.0) * bin_hz;
    let (mut a3, mut b3) = (pk, pk);
    for i in lo..=hi {
        if s[i] >= s[pk] / 2.0 {
            a3 = a3.min(i);
            b3 = b3.max(i);
        }
    }
    ci.bw3db_hz = (b3 - a3 + 1) as f64 * bin_hz;
    ci.snr_db = 10.0 * (tot / (floor * (b - a + 1) as f64)).max(1e-12).log10();
    ci
}

/// The occupied region `[lo, hi]` of the spectrum `pw` (smoothed: `s2`):
/// each run above 1.6 x the floor, joined across dips (between FSK tones),
/// and of those the one with the most power over the floor. A line (a spur,
/// the DC spike of the radio, a carrier beside the signal) counts a tenth:
/// the C++ took the highest smoothed peak, and a strong line beside a 3600 Bd
/// control channel became "the signal", 3 Hz wide (finding F32).
fn pick_region(pw: &[f64], s2: &[f64], floor: f64, floor2: f64) -> (usize, usize) {
    let n = s2.len();
    let thr = floor2 * 1.6;
    let dip = (n / 32).max(2);
    let mut best = (argmax(s2), argmax(s2));
    let mut best_p = -1.0;
    let mut i = 0;
    while i < n {
        if s2[i] <= thr {
            i += 1;
            continue;
        }
        let lo = i;
        let mut hi = i;
        let mut miss = 0;
        while i + 1 < n && miss <= dip {
            i += 1;
            if s2[i] > thr {
                hi = i;
                miss = 0;
            } else {
                miss += 1;
            }
        }
        i = hi + 1;
        let ex = |k: usize| (pw[k] - floor).max(0.0);
        let mut p: f64 = (lo..=hi).map(ex).sum();
        // a line: at most two bins at half its height (the window's main
        // lobe) that hold most of the power of the run (its leakage, or the
        // noise around a DC spike, can make the run wide)
        let k = lo + argmax(&pw[lo..=hi]);
        let w3 = (lo..=hi).filter(|&j| pw[j] >= 0.5 * pw[k]).count();
        let core: f64 = (k.saturating_sub(2)..=(k + 2).min(n - 1)).map(ex).sum();
        if w3 <= 2 && core >= 0.7 * p {
            p *= 0.1;
        }
        if p > best_p {
            best_p = p;
            best = (lo, hi);
        }
    }
    best
}

/// The median of the bins on both sides of `[lo, hi]` (as many as it is
/// wide on each side); 0 when there are too few.
fn local_floor(pw: &[f64], lo: usize, hi: usize) -> f64 {
    let w = hi - lo + 1;
    let side: Vec<f64> = pw[lo.saturating_sub(w)..lo]
        .iter()
        .chain(&pw[(hi + 1).min(pw.len())..(hi + 1 + w).min(pw.len())])
        .copied()
        .collect();
    if side.len() < 8 { 0.0 } else { pct(&side, 0.5) }
}

/// Index of the largest value (the first one); 0 when empty.
pub(crate) fn argmax(v: &[f64]) -> usize {
    let mut k = 0;
    for i in 1..v.len() {
        if v[i] > v[k] {
            k = i;
        }
    }
    k
}
