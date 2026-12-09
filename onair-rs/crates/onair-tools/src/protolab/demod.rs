// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Protocol Lab: the channeliser, the burst finder, the demodulators, the
//! baud-rate estimate and the bit slicer with a clock that follows the
//! transitions.

use crate::util::{Cf, c64};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Demod {
    #[default]
    Auto,
    Ook,
    Fsk2,
    Fsk4,
    Psk2,
    Psk4,
    Fm,
    Am,
}

impl Demod {
    pub const ALL: [Demod; 8] = [
        Demod::Auto,
        Demod::Ook,
        Demod::Fsk2,
        Demod::Fsk4,
        Demod::Psk2,
        Demod::Psk4,
        Demod::Fm,
        Demod::Am,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Demod::Auto => "Auto",
            Demod::Ook => "OOK/ASK",
            Demod::Fsk2 => "2FSK/GFSK",
            Demod::Fsk4 => "4FSK",
            Demod::Psk2 => "BPSK",
            Demod::Psk4 => "QPSK",
            Demod::Fm => "FM",
            Demod::Am => "AM",
        }
    }
}

/// One signal out of a wide capture: mix `offset_hz` to zero, low-pass to
/// about `bandwidth_hz` and decimate (three moving averages). The new rate
/// is at least 4 times the bandwidth (and at least 40 kHz) when the capture
/// allows it.
pub fn channelise(iq: &[Cf], fs: f64, offset_hz: f64, bandwidth_hz: f64) -> (Vec<Cf>, f64) {
    if iq.is_empty() || !(fs > 0.0) {
        return (Vec::new(), fs);
    }
    let target = (4.0 * bandwidth_hz.max(1.0)).max(40_000.0);
    let d = ((fs / target).floor() as usize).max(1);
    let mut x = crate::util::mix(iq, fs, -offset_hz);
    if d > 1 {
        for _ in 0..3 {
            let mut acc = Complex64::new(0.0, 0.0);
            let mut y = Vec::with_capacity(x.len());
            for i in 0..x.len() {
                acc += c64(x[i]);
                if i >= d {
                    acc -= c64(x[i - d]);
                }
                y.push(Cf::new(
                    (acc.re / d as f64) as f32,
                    (acc.im / d as f64) as f32,
                ));
            }
            x = y;
        }
        x = x.iter().skip(d).step_by(d).copied().collect();
    }
    (x, fs / d as f64)
}

/// A sample range `[start, end)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct Burst {
    pub start: usize,
    pub end: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BurstParams {
    /// A pause shorter than this does not split a packet.
    pub min_gap_sec: f64,
    /// Shorter bursts are noise.
    pub min_len_sec: f64,
    /// Between the noise floor (0) and the strong level (1).
    pub threshold: f64,
}

impl Default for BurstParams {
    fn default() -> Self {
        BurstParams {
            min_gap_sec: 0.004,
            min_len_sec: 0.0005,
            threshold: 0.30,
        }
    }
}

pub(crate) fn pctf(v: &[f32], p: f64) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let mut v: Vec<f32> = v
        .iter()
        .map(|x| if x.is_finite() { *x } else { 0.0 })
        .collect();
    let k = ((p * (v.len() - 1) as f64) as usize).min(v.len() - 1);
    v.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    v[k]
}

pub fn find_bursts(iq: &[Cf], fs: f64, p: &BurstParams) -> Vec<Burst> {
    let mut out = Vec::new();
    let n = iq.len();
    if n < 16 || !(fs > 0.0) {
        return out;
    }
    let w = ((fs * 0.0001) as usize).max(1);
    let mut env = vec![0f32; n];
    let mut acc = 0.0f64;
    for i in 0..n {
        acc += iq[i].norm() as f64;
        if i >= w {
            acc -= iq[i - w].norm() as f64;
        }
        env[i] = (acc / (i + 1).min(w) as f64) as f32;
    }
    let step = (n / 200_000).max(1);
    let sub: Vec<f32> = env.iter().step_by(step).copied().collect();
    let noise = pctf(&sub, 0.30);
    let high = pctf(&sub, 0.995);
    if !(high > noise * 1.6) {
        return out; // nothing stands out of the noise
    }
    let thr = noise + p.threshold as f32 * (high - noise);
    let gap = (p.min_gap_sec * fs) as usize;
    let min_len = (p.min_len_sec * fs) as usize;
    let (mut inb, mut st, mut last) = (false, 0usize, 0usize);
    for (i, e) in env.iter().enumerate() {
        if *e >= thr {
            if !inb {
                inb = true;
                st = i;
            }
            last = i;
        } else if inb && i - last > gap {
            inb = false;
            if last + 1 - st >= min_len {
                out.push(Burst {
                    start: if st > w { st - w / 2 } else { st },
                    end: n.min(last + 1 - w / 2),
                });
            }
        }
    }
    if inb && last + 1 - st >= min_len {
        out.push(Burst {
            start: st,
            end: last + 1,
        });
    }
    out
}

/// A demodulated burst: one channel (two for QPSK).
#[derive(Debug, Clone, Default)]
pub struct Soft {
    pub a: Vec<f32>,
    pub b: Vec<f32>,
}

impl Soft {
    pub fn two_channels(&self) -> bool {
        !self.b.is_empty()
    }
}

fn midrange(v: &[f32]) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    0.5 * (pctf(v, 0.05) + pctf(v, 0.95))
}

fn rot(x: Cf, ph: f64) -> Cf {
    let r = Complex64::from_polar(1.0, ph);
    let z = c64(x) * r;
    Cf::new(z.re as f32, z.im as f32)
}

pub fn demodulate(x: &[Cf], d: Demod, fs: f64) -> Soft {
    let mut s = Soft::default();
    let n = x.len();
    if n < 4 {
        return s;
    }
    match d {
        Demod::Ook | Demod::Am | Demod::Auto => {
            s.a = x.iter().map(|v| v.norm()).collect();
            if d == Demod::Am {
                let m = s.a.iter().map(|v| *v as f64).sum::<f64>() / n as f64;
                for v in s.a.iter_mut() {
                    *v -= m as f32;
                }
            }
        }
        Demod::Fm | Demod::Fsk2 | Demod::Fsk4 => {
            // the mean frequency out, then a low-pass sized from the deviation
            let mut y = x.to_vec();
            if d != Demod::Fm {
                let mut acc = Complex64::new(0.0, 0.0);
                for i in 1..n {
                    acc += c64(x[i]) * c64(x[i - 1]).conj();
                }
                let w0 = acc.arg();
                for (i, v) in y.iter_mut().enumerate() {
                    *v = rot(x[i], -w0 * i as f64);
                }
                let z: Vec<f32> = (4..n)
                    .map(|i| ((y[i] * y[i - 4].conj()).arg() as f64 * fs / (2.0 * PI * 4.0)) as f32)
                    .collect();
                let dev = (0.5 * (pctf(&z, 0.95) - pctf(&z, 0.05)) as f64).max(300.0);
                let m = ((0.443 * fs / (3.0 * dev)).round() as i64).clamp(1, 64) as usize;
                if m > 1 {
                    let h = m / 2;
                    let mut sum = Complex64::new(0.0, 0.0);
                    for t in 0..m {
                        sum += c64(y[if t > h { (t - h).min(n - 1) } else { 0 }]);
                    }
                    let mut f = Vec::with_capacity(n);
                    for i in 0..n {
                        f.push(Cf::new(
                            (sum.re / m as f64) as f32,
                            (sum.im / m as f64) as f32,
                        ));
                        let add = i + m - h;
                        let sub = i.saturating_sub(h);
                        sum += c64(y[add.min(n - 1)]) - c64(y[sub]);
                    }
                    y = f;
                }
            }
            let mut f = vec![0f32; n];
            for i in 1..n {
                f[i] = ((y[i] * y[i - 1].conj()).arg() as f64 * fs / (2.0 * PI)) as f32;
            }
            f[0] = f[1];
            let mid = midrange(&f);
            for v in f.iter_mut() {
                *v -= mid;
            }
            s.a = (0..n)
                .map(|i| {
                    let p0 = f[i.saturating_sub(1)];
                    let p2 = f[(i + 1).min(n - 1)];
                    0.25 * p0 + 0.5 * f[i] + 0.25 * p2
                })
                .collect();
        }
        Demod::Psk2 | Demod::Psk4 => {
            let m = if d == Demod::Psk2 { 2 } else { 4 };
            let powm = |z: Complex64| {
                let mut p = Complex64::new(1.0, 0.0);
                for _ in 0..m {
                    p *= z;
                }
                p
            };
            // the carrier from the m-th power: the modulation vanishes, the offset stays
            let mut acc = Complex64::new(0.0, 0.0);
            for i in 1..n {
                let a = powm(c64(x[i]));
                let b = powm(c64(x[i - 1]));
                let (na, nb) = (a.norm(), b.norm());
                if na > 0.0 && nb > 0.0 {
                    acc += (a / na) * (b / nb).conj();
                }
            }
            let w = acc.arg() / m as f64;
            let z: Vec<Cf> = (0..n).map(|i| rot(x[i], -w * i as f64)).collect();
            let mut sum = Complex64::new(0.0, 0.0);
            for v in &z {
                sum += powm(c64(*v)) / (v.norm() as f64 + 1e-9);
            }
            let mut ph = sum.arg() / m as f64;
            if m == 4 {
                ph -= PI / 4.0; // the four points on the diagonals: I and Q are separate bits
            }
            let mut freq = 0.0;
            let alpha = 0.03;
            let beta = alpha * alpha / 4.0;
            s.a = vec![0.0; n];
            if m == 4 {
                s.b = vec![0.0; n];
            }
            for i in 0..n {
                let r = rot(z[i], -ph);
                let (re, im) = (r.re as f64, r.im as f64);
                s.a[i] = re as f32;
                if m == 4 {
                    s.b[i] = im as f32;
                }
                let mag2 = re * re + im * im + 1e-12;
                let sg = |v: f64| if v > 0.0 { 1.0 } else { -1.0 };
                let mut err = if m == 2 {
                    re * im / mag2
                } else {
                    (sg(re) * im - sg(im) * re) / mag2.sqrt()
                };
                if !err.is_finite() {
                    err = 0.0;
                }
                let err = err.clamp(-1.0, 1.0);
                freq += beta * err;
                ph += freq + alpha * err;
            }
        }
    }
    s
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct BaudEstimate {
    /// 0: not found.
    pub baud: f64,
    /// 0..1: how well the intervals are whole multiples of one symbol.
    pub quality: f64,
    /// A second opinion.
    pub from_autocorr: f64,
    /// Samples of smoothing that gave the cleanest intervals.
    pub smoothing: usize,
}

#[derive(Clone, Copy)]
struct Run {
    level: i32,
    len: f64,
}

/// The state of each sample: 2 levels at the mid-range, 4 at three
/// thresholds, two channels as a 2-bit state.
fn quantise(s: &Soft, levels: usize) -> Vec<i32> {
    let n = s.a.len();
    if s.two_channels() {
        return (0..n)
            .map(|i| (if s.a[i] > 0.0 { 2 } else { 0 }) | (if s.b[i] > 0.0 { 1 } else { 0 }))
            .collect();
    }
    let lo = pctf(&s.a, 0.05);
    let hi = pctf(&s.a, 0.95);
    if levels == 4 {
        let t0 = lo + (hi - lo) / 6.0;
        let t1 = lo + (hi - lo) / 2.0;
        let t2 = lo + (hi - lo) * 5.0 / 6.0;
        s.a.iter()
            .map(|v| {
                if *v > t2 {
                    3
                } else if *v > t1 {
                    2
                } else if *v > t0 {
                    1
                } else {
                    0
                }
            })
            .collect()
    } else {
        let mid = 0.5 * (lo + hi);
        s.a.iter().map(|v| (*v > mid) as i32).collect()
    }
}

/// A centred moving average with the edges repeated.
fn boxcar(x: &[f32], w: usize) -> Vec<f32> {
    if w <= 1 || x.is_empty() {
        return x.to_vec();
    }
    let n = x.len();
    let h = w / 2;
    let mut acc = 0.0f64;
    for i in 0..w {
        acc += x[i.saturating_sub(h).min(n - 1)] as f64;
    }
    let mut y = Vec::with_capacity(n);
    for i in 0..n {
        y.push((acc / w as f64) as f32);
        let add = (i + w - h).min(n - 1);
        let sub = i.saturating_sub(h);
        acc += x[add] as f64 - x[sub] as f64;
    }
    y
}

fn runs_of(q: &[i32]) -> Vec<Run> {
    let mut r: Vec<Run> = Vec::new();
    for &v in q {
        match r.last_mut() {
            Some(l) if l.level == v => l.len += 1.0,
            _ => r.push(Run { level: v, len: 1.0 }),
        }
    }
    r
}

fn smoothed(b: &Soft, w: usize) -> Soft {
    Soft {
        a: boxcar(&b.a, w),
        b: if b.two_channels() {
            boxcar(&b.b, w)
        } else {
            Vec::new()
        },
    }
}

fn estimate_with(bursts: &[&Soft], fs: f64, w: usize) -> BaudEstimate {
    let mut est = BaudEstimate::default();
    let mut runs: Vec<f64> = Vec::new();
    for b in bursts {
        if b.a.len() < 32 {
            continue;
        }
        let sm = smoothed(b, w);
        let q = quantise(&sm, if b.two_channels() { 4 } else { 2 });
        let r = runs_of(&q);
        for x in r.iter().take(r.len().saturating_sub(1)).skip(1) {
            if x.len >= 1.5 {
                runs.push(x.len);
            }
        }
    }
    if runs.len() < 6 {
        return est;
    }
    let mut sorted = runs.clone();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let p10 = sorted[sorted.len() / 10];
    let umax = (p10 * 1.35).max(3.0);
    let (mut best_u, mut best_s) = (0.0, -1.0);
    let mut scan: Vec<(f64, f64)> = Vec::new();
    let mut u = 2.0;
    while u <= umax {
        let s = runs.iter().map(|r| (2.0 * PI * r / u).cos()).sum::<f64>() / runs.len() as f64;
        scan.push((u, s));
        if s > best_s {
            best_s = s;
            best_u = u;
        }
        u *= 1.004;
    }
    // the largest unit that explains the runs nearly as well as the best
    let mut pick = best_u;
    for p in &scan {
        if p.1 >= 0.93 * best_s && p.0 > pick * 0.97 && p.1 > 0.6 {
            pick = pick.max(p.0);
        }
    }
    let (mut top, mut top_s) = (pick, -2.0);
    for p in &scan {
        if (p.0 - pick).abs() < pick * 0.04 && p.1 > top_s {
            top_s = p.1;
            top = p.0;
        }
    }
    // mean symbol length over the short runs (1 to 3 symbols)
    let (mut num, mut den) = (0.0, 0.0);
    for r in &runs {
        let k = (r / top).round().max(1.0);
        if k <= 3.0 {
            num += r;
            den += k;
        }
    }
    if den <= 0.0 {
        return est;
    }
    let u = num / den;
    est.baud = fs / u;
    let sc = runs.iter().map(|r| (2.0 * PI * r / u).cos()).sum::<f64>();
    est.quality = (sc / runs.len() as f64).clamp(0.0, 1.0);
    // autocorrelation of the transitions of the first long burst: a second opinion
    if let Some(b) = bursts.iter().find(|b| b.a.len() >= 256) {
        let sm = Soft {
            a: boxcar(&b.a, w),
            b: Vec::new(),
        };
        let q = quantise(&sm, 2);
        let n = q.len().min(20000);
        let t: Vec<f32> = (0..n)
            .map(|i| if i > 0 && q[i] != q[i - 1] { 1.0 } else { 0.0 })
            .collect();
        let max_l = (n / 2).min((umax * 12.0) as usize);
        let mut a = vec![0f64; max_l.max(1)];
        let mut mx = 0.0f64;
        for l in 2..max_l {
            let s: f64 = (0..n - l).map(|i| (t[i] * t[i + l]) as f64).sum();
            a[l] = s;
            mx = mx.max(s);
        }
        for l in 3..max_l.saturating_sub(1) {
            if a[l] >= 0.6 * mx && a[l] >= a[l - 1] && a[l] >= a[l + 1] && mx > 0.0 {
                est.from_autocorr = fs / l as f64;
                break;
            }
        }
    }
    est.smoothing = w;
    est
}

/// The frequency or envelope of a noisy burst chatters around the slicing
/// level, so the intervals are measured with several smoothing widths and
/// the cleanest wins. Then the edges of each burst are fitted to a line
/// (time = start + symbol index x length) for a precise length.
pub fn estimate_baud(bursts: &[&Soft], fs: f64, levels: usize) -> BaudEstimate {
    let mut best = BaudEstimate::default();
    if !(fs > 0.0) {
        return best;
    }
    for w in [1usize, 2, 3, 4, 6, 8, 12, 16, 24, 32, 48] {
        let e = estimate_with(bursts, fs, w);
        if e.baud > 0.0
            && e.baud < fs / 1.6
            && (w as f64) <= (0.4 * fs / e.baud).max(1.0)
            && e.quality > best.quality + 0.01
        {
            best = e;
        }
    }
    if best.baud <= 0.0 {
        return best;
    }
    let sm: Vec<Soft> = bursts
        .iter()
        .filter(|b| b.a.len() >= 64)
        .map(|b| smoothed(b, best.smoothing))
        .collect();
    let mut u = fs / best.baud;
    for _ in 0..4 {
        let (mut sxy, mut sxx) = (0.0, 0.0);
        for x in &sm {
            let r = runs_of(&quantise(x, if x.two_channels() { 4 } else { levels }));
            let mut t = Vec::new();
            let mut nn = Vec::new();
            let (mut pos, mut cnt, mut last_edge) = (0.0, 0.0, 0.0);
            let mut have = false;
            for i in 0..r.len() {
                let sliver = r[i].len < 0.5 * u && i > 0 && i + 1 < r.len();
                if !sliver && i > 0 {
                    if have {
                        cnt += ((pos - last_edge) / u).round().max(1.0);
                    }
                    t.push(pos);
                    nn.push(cnt);
                    last_edge = pos;
                    have = true;
                }
                pos += r[i].len;
            }
            if t.len() < 4 {
                continue;
            }
            let mt = t.iter().sum::<f64>() / t.len() as f64;
            let mn = nn.iter().sum::<f64>() / t.len() as f64;
            for j in 0..t.len() {
                sxy += (nn[j] - mn) * (t[j] - mt);
                sxx += (nn[j] - mn) * (nn[j] - mn);
            }
        }
        if sxx <= 0.0 {
            break;
        }
        let nu = sxy / sxx;
        if nu < 0.85 * u || nu > 1.15 * u {
            break;
        }
        u = nu;
    }
    best.baud = fs / u;
    best
}

/// The bits at the symbol centres, with a clock that follows the
/// transitions. `levels` 2 (1 bit per symbol) or 4 (2 bits, Gray).
pub fn slice_bits(s: &Soft, fs: f64, baud: f64, levels: usize, invert: bool) -> Vec<u8> {
    let mut bits = Vec::new();
    if s.a.len() < 8 || !(baud > 0.0) || !(fs > 0.0) {
        return bits;
    }
    let mut spb = fs / baud;
    if spb < 1.5 {
        return bits;
    }
    let f = smoothed(s, (spb * 0.5).round().max(1.0) as usize);
    let runs = runs_of(&quantise(&f, levels));
    // glitches shorter than 0.4 symbol go into the run before them
    let mut r: Vec<Run> = Vec::new();
    for x in runs {
        match r.last_mut() {
            Some(l) if x.len < 0.4 * spb || l.level == x.level => l.len += x.len,
            _ => r.push(x),
        }
    }
    let mut m: Vec<Run> = Vec::new();
    for x in r {
        match m.last_mut() {
            Some(l) if l.level == x.level => l.len += x.len,
            _ => m.push(x),
        }
    }
    let two = s.two_channels();
    let top = if two { 3 } else { levels as i32 - 1 };
    const GRAY: [i32; 4] = [0, 1, 3, 2];
    for i in 0..m.len() {
        let mut k = ((m[i].len / spb).round() as i64).max(1) as usize;
        if i + 1 == m.len() {
            k = k.min(16);
        }
        if i > 0 && i + 1 < m.len() && (2..=8).contains(&k) {
            spb += 0.05 * (m[i].len / k as f64 - spb);
        }
        let level = if invert { top - m[i].level } else { m[i].level };
        for _ in 0..k.min(100_000) {
            if two {
                bits.push(((level >> 1) & 1) as u8);
                bits.push((level & 1) as u8);
            } else if levels == 4 {
                let g = GRAY[(level & 3) as usize];
                bits.push(((g >> 1) & 1) as u8);
                bits.push((g & 1) as u8);
            } else {
                bits.push((level & 1) as u8);
            }
        }
    }
    bits
}
