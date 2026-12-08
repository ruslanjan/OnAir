// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shared signal tools of the slot decoders: resampling of the slot audio, spectrograms, tone correlation, the sync search of
//! the modes with sync tones, the fine time / frequency fit, Doppler drift, subtraction of decoded tones.
//! Port of the tool part of core/src/hfdig/hfdig_wsjt.cpp. Every function accepts any input (empty, short) without panicking.

use onair_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::cell::RefCell;
use std::f64::consts::PI;
use std::sync::Arc;

thread_local! {
    static PLANNER: RefCell<FftPlanner<f32>> = RefCell::new(FftPlanner::new());
}

/// A cached forward (or inverse) FFT plan of size n (unnormalised, as the C++ Fft).
pub fn plan(n: usize, inverse: bool) -> Arc<dyn Fft<f32>> {
    PLANNER.with(|p| {
        let mut p = p.borrow_mut();
        if inverse {
            p.plan_fft_inverse(n.max(1))
        } else {
            p.plan_fft_forward(n.max(1))
        }
    })
}

pub fn fft(buf: &mut [Complex32]) {
    if !buf.is_empty() {
        plan(buf.len(), false).process(buf);
    }
}

pub fn ifft(buf: &mut [Complex32]) {
    if !buf.is_empty() {
        plan(buf.len(), true).process(buf);
    }
}

fn bessel_i0(x: f64) -> f64 {
    let mut s = 1.0;
    let mut t = 1.0;
    for k in 1..60 {
        let f = x / (2.0 * f64::from(k));
        t *= f * f;
        s += t;
        if t < 1e-14 * s {
            break;
        }
    }
    s
}

/// Windowed-sinc resampling of a block (`rate_in` -> `rate_out`); output sample j is at input time j * rate_in / rate_out.
pub fn resample(x: &[f32], rate_in: f64, rate_out: f64) -> Vec<f32> {
    if x.is_empty() || !(rate_in > 0.0 && rate_out > 0.0) {
        return Vec::new();
    }
    if (rate_in - rate_out).abs() < 1e-9 {
        return x.to_vec();
    }
    const HALF: i64 = 32;
    const PHASES: usize = 512;
    let cut = (0.4625 * rate_in).min(0.46 * rate_out) / rate_in;
    let i0b = bessel_i0(8.0);
    let mut tab = vec![0f32; (PHASES + 1) * 2 * HALF as usize];
    for ph in 0..=PHASES {
        for k in 0..2 * HALF {
            let u = (k - HALF + 1) as f64 - ph as f64 / PHASES as f64;
            let w = if u.abs() < HALF as f64 {
                bessel_i0(8.0 * (1.0 - (u / HALF as f64).powi(2)).sqrt()) / i0b
            } else {
                0.0
            };
            let a = 2.0 * cut * u * PI;
            tab[ph * 2 * HALF as usize + k as usize] =
                (2.0 * cut * if a.abs() < 1e-9 { 1.0 } else { a.sin() / a } * w) as f32;
        }
    }
    let n = x.len();
    let m = ((n - 1) as f64 * rate_out / rate_in).floor() as usize + 1;
    let step = rate_in / rate_out;
    let mut y = vec![0f32; m];
    for (j, out) in y.iter_mut().enumerate() {
        let t = j as f64 * step;
        let i0 = t.floor() as i64;
        let ph = (t - i0 as f64) * PHASES as f64;
        let p0 = (ph as usize).min(PHASES - 1);
        let a = (ph - p0 as f64) as f32;
        let t0 = &tab[p0 * 2 * HALF as usize..(p0 + 1) * 2 * HALF as usize];
        let t1 = &tab[(p0 + 1) * 2 * HALF as usize..(p0 + 2) * 2 * HALF as usize];
        let mut acc = 0f32;
        let klo = (HALF - 1 - i0).max(0);
        let khi = (n as i64 + HALF - 1 - i0).min(2 * HALF);
        for k in klo..khi {
            let i = (i0 + k - HALF + 1) as usize;
            let k = k as usize;
            acc += x[i] * (t0[k] + a * (t1[k] - t0[k]));
        }
        *out = acc;
    }
    y
}

/// Power spectrogram: FFT size n, a frame every hop samples, bins bin_lo .. bin_hi - 1.
#[derive(Default, Debug, Clone)]
pub struct Spectrogram {
    pub n: usize,
    pub hop: usize,
    pub bin_lo: i64,
    pub n_bins: usize,
    pub frames: usize,
    pub p: Vec<f32>,
}

impl Spectrogram {
    pub fn row(&self, f: usize) -> &[f32] {
        &self.p[f * self.n_bins..(f + 1) * self.n_bins]
    }
}

pub fn spectrogram(
    y: &[f32],
    n: usize,
    hop: usize,
    bin_lo: i64,
    bin_hi: i64,
    hann: bool,
) -> Spectrogram {
    let n_bins = (bin_hi - bin_lo).max(0) as usize;
    let frames = if n > 0 && hop > 0 && y.len() >= n {
        (y.len() - n) / hop + 1
    } else {
        0
    };
    let mut s = Spectrogram {
        n,
        hop,
        bin_lo,
        n_bins,
        frames,
        p: vec![0.0; frames * n_bins],
    };
    if frames == 0 || n_bins == 0 || bin_lo < 0 || bin_hi as usize > n {
        s.frames = 0;
        s.p.clear();
        return s;
    }
    let f = plan(n, false);
    let win: Vec<f32> = if hann {
        (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect()
    } else {
        vec![1.0; n]
    };
    let mut buf = vec![Complex32::default(); n];
    for fr in 0..frames {
        let inp = &y[fr * hop..fr * hop + n];
        for i in 0..n {
            buf[i] = Complex32::new(inp[i] * win[i], 0.0);
        }
        f.process(&mut buf);
        let o = &mut s.p[fr * n_bins..(fr + 1) * n_bins];
        for b in 0..n_bins {
            o[b] = buf[(bin_lo as usize) + b].norm_sqr();
        }
    }
    s
}

/// |sum y e^{-j 2 pi f t}|^2 over y[start .. start + n) (zero outside y).
pub fn tone_energy(y: &[f32], rate: f64, start: i64, n: usize, freq: f64) -> f64 {
    let c = tone_corr(y, rate, start, n, freq, start);
    f64::from(c.norm_sqr())
}

/// sum y[m] e^{-j w (m - origin)} over m = start .. start + n.
pub fn tone_corr(y: &[f32], rate: f64, start: i64, n: usize, freq: f64, origin: i64) -> Complex32 {
    let w = 2.0 * PI * freq / rate;
    let i0 = (-start).max(0);
    let i1 = (n as i64).min(y.len() as i64 - start);
    if i1 <= i0 {
        return Complex32::default();
    }
    let (cs, sn) = (w.cos() as f32, w.sin() as f32);
    let (mut ar, mut ai) = (0f64, 0f64);
    let mut b = i0;
    while b < i1 {
        let e = i1.min(b + 64);
        let ph = w * (start + b - origin) as f64;
        let (mut cr, mut ci) = (ph.cos() as f32, -ph.sin() as f32);
        let (mut sr, mut si) = (0f32, 0f32);
        for &v in &y[(start + b) as usize..(start + e) as usize] {
            sr += v * cr;
            si += v * ci;
            let t = cr * cs + ci * sn;
            ci = ci * cs - cr * sn;
            cr = t;
        }
        ar += f64::from(sr);
        ai += f64::from(si);
        b = e;
    }
    Complex32::new(ar as f32, ai as f32)
}

/// FFT of nwin samples from start (zero outside y, zero-padded to nfft), shifted down by shift_hz first; the powers of
/// bins bin_lo .. bin_lo + out.len() (modulo nfft).
pub fn symbol_powers_pad(
    y: &[f32],
    rate: f64,
    start: i64,
    nwin: usize,
    nfft: usize,
    shift_hz: f64,
    bin_lo: i64,
    out: &mut [f32],
) {
    if nfft == 0 {
        out.fill(0.0);
        return;
    }
    let mut buf = vec![Complex32::default(); nfft];
    let w = 2.0 * PI * shift_hz / rate;
    for (i, b) in buf.iter_mut().enumerate().take(nwin.min(nfft)) {
        let k = start + i as i64;
        if k >= 0 && (k as usize) < y.len() {
            let v = f64::from(y[k as usize]);
            let ph = -w * i as f64;
            *b = Complex32::new((v * ph.cos()) as f32, (v * ph.sin()) as f32);
        }
    }
    fft(&mut buf);
    let nf = nfft as i64;
    for (b, o) in out.iter_mut().enumerate() {
        let k = ((bin_lo + b as i64) % nf + nf) % nf;
        *o = buf[k as usize].norm_sqr();
    }
}

pub fn symbol_powers(
    y: &[f32],
    rate: f64,
    start: i64,
    n: usize,
    shift_hz: f64,
    bin_lo: i64,
    out: &mut [f32],
) {
    symbol_powers_pad(y, rate, start, n, n, shift_hz, bin_lo, out);
}

/// log of the modified Bessel function I0 (polynomial approximations).
pub fn log_i0(x: f64) -> f64 {
    let x = x.abs();
    if !x.is_finite() {
        return 0.0;
    }
    if x < 3.75 {
        let t = (x / 3.75) * (x / 3.75);
        return (1.0
            + t * (3.515_622_9
                + t * (3.089_942_4
                    + t * (1.206_749_2
                        + t * (0.265_973_2 + t * (0.036_076_8 + t * 0.004_581_3))))))
            .ln();
    }
    let t = 3.75 / x;
    let p = 0.398_942_28
        + t * (0.013_285_92
            + t * (0.002_253_19
                + t * (-0.001_575_65
                    + t * (0.009_162_81
                        + t * (-0.020_577_06
                            + t * (0.026_355_37 + t * (-0.016_476_33 + t * 0.003_923_77)))))));
    x - 0.5 * x.ln() + p.ln()
}

/// The mean of the lowest `frac` part of v (a robust noise level).
pub fn low_mean(mut v: Vec<f32>, frac: f64) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let k = ((v.len() as f64 * frac) as usize).clamp(1, v.len());
    v.select_nth_unstable_by(k - 1, |a, b| a.total_cmp(b));
    v[..k].iter().map(|&x| f64::from(x)).sum::<f64>() as f32 / k as f32
}

#[derive(Debug, Clone, Copy)]
pub struct Cand {
    pub bin: i64,
    pub lag: usize,
    pub score: f32,
}

/// Sync search of the modes with known sync tones: `sync_tone[i]` = the tone of symbol i when it is a sync symbol, -1 for data
/// (tone t at bin b + t * mult). Score = the mean over the sync symbols of power / the noise of its bin, minus 1. Lag counts frames,
/// a symbol is `fps` frames. Returns the local maxima over the bins, best first.
#[allow(clippy::too_many_arguments)]
pub fn sync_scan(
    sg: &Spectrogram,
    sync_tone: &[i8],
    mult: i64,
    fps: usize,
    lag_lo: usize,
    lag_hi: usize,
    nb_search: usize,
    min_score: f32,
    max_cand: usize,
    hw: i64,
) -> Vec<Cand> {
    let mut out = Vec::new();
    if sg.frames == 0 || lag_hi < lag_lo {
        return out;
    }
    let nbins = sg.n_bins;
    let mut inv = vec![0f32; nbins];
    let mut col = vec![0f32; sg.frames];
    for b in 0..nbins {
        for f in 0..sg.frames {
            col[f] = sg.p[f * nbins + b];
        }
        inv[b] = 1.0 / (low_mean(col.clone(), 0.5) / 0.3069 + 1e-30);
    }
    let ns = sync_tone.iter().filter(|&&t| t >= 0).count();
    let max_tone = sync_tone.iter().copied().max().unwrap_or(-1).max(0) as i64;
    if ns == 0 {
        return out;
    }
    let nb = (nb_search as i64).min(nbins as i64 - max_tone * mult);
    if nb <= 0 {
        return out;
    }
    let nb = nb as usize;
    let mut best = vec![-1e9f32; nb];
    let mut best_lag = vec![0usize; nb];
    let nsym = sync_tone.len();
    let syncs: Vec<(usize, i64)> = sync_tone
        .iter()
        .enumerate()
        .filter(|(_, t)| **t >= 0)
        .map(|(i, &t)| (i, i64::from(t)))
        .collect();
    for dr in [0.0, 1.5, -1.5, 3.0, -3.0] {
        let shift: Vec<i64> = (0..nsym)
            .map(|i| (dr * (i as f64 / (nsym.max(2) - 1) as f64 - 0.5)).round() as i64)
            .collect();
        for lag in lag_lo..=lag_hi {
            if syncs.iter().any(|&(i, _)| lag + fps * i >= sg.frames) {
                continue;
            }
            for b in 0..nb {
                let mut a = 0f64;
                let mut ok = true;
                for &(i, t) in &syncs {
                    let f = lag + fps * i;
                    let bb = b as i64 + t * mult + shift[i];
                    if bb < 0 || bb >= nbins as i64 {
                        ok = false;
                        break;
                    }
                    a += f64::from(sg.p[f * nbins + bb as usize] * inv[bb as usize]);
                }
                if !ok {
                    continue;
                }
                let sc = (a / ns as f64 - 1.0) as f32;
                if sc > best[b] {
                    best[b] = sc;
                    best_lag[b] = lag;
                }
            }
        }
    }
    // against broadband events: a peak must stand out from the bins around it
    let mut local = vec![0f32; nb];
    let mut win = Vec::new();
    for b in 0..nb {
        win.clear();
        for k in b.saturating_sub(25)..=(b + 25).min(nb - 1) {
            if k.abs_diff(b) > 4 {
                win.push(best[k]);
            }
        }
        if win.is_empty() {
            continue;
        }
        let h = win.len() / 2;
        win.select_nth_unstable_by(h, |a, b| a.total_cmp(b));
        local[b] = win[h];
    }
    for b in 0..nb {
        let mut pk = best[b] >= min_score && (local[b] < 3.0 || best[b] >= 1.5 * local[b] + 0.2);
        let mut k = -hw;
        while k <= hw && pk {
            let c = b as i64 + k;
            if k != 0 && c >= 0 && (c as usize) < nb {
                let o = best[c as usize];
                if o > best[b] || (o == best[b] && k < 0) {
                    pk = false;
                }
            }
            k += 1;
        }
        if pk {
            out.push(Cand {
                bin: sg.bin_lo + b as i64,
                lag: best_lag[b],
                score: best[b],
            });
        }
    }
    out.sort_by(|a, b| b.score.total_cmp(&a.score));
    out.truncate(max_cand);
    out
}

/// Fine fit of the start (samples) and frequency of the sync symbols: a 5 x 5 grid (steps N / 16, df / 4), then 3 x 3 at half the steps.
#[allow(clippy::too_many_arguments)]
pub fn fine_fit(
    y: &[f32],
    rate: f64,
    n: usize,
    sync_tone: &[i8],
    tone_step: f64,
    start: &mut i64,
    freq: &mut f64,
    df: f64,
) -> f64 {
    let energy = |s0: i64, f: f64| -> f64 {
        sync_tone
            .iter()
            .enumerate()
            .filter(|(_, t)| **t >= 0)
            .map(|(i, &t)| {
                tone_energy(
                    y,
                    rate,
                    s0 + (i * n) as i64,
                    n,
                    f + f64::from(t) * tone_step,
                )
            })
            .sum()
    };
    let (mut bs, mut bf, mut be) = (*start, *freq, -1.0);
    let st1 = (n as i64 / 16).max(1);
    for k in -2..=2 {
        for q in -2..=2 {
            let e = energy(*start + k * st1, *freq + f64::from(q) * df / 4.0);
            if e > be {
                be = e;
                bs = *start + k * st1;
                bf = *freq + f64::from(q) * df / 4.0;
            }
        }
    }
    let (s2, f2) = (bs, bf);
    for k in -1..=1 {
        for q in -1..=1 {
            if k == 0 && q == 0 {
                continue;
            }
            let e = energy(s2 + k * (st1 / 2), f2 + f64::from(q) * df / 8.0);
            if e > be {
                be = e;
                bs = s2 + k * (st1 / 2);
                bf = f2 + f64::from(q) * df / 8.0;
            }
        }
    }
    *start = bs;
    *freq = bf;
    be
}

/// Subtracts FSK symbols of N samples (symbol i from start + i N at freqs[i] Hz): a least-squares sinusoid fit per symbol.
pub fn subtract_tones(y: &mut [f32], rate: f64, start: i64, n: usize, freqs: &[f64]) {
    for (i, &f) in freqs.iter().enumerate() {
        let s0 = start + (i * n) as i64;
        let a = s0.max(0);
        let b = (y.len() as i64).min(s0 + n as i64);
        if b <= a {
            continue;
        }
        let w = 2.0 * PI * f / rate;
        let (mut cr, mut ci, mut cc, mut ss, mut cs) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for k in a..b {
            let ph = w * (k - s0) as f64;
            let (c, s, v) = (ph.cos(), ph.sin(), f64::from(y[k as usize]));
            cr += v * c;
            ci += v * s;
            cc += c * c;
            ss += s * s;
            cs += c * s;
        }
        let det = cc * ss - cs * cs;
        if det < 1e-9 {
            continue;
        }
        let aa = (cr * ss - ci * cs) / det;
        let bb = (ci * cc - cr * cs) / det;
        for k in a..b {
            let ph = w * (k - s0) as f64;
            y[k as usize] -= (aa * ph.cos() + bb * ph.sin()) as f32;
        }
    }
}

/// Doppler drift: the track of the sync tones (offset a + D t bins, D up to +-6 bins over the transmission) with the most energy;
/// f becomes the frequency in the middle; returns eps (0 when the drift does not beat none by 15 %).
#[allow(clippy::too_many_arguments)]
pub fn drift_search(
    y: &[f32],
    rate: f64,
    n: usize,
    sync_tone: &[i8],
    tone_step: f64,
    start: i64,
    f: &mut f64,
    df: f64,
) -> f64 {
    let nsym = sync_tone.len();
    let t_total = nsym as f64 * n as f64 / rate;
    const W: i64 = 9;
    let b0 = (*f / df).round() as i64;
    let fit = *f - b0 as f64 * df;
    let mut pw: Vec<Vec<f32>> = Vec::new();
    let mut pos: Vec<f64> = Vec::new();
    for (i, &t) in sync_tone.iter().enumerate() {
        if t < 0 {
            continue;
        }
        let mut o = vec![0f32; (2 * W + 1) as usize];
        let tone_bin = (f64::from(t) * tone_step / df).round() as i64;
        symbol_powers(
            y,
            rate,
            start + (i * n) as i64,
            n,
            fit,
            b0 + tone_bin - W,
            &mut o,
        );
        pw.push(o);
        pos.push(i as f64 / (nsym.max(2) - 1) as f64 - 0.5);
    }
    if pw.len() < 8 {
        return 0.0;
    }
    let score = |a: f64, d: f64| -> f64 {
        let mut sc = 0.0;
        for (k, p) in pw.iter().enumerate() {
            let o = a + d * pos[k] + W as f64;
            let i0 = o.floor() as i64;
            if i0 < 0 || i0 + 1 > 2 * W {
                continue;
            }
            let u = o - i0 as f64;
            sc += (1.0 - u) * f64::from(p[i0 as usize]) + u * f64::from(p[i0 as usize + 1]);
        }
        sc
    };
    let steps = |lo: f64, hi: f64| {
        (0..)
            .map(move |k| lo + 0.5 * f64::from(k))
            .take_while(move |&v| v <= hi + 0.01)
    };
    let (mut s0, mut a0) = (0.0, 0.0);
    for a in steps(-4.0, 4.0) {
        let v = score(a, 0.0);
        if v > s0 {
            s0 = v;
            a0 = a;
        }
    }
    let (mut best, mut ba, mut bd) = (s0, a0, 0.0);
    for d in steps(-6.0, 6.0) {
        if d == 0.0 {
            continue;
        }
        for a in steps(-4.0, 4.0) {
            let v = score(a, d);
            if v > best {
                best = v;
                ba = a;
                bd = d;
            }
        }
    }
    if bd != 0.0 {
        for dd in [0.25, -0.25] {
            for da in [0.25, -0.25, 0.0] {
                let v = score(ba + da, bd + dd);
                if v > best {
                    best = v;
                    ba += da;
                    bd += dd;
                }
            }
        }
    }
    if bd == 0.0 || best < 1.15 * s0 {
        *f += a0 * df;
        return 0.0;
    }
    *f += ba * df;
    if (*f * t_total).abs() < 1e-9 {
        return 0.0;
    }
    bd * df / (*f * t_total)
}

/// The audio with that drift taken out (the time axis warped about sample `mid`).
pub fn warp_drift(y: &[f32], eps: f64, mid: f64, rate: f64) -> Vec<f32> {
    let at = |k: i64| {
        if k >= 0 && (k as usize) < y.len() {
            f64::from(y[k as usize])
        } else {
            0.0
        }
    };
    (0..y.len())
        .map(|n| {
            let tn = (n as f64 - mid) / rate;
            let ts = ((1.0 + 2.0 * eps * tn).max(1e-9).sqrt() - 1.0) / eps;
            let pos = mid + ts * rate;
            let i = pos.floor() as i64;
            let u = pos - i as f64;
            let (p0, p1, p2, p3) = (at(i - 1), at(i), at(i + 1), at(i + 2));
            (p1 + 0.5
                * u
                * (p2 - p0
                    + u * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + u * (3.0 * (p1 - p2) + p3 - p0))))
                as f32
        })
        .collect()
}

/// Inverse Gray code (WSJT-X igray(n, -1)).
pub fn igray_inv(g: usize) -> usize {
    let mut n = g;
    let mut sh = 1;
    while (n >> sh) > 0 {
        n ^= n >> sh;
        sh <<= 1;
    }
    n
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resample_keeps_a_tone() {
        let x: Vec<f32> = (0..12000)
            .map(|i| (2.0 * PI * 1000.0 * i as f64 / 12000.0).cos() as f32)
            .collect();
        let y = resample(&x, 12000.0, 8000.0);
        assert!((y.len() as i64 - 8000).abs() <= 1);
        let e = tone_energy(&y, 8000.0, 2000, 4000, 1000.0);
        assert!((e.sqrt() / 2000.0 - 1.0).abs() < 0.05, "{}", e.sqrt());
        assert!(resample(&[], 1.0, 2.0).is_empty());
        assert!((log_i0(1.0) - 1.266_065_9f64.ln()).abs() < 1e-4);
        assert_eq!(igray_inv(1), 1);
    }
}
