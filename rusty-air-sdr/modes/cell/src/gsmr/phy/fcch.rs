// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The FCCH search and the tone refinement.

use super::*;

#[derive(Clone, Copy, Debug, Default)]
pub struct FcchHit {
    pub center: f64,
    pub freq_err_hz: f64,
    pub coherence: f32,
}

pub(super) fn rem2pi(a: f64) -> f64 {
    a - 2.0 * PI * (a / (2.0 * PI)).round()
}

/// The frequency correction bursts in a stream: a tone a quarter of the symbol rate above the carrier.
pub fn find_fcch(x: &[Complex32]) -> Vec<FcchHit> {
    let n = x.len();
    const W: usize = 128 * SPS;
    let mut hits = Vec::new();
    if n < W * 3 {
        return hits;
    }
    let w0 = PI / 2.0;
    let mut d = vec![(0f64, 0f64); n];
    for i in SPS..n {
        let p = x[i] * x[i - SPS].conj();
        d[i] = (p.re as f64, p.im as f64);
    }
    let absd = |v: (f64, f64)| (v.0 * v.0 + v.1 * v.1).sqrt();
    let (mut s, mut a) = ((0.0, 0.0), 0.0);
    for i in 1..=W {
        s.0 += d[i].0;
        s.1 += d[i].1;
        a += absd(d[i]);
    }
    let (mut i0r, mut lastr, mut peak) = (-1i64, -1i64, 0f64);
    let mut coh_run: Vec<f32> = Vec::new();
    let flush = |i0r: &mut i64,
                 lastr: &mut i64,
                 peak: &mut f64,
                 coh_run: &mut Vec<f32>,
                 hits: &mut Vec<FcchHit>| {
        if *i0r >= 0 && *lastr - *i0r >= 60 && *peak > 0.6 {
            let (mut lo, mut hi) = (-1i64, -1i64);
            for (k, &c) in coh_run.iter().enumerate() {
                if c as f64 >= 0.85 * *peak {
                    if lo < 0 {
                        lo = k as i64;
                    }
                    hi = k as i64;
                }
            }
            if lo >= 0 {
                let mid = *i0r + (lo + hi) / 2;
                let center = mid as f64 + W as f64 / 2.0;
                let mut acc = (0.0, 0.0);
                for i in (center as i64 - 200)..(center as i64 + 200) {
                    if i >= SPS as i64 && (i as usize) < n {
                        acc.0 += d[i as usize].0;
                        acc.1 += d[i as usize].1;
                    }
                }
                hits.push(FcchHit {
                    center,
                    freq_err_hz: rem2pi(acc.1.atan2(acc.0) - w0) * STREAM_RATE
                        / (2.0 * PI * SPS as f64),
                    coherence: *peak as f32,
                });
            }
        }
        *i0r = -1;
        *lastr = -1;
        *peak = 0.0;
        coh_run.clear();
    };
    let mut i0 = 0usize;
    while i0 + W + 1 < n {
        if i0 > 0 {
            s.0 += d[i0 + W].0 - d[i0].0;
            s.1 += d[i0 + W].1 - d[i0].1;
            a += absd(d[i0 + W]) - absd(d[i0]);
        }
        let coh = if a > 1e-9 {
            (s.0 * s.0 + s.1 * s.1).sqrt() / a
        } else {
            0.0
        };
        let dw = rem2pi(s.1.atan2(s.0) - w0);
        if coh > 0.55 && dw.abs() < 1.5 {
            if i0r < 0 {
                i0r = i0 as i64;
            }
            lastr = i0 as i64;
            peak = peak.max(coh);
            if coh_run.len() < 1 << 16 {
                coh_run.push(coh as f32);
            }
        } else if i0r >= 0 {
            flush(&mut i0r, &mut lastr, &mut peak, &mut coh_run, &mut hits);
        }
        if i0.is_multiple_of(4096) {
            s = (0.0, 0.0);
            a = 0.0;
            for i in 1..=W {
                s.0 += d[i0 + i].0;
                s.1 += d[i0 + i].1;
                a += absd(d[i0 + i]);
            }
        }
        i0 += 1;
    }
    flush(&mut i0r, &mut lastr, &mut peak, &mut coh_run, &mut hits);
    // The lag-product estimate above is biased by the noise's own correlation at that lag (the channel filter makes
    // the noise coloured): refine each hit with a tone fit (maximum of |sum x e^-jwn|) over the middle of the burst.
    for h in hits.iter_mut() {
        h.freq_err_hz = refine_tone(x, h.center, h.freq_err_hz);
    }
    let mut m: Vec<FcchHit> = Vec::new();
    for h in hits {
        match m.last_mut() {
            Some(l) if h.center - l.center < (4 * SPS * 100) as f64 => {
                if h.coherence > l.coherence {
                    *l = h;
                }
            }
            _ => m.push(h),
        }
    }
    // A strong base station also sends stretches that look like a tone at the carrier itself (bits in its fill
    // bursts that turn the phase back and forth), a quarter of the symbol rate below the real bursts and, with
    // other bits among them, less pure. Taken for frequency bursts they would put the carrier 68 kHz off.
    let best = m.iter().map(|h| h.coherence).fold(0.0, f32::max);
    let all = m.clone();
    m.retain(|h| {
        h.coherence >= 0.8 * best
            && !all.iter().any(|g| {
                let above = g.freq_err_hz - h.freq_err_hz;
                g.coherence >= 0.8 * h.coherence && (45e3..90e3).contains(&above)
            })
    });
    m
}

pub(super) fn refine_tone(x: &[Complex32], center: f64, coarse_hz: f64) -> f64 {
    let a = center as i64 - 200;
    let b = center as i64 + 200;
    if a < 0 || b as usize > x.len() {
        return coarse_hz;
    }
    let seg = &x[a as usize..b as usize];
    let tone = SYMBOL_RATE / 4.0;
    let power = |df: f64| {
        let w = 2.0 * PI * (tone + coarse_hz + df) / STREAM_RATE;
        let st = Complex32::new(w.cos() as f32, -(w.sin() as f32));
        let mut r = Complex32::new(1.0, 0.0);
        let mut acc = Complex32::new(0.0, 0.0);
        for (k, &v) in seg.iter().enumerate() {
            acc += v * r;
            r *= st;
            if k % 64 == 63 {
                let ph = -w * (k + 1) as f64;
                r = Complex32::new(ph.cos() as f32, ph.sin() as f32);
            }
        }
        acc.norm_sqr() as f64
    };
    const STEP: f64 = 40.0;
    let (mut best, mut bi) = (-1.0, 0i32);
    let p: Vec<f64> = (-20..=20).map(|i| power(i as f64 * STEP)).collect();
    for (i, &v) in p.iter().enumerate() {
        if v > best {
            best = v;
            bi = i as i32;
        }
    }
    let mut df = (bi - 20) as f64 * STEP;
    if bi > 0 && (bi as usize) < p.len() - 1 {
        let (l, c, r) = (p[bi as usize - 1], p[bi as usize], p[bi as usize + 1]);
        let den = l - 2.0 * c + r;
        if den < 0.0 {
            df += 0.5 * (l - r) / den * STEP;
        }
    }
    coarse_hz + df
}
