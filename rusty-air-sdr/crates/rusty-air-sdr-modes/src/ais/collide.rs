// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Collision-tolerant decoding of one AIS burst (port of `aisDecodeCollided`, `aisCancelBurst` and `AisDopplerTracker` of
//! core/src/ais/ais_sat.cpp).
//!
//! One detected burst can be several bursts on top of each other: two ships in the same slot near the coast, or many SOTDMA
//! cells in the footprint of a satellite. The decoder tries: the burst as it is; the parts between power steps (a burst that
//! starts or ends in another one); frequency candidates (the Doppler shifts of the bursts heard lately and a grid over the
//! search range), each through the narrow filter; and successive cancellation: each decoded burst is modulated again, fitted
//! (timing, frequency, amplitude and phase) and subtracted, then the rest is decoded again.

use super::phy::{self, BurstResult, SPS, WORK_RATE};
use super::tx::{burst_line_bits, freq_pulse};
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;

type C64 = num_complex::Complex<f64>;

/// The settings of the collision search.
#[derive(Clone, Copy, Debug)]
pub struct CollideConfig {
    /// Decoded bursts cancelled one after another (0: no cancellation).
    pub max_layers: usize,
    /// Frequency candidates tried per layer.
    pub max_candidates: usize,
    /// The grid covers +-search_hz around the burst's own frequency, in steps of grid_hz.
    pub search_hz: f64,
    pub grid_hz: f64,
    /// A candidate nearer than this to one already tried is skipped.
    pub min_sep_hz: f64,
    /// Decode the parts of a burst between power steps.
    pub split_windows: bool,
}

impl CollideConfig {
    /// Satellite mode: the Doppler shift of each ship is up to about +-4 kHz.
    pub const SATELLITE: CollideConfig = CollideConfig {
        max_layers: 3,
        max_candidates: 8,
        search_hz: 4500.0,
        grid_hz: 1500.0,
        min_sep_hz: 500.0,
        split_windows: true,
    };
    /// Coast mode: two transmitters differ by about 1 kHz at most; two layers, so a clean burst costs one fit.
    pub const COAST: CollideConfig = CollideConfig {
        max_layers: 2,
        max_candidates: 3,
        search_hz: 1000.0,
        grid_hz: 500.0,
        min_sep_hz: 250.0,
        split_windows: true,
    };
}

/// One payload with a good FCS.
#[derive(Clone, Debug)]
pub struct Found {
    pub payload: Vec<u8>,
    pub cfo_hz: f64,
    /// Mean power of the fitted burst (0 when it was not fitted).
    pub power: f64,
    /// 0 direct, 1 a part or a frequency candidate, 2 and up after the cancellation of 1, 2 ... stronger bursts.
    pub layer: usize,
}

#[derive(Debug, Default)]
pub struct CollideResult {
    pub frames: Vec<Found>,
    /// Failed frames of the first, direct try.
    pub bad: i32,
}

/// The burst of `line` (line levels) at 48 kHz, unit amplitude, starting at the fractional sample `start`, at `cfo_hz`.
pub fn burst_wave(line: &[u8], start: f64, cfo_hz: f64, n: usize) -> Vec<Complex32> {
    burst_wave_at(WORK_RATE, line, start, cfo_hz, n)
}

/// `burst_wave` at the sample rate `rate`.
pub fn burst_wave_at(rate: f64, line: &[u8], start: f64, cfo_hz: f64, n: usize) -> Vec<Complex32> {
    let du = 9600.0 / rate;
    let nbits = line.len() as f64;
    let w = 2.0 * PI * cfo_hz / rate;
    let mut out = vec![Complex32::default(); n];
    let mut phi = 0.0f64;
    let i0 = start.ceil().max(0.0) as usize;
    for (i, o) in out.iter_mut().enumerate().skip(i0) {
        let u = (i as f64 - start) * du;
        if u > nbits {
            break;
        }
        let kc = u.floor() as i64;
        let mut f = 0.0;
        for kk in (kc - 3)..=(kc + 3) {
            if kk >= 0 && (kk as usize) < line.len() {
                f += if line[kk as usize] != 0 { 1.0 } else { -1.0 }
                    * freq_pulse(u - kk as f64 - 0.5);
            }
        }
        let env = if u < 4.0 {
            0.5 * (1.0 - (PI * u / 4.0).cos())
        } else if u > nbits - 4.0 {
            0.5 * (1.0 - (PI * (nbits - u) / 4.0).cos())
        } else {
            1.0
        };
        let ang = phi + w * (i as f64 - start);
        *o = Complex32::new((env * ang.cos()) as f32, (env * ang.sin()) as f32);
        phi += PI / 2.0 * f * du;
    }
    out
}

fn filter_causal(y: &mut [Complex32], taps: &[f32]) {
    if taps.is_empty() {
        return;
    }
    let src = y.to_vec();
    for (i, o) in y.iter_mut().enumerate() {
        let mut acc = Complex32::default();
        for (j, &h) in taps.iter().enumerate().take(i + 1) {
            acc += src[i - j] * h;
        }
        *o = acc;
    }
}

fn c64(v: Complex32) -> C64 {
    C64::new(v.re as f64, v.im as f64)
}

/// What a cancellation found: the mean power of the fitted burst, its start (fractional sample) and its frequency.
#[derive(Clone, Copy, Debug)]
pub struct Fit {
    pub power: f64,
    /// (The receiver does not use it; the tests check it.)
    #[cfg_attr(not(test), allow(dead_code))]
    pub start: f64,
    pub cfo_hz: f64,
}

/// Fits the burst of `payload` in `x` (timing searched from `from` to `to`), refines its frequency, and subtracts it.
/// `taps`: the receiver's channel filter (the cancelled burst goes through it as the signal did).
pub fn cancel_burst(
    x: &mut [Complex32],
    payload: &[u8],
    cfo_hz: f64,
    from: usize,
    to: usize,
    taps: &[f32],
) -> Option<Fit> {
    let n = x.len();
    let line = burst_line_bits(payload);
    let len = (line.len() + 2) * SPS as usize + taps.len();
    if n < 200 || line.len() < 40 {
        return None;
    }
    let to = to.min(n.saturating_sub(len / 2));
    if to <= from {
        return None;
    }
    let render = |st: f64, fr: f64, m: usize| {
        let mut t = burst_wave(&line, st, fr, m);
        filter_causal(&mut t, taps);
        t
    };
    // coarse timing: the correlation in blocks of 64 samples, added without their phases (a frequency error of a few hundred
    // Hz does not hide the peak); steps of two samples, then each sample around the best
    let t0 = render(0.0, cfo_hz, len);
    let corr_nc = |x: &[Complex32], k: usize| -> f64 {
        t0.chunks(64)
            .enumerate()
            .map(|(b, ch)| {
                let mut acc = Complex32::default();
                for (i, &t) in ch.iter().enumerate() {
                    if let Some(&v) = x.get(k + b * 64 + i) {
                        acc += v * t.conj();
                    }
                }
                acc.norm() as f64
            })
            .sum()
    };
    let (mut best, mut best_v) = (usize::MAX, 0.0);
    for k in (from..to).step_by(2) {
        let v = corr_nc(x, k);
        if v > best_v {
            (best, best_v) = (k, v);
        }
    }
    if best == usize::MAX {
        return None;
    }
    for k in best.saturating_sub(1).max(from)..=(best + 1).min(to) {
        let v = corr_nc(x, k);
        if v > best_v {
            (best, best_v) = (k, v);
        }
    }
    let corr = |x: &[Complex32], t: &[Complex32], k: usize| -> C64 {
        t.iter()
            .enumerate()
            .filter_map(|(i, &tv)| x.get(k + i).map(|&v| c64(v) * c64(tv).conj()))
            .sum()
    };
    // frequency: the phase of the correlation over 16 parts of the burst, a straight line through them
    let refine = |x: &[Complex32], start: f64, f: &mut f64| -> Vec<Complex32> {
        let mut tpl = render(start, *f, n);
        let s0 = start.max(0.0) as usize;
        let s1 = n.min(s0 + (line.len() + 1) * SPS as usize);
        const K: usize = 16;
        for _ in 0..4 {
            if s1 <= s0 + 20 * K {
                break;
            }
            let q = (s1 - s0) / K;
            let mut ph = [0.0; K];
            let mut tm = [0.0; K];
            let mut wt = [0.0; K];
            for j in 0..K {
                let acc: C64 = (s0 + j * q..s0 + (j + 1) * q)
                    .map(|i| c64(x[i]) * c64(tpl[i]).conj())
                    .sum();
                (ph[j], tm[j], wt[j]) = (acc.arg(), (s0 + j * q + q / 2) as f64, acc.norm());
            }
            for j in 1..K {
                while ph[j] - ph[j - 1] > PI {
                    ph[j] -= 2.0 * PI;
                }
                while ph[j] - ph[j - 1] < -PI {
                    ph[j] += 2.0 * PI;
                }
            }
            let sw: f64 = wt.iter().sum();
            if sw <= 0.0 {
                break;
            }
            let mt = (0..K).map(|j| wt[j] * tm[j]).sum::<f64>() / sw;
            let mp = (0..K).map(|j| wt[j] * ph[j]).sum::<f64>() / sw;
            let num: f64 = (0..K).map(|j| wt[j] * (tm[j] - mt) * (ph[j] - mp)).sum();
            let den: f64 = (0..K).map(|j| wt[j] * (tm[j] - mt) * (tm[j] - mt)).sum();
            let df = if den > 0.0 {
                num / den * WORK_RATE / (2.0 * PI)
            } else {
                0.0
            };
            *f += df;
            tpl = render(start, *f, n);
            if df.abs() < 0.05 {
                break;
            }
        }
        tpl
    };
    let mut f = cfo_hz;
    refine(x, best as f64, &mut f);
    // the sample again with the frequency known
    let t1 = render(0.0, f, len);
    let mut bv = -1.0;
    let b0 = best;
    for k in b0.saturating_sub(4)..=b0 + 4 {
        let v = corr(x, &t1, k).norm();
        if v > bv {
            (bv, best) = (v, k);
        }
    }
    // fractional timing: quarter samples, then a parabola through the best three
    const D: [f64; 5] = [-0.5, -0.25, 0.0, 0.25, 0.5];
    let v: Vec<f64> = D
        .iter()
        .map(|&d| corr(x, &render(best as f64 + d, f, n), 0).norm())
        .collect();
    let bi = (0..5).fold(2, |b, i| if v[i] > v[b] { i } else { b });
    let mut off = D[bi];
    if bi > 0 && bi < 4 {
        let den = v[bi - 1] - 2.0 * v[bi] + v[bi + 1];
        if den < 0.0 {
            off += 0.25 * 0.5 * (v[bi - 1] - v[bi + 1]) / den;
        }
    }
    let start = best as f64 + off;
    let tpl = refine(x, start, &mut f);
    // amplitude and phase, then subtract
    let xt = corr(x, &tpl, 0);
    let tt: f64 = tpl.iter().map(|v| v.norm_sqr() as f64).sum();
    if tt <= 0.0 {
        return None;
    }
    let g = xt / tt;
    let gf = Complex32::new(g.re as f32, g.im as f32);
    let mut sup = 0usize;
    for (v, t) in x.iter_mut().zip(&tpl) {
        if t.norm_sqr() > 1e-6 {
            sup += 1;
        }
        *v -= gf * *t;
    }
    Some(Fit {
        power: g.norm_sqr() * tt / sup.max(1) as f64,
        start,
        cfo_hz: f,
    })
}

/// The parts of a burst between power steps (longest first, at most 6), without the whole burst.
fn power_windows(x: &[Complex32], core0: usize, core1: usize) -> Vec<(usize, usize)> {
    let n = x.len();
    let core1 = core1.min(n);
    if core1 < core0 + 600 {
        return Vec::new();
    }
    const BOX: usize = 48;
    let mut cum = vec![0.0f64; n + 1];
    for i in 0..n {
        cum[i + 1] = cum[i] + x[i].norm_sqr() as f64;
    }
    let pw = |a: usize| {
        let b = n.min(a + BOX);
        (cum[b] - cum[a]) / (b - a).max(1) as f64 + 1e-12
    };
    let mut edges = vec![core0];
    let mut i = core0;
    while i + 2 * BOX < core1 {
        let r = pw(i + BOX) / pw(i);
        if !(0.4..=2.5).contains(&r) && i + BOX > edges[edges.len() - 1] + 200 {
            edges.push(i + BOX);
        }
        i += BOX / 2;
    }
    let last = edges.len() - 1;
    if core1 > edges[last] + 200 {
        edges.push(core1);
    } else {
        edges[last] = core1;
    }
    let mut w = Vec::new();
    if edges.len() < 3 {
        return w;
    }
    for i in 0..edges.len() - 1 {
        for j in i + 1..edges.len() {
            if !(i == 0 && j + 1 == edges.len()) && edges[j] - edges[i] >= 600 {
                w.push((edges[i], edges[j]));
            }
        }
    }
    w.sort_by_key(|&(a, b)| std::cmp::Reverse(b - a));
    w.truncate(6);
    w
}

/// Adds the new payloads of `r` (`fresh`: their indices).
fn take(r: &BurstResult, layer: usize, out: &mut CollideResult, fresh: &mut Vec<usize>) {
    for f in &r.frames {
        if out.frames.iter().any(|g| g.payload == *f) {
            continue;
        }
        out.frames.push(Found {
            payload: f.clone(),
            cfo_hz: r.cfo_hz,
            power: 0.0,
            layer,
        });
        fresh.push(out.frames.len() - 1);
    }
}

/// Decodes one burst that may hold several. `narrow`: the narrow filter of the phy; `chan_taps`: the receiver's channel filter;
/// `hints`: frequency candidates (Hz) from the bursts heard lately.
pub fn decode_collided(
    x: &[Complex32],
    core0: usize,
    core1: usize,
    narrow: &[f32],
    chan_taps: &[f32],
    hints: &[f64],
    cc: &CollideConfig,
) -> CollideResult {
    let n = x.len();
    let mut out = CollideResult::default();
    let mut w = x.to_vec();
    let energy = |w: &[Complex32]| {
        w[core0.min(n)..core1.min(n)]
            .iter()
            .map(|v| v.norm_sqr() as f64)
            .sum::<f64>()
    };
    let e0 = energy(&w);
    for layer in 0..=cc.max_layers {
        let mut fresh: Vec<usize> = Vec::new();
        let deeper = if layer == 0 { 1 } else { layer + 1 };
        let r = phy::decode_burst(&w, core0, core1, narrow);
        if layer == 0 {
            out.bad = r.bad;
        }
        take(
            &r,
            if layer == 0 { 0 } else { layer + 1 },
            &mut out,
            &mut fresh,
        );
        if fresh.is_empty() && cc.split_windows {
            for (a, b) in power_windows(&w, core0, core1) {
                take(
                    &phy::decode_burst(&w, a, b, narrow),
                    deeper,
                    &mut out,
                    &mut fresh,
                );
                if !fresh.is_empty() {
                    break;
                }
            }
        }
        if fresh.is_empty() {
            let mut cand: Vec<f64> = hints.to_vec();
            if layer == 0 || hints.is_empty() {
                let mut d = cc.grid_hz;
                while d <= cc.search_hz + 1.0 {
                    cand.extend([r.cfo_hz + d, r.cfo_hz - d]);
                    d += cc.grid_hz;
                }
            }
            let mut tried = vec![r.cfo_hz];
            for h in cand {
                if tried.len() > cc.max_candidates {
                    break;
                }
                if tried.iter().any(|t| (t - h).abs() < cc.min_sep_hz) {
                    continue;
                }
                tried.push(h);
                take(
                    &phy::decode_burst_at(&w, core0, core1, h, narrow),
                    deeper,
                    &mut out,
                    &mut fresh,
                );
                if !fresh.is_empty() {
                    break;
                }
            }
        }
        if fresh.is_empty() || layer == cc.max_layers {
            break;
        }
        for &i in &fresh {
            if let Some(fit) = cancel_burst(
                &mut w,
                &out.frames[i].payload,
                out.frames[i].cfo_hz,
                0,
                n,
                chan_taps,
            ) {
                out.frames[i].power = fit.power;
                out.frames[i].cfo_hz = fit.cfo_hz;
            }
        }
        if e0 <= 0.0 || energy(&w) < 0.03 * e0 {
            break; // nothing left worth decoding
        }
    }
    out
}

/// The frequencies of the bursts of one channel heard lately (satellite mode).
#[derive(Default)]
pub struct DopplerTracker {
    pts: VecDeque<(f64, f64)>,
}

impl DopplerTracker {
    pub fn add(&mut self, t: f64, hz: f64) {
        self.pts.push_back((t, hz));
        while self.pts.front().is_some_and(|p| p.0 < t - 120.0) || self.pts.len() > 200 {
            self.pts.pop_front();
        }
    }

    /// The frequency candidates: the bursts of the last 30 s, clustered to 300 Hz, the most common first (at most 6).
    pub fn hints(&self, t: f64) -> Vec<f64> {
        let mut v: Vec<f64> = self
            .pts
            .iter()
            .filter(|p| p.0 >= t - 30.0)
            .map(|p| p.1)
            .collect();
        v.sort_by(f64::total_cmp);
        let mut cl: Vec<(usize, f64)> = Vec::new();
        let mut i = 0;
        while i < v.len() {
            let mut j = i;
            let mut s = 0.0;
            while j < v.len() && v[j] - v[i] < 300.0 {
                s += v[j];
                j += 1;
            }
            cl.push((j - i, s / (j - i) as f64));
            i = j;
        }
        cl.sort_by_key(|c| std::cmp::Reverse(c.0));
        cl.iter().take(6).map(|c| c.1).collect()
    }

    pub fn clear(&mut self) {
        self.pts.clear();
    }
}
