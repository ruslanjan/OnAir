// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA demodulator for one block of samples (after core/src/tetra/tetra_rx.cpp, `decodeCarrier`): the block is
//! matched-filtered, its frequency error measured from the fourth power of the one-symbol differential and removed, the
//! slot grid found by folding the training sequence scores over the slot length, every slot tracked and classified
//! (synchronisation burst, normal burst with one or two blocks), and its soft bits taken from the differential symbols.

use super::phy::{
    RATE, SLOT_BITS, SLOT_SAMPLES, SLOT_SYMS, SPS, SYM_RATE, TRAIN_N, TRAIN_P, TRAIN_Q, TRAIN_Y,
    dibit_phase,
};
use rusty_air_sdr_core::Complex32;
use std::f32::consts::PI;
use std::sync::OnceLock;

pub(super) const BLOCK_SLOTS: usize = 48;
pub(super) const BLOCK: usize = BLOCK_SLOTS * SLOT_SAMPLES;
pub(super) const TAIL: usize = 3 * SLOT_SAMPLES;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Burst {
    Sync,
    Full,
    Half,
}

struct Tpl {
    k: Vec<i64>,
    e: Vec<Complex32>,
}

fn make_tpl(bits: &[u8], first: i64) -> Tpl {
    let mut t = Tpl {
        k: Vec::new(),
        e: Vec::new(),
    };
    for i in 0..bits.len() / 2 {
        let ph = dibit_phase(bits[2 * i], bits[2 * i + 1]) as f32 * PI / 4.0;
        t.k.push(first + i as i64);
        t.e.push(Complex32::new(ph.cos(), -ph.sin()));
    }
    t
}

struct Tpls {
    q: Tpl,
    n: Tpl,
    p: Tpl,
    y: Tpl,
}

fn tpls() -> &'static Tpls {
    static T: OnceLock<Tpls> = OnceLock::new();
    T.get_or_init(|| Tpls {
        q: make_tpl(&TRAIN_Q, -4),
        n: make_tpl(&TRAIN_N, 123),
        p: make_tpl(&TRAIN_P, 123),
        y: make_tpl(&TRAIN_Y, 108),
    })
}

#[derive(Clone, Copy, Default)]
struct Score {
    v: f32,
    sum: Complex32,
}

fn score(dd: &[Complex32], s: i64, t: &Tpl) -> Score {
    let mut r = Score::default();
    let mut mag = 0.0;
    for (k, e) in t.k.iter().zip(&t.e) {
        let p = s + 4 * (k - 1);
        if p < 0 || p >= dd.len() as i64 {
            return Score::default();
        }
        let v = dd[p as usize];
        r.sum += v * e;
        mag += v.norm();
    }
    r.v = if mag > 0.0 { r.sum.norm() / mag } else { 0.0 };
    r
}

#[derive(Clone, Copy)]
struct Fit {
    total: f32,
    mid: f32,
    kind: Burst,
}

fn fit_slot(dd: &[Complex32], s: i64) -> Fit {
    let t = tpls();
    let q = score(dd, s, &t.q);
    let n = score(dd, s, &t.n);
    let p = score(dd, s, &t.p);
    let y = score(dd, s, &t.y);
    let mut best = (n.v, Burst::Full);
    if p.v > best.0 {
        best = (p.v, Burst::Half);
    }
    if y.v > best.0 {
        best = (y.v, Burst::Sync);
    }
    Fit {
        total: q.v + best.0,
        mid: best.0,
        kind: best.1,
    }
}

fn mid_tpl(b: Burst) -> &'static Tpl {
    let t = tpls();
    match b {
        Burst::Sync => &t.y,
        Burst::Half => &t.p,
        Burst::Full => &t.n,
    }
}

fn mix(x: &mut [Complex32], f: f64) {
    let w = -2.0 * std::f64::consts::PI * f / RATE;
    for (i, v) in x.iter_mut().enumerate() {
        let ph = w * i as f64;
        *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
}

fn filter(x: &[Complex32], h: &[f32], y: &mut Vec<Complex32>) {
    let n = x.len();
    let half = h.len() / 2;
    y.clear();
    y.resize(n, Complex32::new(0.0, 0.0));
    for (i, out) in y.iter_mut().enumerate() {
        let lo = i.saturating_sub(half);
        let hi = (i + half).min(n - 1);
        let mut acc = Complex32::new(0.0, 0.0);
        for k in lo..=hi {
            acc += x[k] * h[k + half - i];
        }
        *out = acc;
    }
}

fn freq_estimate(y: &[Complex32]) -> f64 {
    let mut acc = [Complex32::new(0.0, 0.0); SPS];
    for i in SPS..y.len() {
        let d = y[i] * y[i - SPS].conj();
        let d2 = d * d;
        acc[i % SPS] += d2 * d2 / (d.norm() + 1e-20);
    }
    let bp = (0..SPS)
        .max_by(|&a, &b| acc[a].norm().total_cmp(&acc[b].norm()))
        .unwrap_or(0);
    let w = f64::from((-acc[bp]).arg()) / 4.0;
    w * SYM_RATE / (2.0 * std::f64::consts::PI)
}

/// What a block of samples gave.
#[derive(Default)]
pub(super) struct BlockOut {
    pub tetra: bool,
    pub cfo_hz: f64,
    pub slots: usize,
    pub snr_db: Option<f32>,
}

/// One slot of a block: its first sample in the block, the burst type and the 510 soft bits (> 0 is a 1).
pub(super) struct SlotBits {
    pub start: i64,
    pub kind: Burst,
    pub llr: Vec<f32>,
}

/// Demodulates one block. `x` and `y` are work buffers kept by the caller.
pub(super) fn demod_block(
    buf: &[Complex32],
    h: &[f32],
    x: &mut Vec<Complex32>,
    y: &mut Vec<Complex32>,
) -> (BlockOut, Vec<SlotBits>) {
    let mut res = BlockOut::default();
    let mut infos: Vec<SlotBits> = Vec::new();
    let n = buf.len();
    x.clear();
    x.extend_from_slice(buf);
    // A radio's DC spike on a carrier at the centre pulls the fourth-power frequency estimate off and no slot is
    // found. pi/4-DQPSK has no component at 0 Hz, so the mean of the block is removed.
    if n > 0 {
        let mean = x.iter().sum::<Complex32>() / n as f32;
        for v in x.iter_mut() {
            *v -= mean;
        }
    }
    filter(x, h, y);
    let f1 = freq_estimate(y);
    mix(x, f1);
    filter(x, h, y);
    let f2 = freq_estimate(y);
    mix(x, f2);
    filter(x, h, y);
    res.cfo_hz = f1 + f2;
    let mut dd = vec![Complex32::new(0.0, 0.0); n];
    for i in SPS..n {
        dd[i] = y[i] * y[i - SPS].conj();
    }
    let s0: i64 = 32;
    let avail = n as i64 - s0 - SLOT_SAMPLES as i64 - 160 * SPS as i64;
    if avail < SLOT_SAMPLES as i64 {
        return (res, infos);
    }
    let m = (avail / SLOT_SAMPLES as i64).min(24);
    let mut fold = vec![0f32; SLOT_SAMPLES];
    for k in 0..m {
        for (ph, f) in fold.iter_mut().enumerate() {
            *f += fit_slot(&dd, s0 + k * SLOT_SAMPLES as i64 + ph as i64).total;
        }
    }
    let phase = (0..SLOT_SAMPLES)
        .max_by(|&a, &b| fold[a].total_cmp(&fold[b]))
        .unwrap_or(0);
    if fold[phase] / (m as f32) < 1.0 {
        return (res, infos);
    }
    res.tetra = true;
    // track the slots; only those starting inside this block (the tail belongs to the next one)
    let mut slots: Vec<(i64, Fit, f32)> = Vec::new();
    let mut s = s0 + phase as i64;
    while s + SLOT_SAMPLES as i64 + 8 < n as i64 {
        let mut best = fit_slot(&dd, s);
        let mut bs = s;
        for d in -3..=3 {
            if d == 0 {
                continue;
            }
            let f = fit_slot(&dd, s + d);
            if f.total > best.total {
                best = f;
                bs = s + d;
            }
        }
        if best.total >= 1.1 {
            s = bs;
        } else {
            best = fit_slot(&dd, s);
        }
        if s < BLOCK as i64 + s0 {
            slots.push((s, best, 0.0));
        }
        s += SLOT_SAMPLES as i64;
    }
    res.slots = slots.len();
    for sl in slots.iter_mut() {
        let a = fit_slot(&dd, sl.0 - 1).total;
        let c = fit_slot(&dd, sl.0 + 1).total;
        let b = sl.1.total;
        let den = a - 2.0 * b + c;
        sl.2 = if den < -1e-6 {
            (0.5 * (a - c) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
    }
    let at = |p: f64| -> Complex32 {
        let i = p.floor() as i64;
        if i < 0 || i + 1 >= n as i64 {
            return Complex32::new(0.0, 0.0);
        }
        let f = (p - i as f64) as f32;
        y[i as usize] * (1.0 - f) + y[i as usize + 1] * f
    };
    const KD0: i64 = -4;
    let mut snr_m = 0.0f64;
    let mut snr_v = 0.0f64;
    let mut snr_n = 0;
    for &(s, fit, mu) in &slots {
        if fit.mid < 0.5 || fit.total < 1.0 {
            continue;
        }
        let mut d = vec![Complex32::new(0.0, 0.0); (SLOT_SYMS as i64 - KD0 + 1) as usize];
        let mut prev = at(s as f64 + 4.0 * (KD0 - 2) as f64 + f64::from(mu));
        for k in KD0..=SLOT_SYMS as i64 {
            let cur = at(s as f64 + 4.0 * (k - 1) as f64 + f64::from(mu));
            d[(k - KD0) as usize] = cur * prev.conj();
            prev = cur;
        }
        let mid = mid_tpl(fit.kind);
        let mut sum = Complex32::new(0.0, 0.0);
        let mut vals = Vec::new();
        for t in [&tpls().q, mid] {
            for (k, e) in t.k.iter().zip(&t.e) {
                let v = d[(k - KD0) as usize] * e;
                sum += v;
                vals.push(v);
            }
        }
        let rot = if sum.norm() > 0.0 {
            sum.conj() / sum.norm()
        } else {
            Complex32::new(1.0, 0.0)
        };
        let mag: f32 = d.iter().map(|v| v.norm()).sum::<f32>() / d.len() as f32;
        let g = if mag > 0.0 { 4.0 / mag } else { 1.0 };
        if fit.total >= 1.4 {
            let mu_v: Complex32 =
                vals.iter().map(|v| v * rot * g).sum::<Complex32>() / vals.len() as f32;
            let var: f32 = vals
                .iter()
                .map(|v| (v * rot * g - mu_v).norm_sqr())
                .sum::<f32>()
                / vals.len() as f32;
            snr_m += f64::from(mu_v.norm_sqr());
            snr_v += f64::from(var);
            snr_n += 1;
        }
        let mut llr = vec![0f32; SLOT_BITS];
        for k in 1..=SLOT_SYMS as i64 {
            let v = d[(k - KD0) as usize] * rot * g;
            llr[(2 * k - 2) as usize] = -v.im;
            llr[(2 * k - 1) as usize] = -v.re;
        }
        infos.push(SlotBits {
            start: s,
            kind: fit.kind,
            llr,
        });
    }
    if snr_n > 0 && snr_v > 0.0 {
        res.snr_db = Some((10.0 * (snr_m / snr_v).log10() + 3.0) as f32);
    }
    (res, infos)
}
