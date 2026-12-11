// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA demodulator for one block of samples (after core/src/tetra/tetra_rx.cpp, `decodeCarrier`): the block is
//! matched-filtered, its frequency error measured from the fourth power of the one-symbol differential and removed, the
//! slot grid found by folding the training sequence scores over the slot length, and the timing of every slot taken
//! from the scores of the slots around it. What is left of the frequency error is then measured from the symbols
//! themselves. Every slot gives two sets of soft bits: from its symbols against a phase reference (`coherent`, which
//! also tells the burst type: synchronisation burst, normal burst with one or two blocks) and from the differential
//! symbols, which need no reference.

use super::coherent::{Coherent, SlotSyms, step_index};
use super::phy::{
    FREQ_CORR, RATE, SLOT_BITS, SLOT_SAMPLES, SLOT_SYMS, SPS, SYM_RATE, TRAIN_N, TRAIN_P, TRAIN_Q,
    TRAIN_Y, dibit_phase,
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
    /// The steps as the coherent detector numbers them.
    t: Vec<i8>,
}

fn make_tpl(bits: &[u8], first: i64) -> Tpl {
    let mut t = Tpl {
        k: Vec::new(),
        e: Vec::new(),
        t: Vec::new(),
    };
    for i in 0..bits.len() / 2 {
        let ph = dibit_phase(bits[2 * i], bits[2 * i + 1]) as f32 * PI / 4.0;
        t.k.push(first + i as i64);
        t.e.push(Complex32::new(ph.cos(), -ph.sin()));
        t.t.push(step_index(bits[2 * i], bits[2 * i + 1]));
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
        kind: best.1,
    }
}

/// The steps of a slot and its neighbours (`GUARD` symbols on each side) that are known for a burst type: the
/// training sequences at both ends and in the middle, and the frequency correction field of a synchronisation burst.
fn known_steps(b: Burst) -> &'static [i8] {
    static T: OnceLock<[Vec<i8>; 3]> = OnceLock::new();
    let all = T.get_or_init(|| {
        [Burst::Sync, Burst::Full, Burst::Half].map(|b| {
            let mut v = vec![-1i8; (SLOT_SYMS as i64 + 2 * GUARD + 1) as usize];
            let q = &tpls().q;
            let mid = mid_tpl(b);
            for (k, t) in q.k.iter().zip(&q.t).chain(mid.k.iter().zip(&mid.t)) {
                v[(k + GUARD) as usize] = *t;
            }
            for (k, t) in q.k.iter().zip(&q.t) {
                v[(k + SLOT_SYMS as i64 + GUARD) as usize] = *t;
            }
            if b == Burst::Sync {
                // bits 14 to 93 of the burst: the steps into the symbols 8 to 47
                for (i, c) in FREQ_CORR.chunks(2).enumerate() {
                    v[(8 + i as i64 + GUARD) as usize] = step_index(c[0], c[1]);
                }
            }
            v
        })
    });
    match b {
        Burst::Sync => &all[0],
        Burst::Full => &all[1],
        Burst::Half => &all[2],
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

/// Half widths in symbols of the windows of the phase reference: of the fourth-power pass and of the pass with the
/// decided phases taken off. Longer ones win a little in white noise and lose in fast fading.
const REF_FOURTH: usize = 32;
const REF_DECIDED: usize = 16;

/// What a block of samples gave.
#[derive(Default)]
pub(super) struct BlockOut {
    pub tetra: bool,
    pub cfo_hz: f64,
    pub slots: usize,
    pub snr_db: Option<f32>,
    /// The block was read mirrored (`cfo_hz` is of the signal as received all the same).
    pub mirrored: bool,
}

/// One slot of a block: its first sample in the block, the burst type and the 510 soft bits (> 0 is a 1) of the
/// coherent detector (`llr`) and of the differential one (`alt`), which holds where the phase turns too fast for a
/// reference.
pub(super) struct SlotBits {
    pub start: i64,
    pub kind: Burst,
    pub llr: Vec<f32>,
    pub alt: Vec<f32>,
    /// The symbols against their phase reference, for the iterative decoder.
    pub syms: SlotSyms,
}

/// Symbols of the neighbour slots that the coherent detector sees on each side of a slot.
pub(super) const GUARD: i64 = 24;

/// The training sequence scores folded over the slot length: the best sample of the slot and its score.
fn fold_peak(dd: &[Complex32], s0: i64, m: i64) -> (usize, f32) {
    let mut fold = vec![0f32; SLOT_SAMPLES];
    for k in 0..m {
        for (ph, f) in fold.iter_mut().enumerate() {
            *f += fit_slot(dd, s0 + k * SLOT_SAMPLES as i64 + ph as i64).total;
        }
    }
    let phase = (0..SLOT_SAMPLES)
        .max_by(|&a, &b| fold[a].total_cmp(&fold[b]))
        .unwrap_or(0);
    (phase, fold[phase])
}

/// How much better the training sequences must fit the mirrored spectrum than the spectrum as it is read now before
/// the reading is turned (noise fits both alike).
const MIRROR_WIN: f32 = 1.3;

/// Demodulates one block. `x` and `y` are work buffers kept by the caller. `mirrored`: the spectrum is read mirrored
/// (I and Q swapped by the radio or in a recording, which turns every phase step of pi/4-DQPSK round); the block turns
/// the reading when its training sequences fit the other way round clearly better.
pub(super) fn demod_block(
    buf: &[Complex32],
    h: &[f32],
    x: &mut Vec<Complex32>,
    y: &mut Vec<Complex32>,
    coh: &mut Coherent,
    mirrored: &mut bool,
) -> (BlockOut, Vec<SlotBits>) {
    let mut res = BlockOut::default();
    let mut infos: Vec<SlotBits> = Vec::new();
    let n = buf.len();
    x.clear();
    if *mirrored {
        x.extend(buf.iter().map(|v| v.conj()));
    } else {
        x.extend_from_slice(buf);
    }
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
    let (mut phase, mut peak) = fold_peak(&dd, s0, m);
    let flipped: Vec<Complex32> = dd.iter().map(|v| v.conj()).collect();
    let (phase2, peak2) = fold_peak(&flipped, s0, m);
    if peak2 > peak * MIRROR_WIN && peak2 / (m as f32) >= 1.0 {
        // the filters are real: the filtered mirrored block is the mirrored filtered one
        *mirrored = !*mirrored;
        dd = flipped;
        y.iter_mut().for_each(|v| *v = v.conj());
        res.cfo_hz = -res.cfo_hz;
        (phase, peak) = (phase2, peak2);
    }
    res.mirrored = *mirrored;
    if peak / (m as f32) < 1.0 {
        return (res, infos);
    }
    res.tetra = true;
    // The timing of every slot: the training sequence scores at a few samples around the grid, summed over the
    // slots near it (one slot's scores are too noisy near the decoding limit, and the timing of a continuous
    // downlink moves by a fraction of a sample per slot at most). Only the slots that start inside this block are
    // kept (the tail belongs to the next one).
    const REACH: i64 = 5;
    const NEAR: usize = 6;
    const W: usize = (2 * REACH + 1) as usize;
    let mut scores: Vec<[f32; W]> = Vec::new();
    let mut s = s0 + phase as i64;
    while s + SLOT_SAMPLES as i64 + 8 < n as i64 {
        let mut row = [0f32; W];
        for (d, v) in row.iter_mut().enumerate() {
            *v = fit_slot(&dd, s + d as i64 - REACH).total;
        }
        scores.push(row);
        s += SLOT_SAMPLES as i64;
    }
    let mut slots: Vec<(i64, Fit, f32)> = Vec::new();
    for k in 0..scores.len() {
        let (lo, hi) = (k.saturating_sub(NEAR), (k + NEAR + 1).min(scores.len()));
        let mut sum = [0f32; W];
        for row in &scores[lo..hi] {
            for (a, b) in sum.iter_mut().zip(row) {
                *a += b;
            }
        }
        let d = (0..W)
            .max_by(|&a, &b| sum[a].total_cmp(&sum[b]))
            .unwrap_or(REACH as usize);
        let mut mu = 0.0;
        if d > 0 && d + 1 < W {
            let den = sum[d - 1] - 2.0 * sum[d] + sum[d + 1];
            if den < -1e-6 {
                mu = (0.5 * (sum[d - 1] - sum[d + 1]) / den).clamp(-0.5, 0.5);
            }
        }
        let s = s0 + phase as i64 + (k * SLOT_SAMPLES) as i64 + d as i64 - REACH;
        // a stretch without the slot rhythm (the carrier went away inside the block) is left out
        if s < BLOCK as i64 + s0 && sum[d] / (hi - lo) as f32 >= 1.0 {
            slots.push((s, fit_slot(&dd, s), mu));
        }
    }
    res.slots = slots.len();
    let at = |p: f64| -> Complex32 {
        let i = p.floor() as i64;
        if i < 0 || i + 1 >= n as i64 {
            return Complex32::new(0.0, 0.0);
        }
        let f = (p - i as f64) as f32;
        y[i as usize] * (1.0 - f) + y[i as usize + 1] * f
    };
    // What is left of the frequency error (the estimate above is from products of two noisy samples and is tens
    // of Hz off near the decoding limit): from the fourth power of the symbols themselves, now that their timing is
    // known, compared 4 and 32 symbols apart. In radians per symbol.
    let mut lag = [Complex32::new(0.0, 0.0); 2];
    let mut q: Vec<Complex32> = Vec::new();
    for &(s, _, mu) in &slots {
        q.clear();
        for k in 0..=SLOT_SYMS as i64 {
            let v = at(s as f64 + 4.0 * (k - 1) as f64 + f64::from(mu));
            let v2 = v * v;
            q.push(v2 * v2 / (v.norm_sqr() * v.norm() + 1e-20));
        }
        for (c, l) in lag.iter_mut().zip([4usize, 32]) {
            for i in l..q.len() {
                *c += q[i] * q[i - l].conj();
            }
        }
    }
    let coarse = lag[0].arg() / 16.0;
    let fine = lag[1].arg();
    let turn = 2.0 * PI;
    let step = (fine + turn * ((128.0 * coarse - fine) / turn).round()) / 128.0;
    res.cfo_hz += f64::from(step) * SYM_RATE / (2.0 * std::f64::consts::PI);
    const KD0: i64 = -4;
    let mut sym: Vec<Complex32> = Vec::new();
    let mut snr_sum = 0.0f64;
    for &(s, fit, mu) in &slots {
        let mut d = vec![Complex32::new(0.0, 0.0); (SLOT_SYMS as i64 - KD0 + 1) as usize];
        let mut prev = at(s as f64 + 4.0 * (KD0 - 2) as f64 + f64::from(mu));
        for k in KD0..=SLOT_SYMS as i64 {
            let cur = at(s as f64 + 4.0 * (k - 1) as f64 + f64::from(mu));
            d[(k - KD0) as usize] = cur * prev.conj();
            prev = cur;
        }
        let mid = mid_tpl(fit.kind);
        let mut sum = Complex32::new(0.0, 0.0);
        for t in [&tpls().q, mid] {
            for (k, e) in t.k.iter().zip(&t.e) {
                let v = d[(k - KD0) as usize] * e;
                sum += v;
            }
        }
        let rot = if sum.norm() > 0.0 {
            sum.conj() / sum.norm()
        } else {
            Complex32::new(1.0, 0.0)
        };
        let mag: f32 = d.iter().map(|v| v.norm()).sum::<f32>() / d.len() as f32;
        let g = if mag > 0.0 { 4.0 / mag } else { 1.0 };
        let mut llr = vec![0f32; SLOT_BITS];
        for k in 1..=SLOT_SYMS as i64 {
            let v = d[(k - KD0) as usize] * rot * g;
            llr[(2 * k - 2) as usize] = -v.im;
            llr[(2 * k - 1) as usize] = -v.re;
        }
        // the same symbols once more, against a phase reference
        sym.clear();
        for k in -GUARD..=SLOT_SYMS as i64 + GUARD {
            let p = s as f64 + 4.0 * (k - 1) as f64 + f64::from(mu);
            let a = -(f64::from(step) * p / SPS as f64) as f32;
            sym.push(at(p) * Complex32::new(a.cos(), a.sin()));
        }
        let mut syms = SlotSyms::default();
        coh.reference(
            &sym,
            known_steps(fit.kind),
            REF_FOURTH,
            REF_DECIDED,
            &mut syms,
        );
        // The burst type once more, from all its known symbols against the reference: the training sequence scores
        // above are from products of two noisy samples each.
        let mut kind = fit.kind;
        let mut best = f32::MIN;
        for b in [Burst::Full, Burst::Half, Burst::Sync] {
            let e = coh.evidence(&syms.z, known_steps(b));
            if e > best {
                best = e;
                kind = b;
            }
        }
        syms.known.clear();
        syms.known.extend_from_slice(known_steps(kind));
        let mut coh_llr = vec![0f32; SLOT_BITS];
        coh.soft_bits(&syms, None, (1 + GUARD) as usize, &mut coh_llr);
        snr_sum += f64::from(syms.snr);
        infos.push(SlotBits {
            start: s,
            kind,
            llr: coh_llr,
            alt: llr,
            syms,
        });
    }
    // the symbols' power over the noise in them, as the power over the noise in the 25 kHz channel
    if !infos.is_empty() && snr_sum > 0.0 {
        let per_symbol = snr_sum / infos.len() as f64;
        res.snr_db = Some((10.0 * (per_symbol * SYM_RATE / 25_000.0).log10()) as f32);
    }
    if *mirrored {
        res.cfo_hz = -res.cfo_hz;
    }
    (res, infos)
}
