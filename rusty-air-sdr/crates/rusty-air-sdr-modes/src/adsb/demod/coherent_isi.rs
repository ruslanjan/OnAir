// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Sequence estimation on the coherent halves (port of the `isi` part of `AdsbDemod::sliceCoherent`,
//! core/src/adsb/adsb_demod.cpp).
//!
//! Along the phase reference every half bit is a real number a_j = gm b_(j-1) + g0 b_j + gp b_(j+1) + noise, where b is 1
//! where a pulse is: the radio's filter spreads each pulse into the half bits next to it. The three taps come from the
//! decisions of the coherent slicer (least squares over the half bits of the frame). A two-state Viterbi over the bits
//! (each bit is 10 or 01) then finds the sequence that fits best. The half bit before the data and the half bit after it
//! are quiet. This is done two times: the second time with the phase reference and the taps from the first sequence.

use super::coherent::C64;

/// The phase reference uses this many pulses on each side of a bit (as the coherent slicer).
const REF_HALF: usize = 16;

fn det3(m: &[[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// The unit phase references (conjugated) of the first `nb` bits, from the pulses of the preamble and of `bits`.
fn references(
    a1: &[C64; 112],
    a0: &[C64; 112],
    pre: &[C64; 4],
    bits: &[bool; 112],
    refs: &mut [C64; 112],
    nb: usize,
) {
    let mut pulses = [C64::default(); 4 + 112];
    pulses[..4].copy_from_slice(pre);
    for k in 0..112 {
        pulses[4 + k] = if bits[k] { a1[k] } else { a0[k] };
    }
    let (mut win, mut lo, mut hi) = (C64::default(), 0usize, 0usize);
    for (k, r) in refs.iter_mut().enumerate().take(nb) {
        let c = 4 + k;
        let wl = c.saturating_sub(REF_HALF);
        let wh = (c + REF_HALF + 1).min(4 + nb).max(wl);
        while hi < wh {
            win += pulses[hi];
            hi += 1;
        }
        while lo < wl {
            win -= pulses[lo];
            lo += 1;
        }
        let rf = win - pulses[c];
        let m = rf.norm();
        *r = if m > 0.0 {
            rf.conj() / m
        } else {
            C64::default()
        };
    }
}

/// The bits of the sequence estimation, or None when the taps cannot be found (the coherent bits stay). `bits` and `refs`
/// are the coherent decisions and their references on entry; they are changed. `sep`: also the bits of the separation
/// from another reply on the air (None when there is no sign of one), with the noise deviation of a half bit.
pub(super) fn estimate(
    a1: &[C64; 112],
    a0: &[C64; 112],
    pre: &[C64; 4],
    bits: &mut [bool; 112],
    refs: &mut [C64; 112],
    nb: usize,
    mut sep: Option<(&mut Option<[bool; 112]>, f64)>,
) -> Option<[bool; 112]> {
    let sq = |e: f64| e * e;
    let mut done = false;
    for iter in 0..2 {
        if iter > 0 {
            references(a1, a0, pre, bits, refs, nb);
        }
        let mut a = [0.0f64; 224];
        // b[j + 1] = pulse in half bit j; b[0] and b[2 nb + 1] are quiet
        let mut b = [0.0f64; 226];
        for k in 0..nb {
            a[2 * k] = (a1[k] * refs[k]).re;
            a[2 * k + 1] = (a0[k] * refs[k]).re;
            let v = if bits[k] { 1.0 } else { 0.0 };
            b[2 * k + 1] = v;
            b[2 * k + 2] = 1.0 - v;
        }
        b[0] = 0.0;
        b[2 * nb + 1] = 0.0;
        let mut m = [[0.0f64; 3]; 3];
        let mut v = [0.0f64; 3];
        for j in 0..2 * nb {
            let u = [b[j], b[j + 1], b[j + 2]];
            for p in 0..3 {
                v[p] += u[p] * a[j];
                for q in 0..3 {
                    m[p][q] += u[p] * u[q];
                }
            }
        }
        // the 3 x 3 system by Cramer's rule
        let d = det3(&m);
        if d.abs().partial_cmp(&(1e-9 * m[1][1].powi(3))) != Some(std::cmp::Ordering::Greater) {
            return done.then_some(*bits);
        }
        let mut g = [0.0f64; 3];
        for (p, gp) in g.iter_mut().enumerate() {
            let mut t = m;
            for i in 0..3 {
                t[i][p] = v[i];
            }
            *gp = det3(&t) / d;
        }
        let (gm, g0, gp) = (g[0], g[1], g[2]);
        if g0.is_nan() || g0 <= 0.0 || gm.abs() > g0 || gp.abs() > g0 {
            return done.then_some(*bits);
        }
        let seq = viterbi(nb, [gm, g0, gp], |j, model| sq(a[j] - model));
        bits[..nb].copy_from_slice(&seq[..nb]);
        if iter == 1
            && let Some((sep, sn)) = sep.as_mut()
        {
            **sep = separate(a1, a0, refs, bits, [gm, g0, gp], nb, *sn);
        }
        done = true;
    }
    Some(*bits)
}

/// Viterbi over the first `nb` bits, state = the previous bit. From bit k-1 = s to bit k = t two half bits are settled: the
/// second half of bit k-1 (pulse 1-s, left neighbour s, right neighbour t) and the first half of bit k (pulse t, left
/// neighbour 1-s, right neighbour 1-t). The last half bit (right neighbour quiet) is added at the end. `cost(j, model)` is
/// the cost of half bit j when the taps `g` (gm, g0, gp) give `model` for it.
fn viterbi(nb: usize, g: [f64; 3], cost: impl Fn(usize, f64) -> f64) -> [bool; 112] {
    let [gm, g0, gp] = g;
    let f = |x: bool| if x { 1.0 } else { 0.0 };
    let mut acc = [0.0f64; 2];
    let mut from = [[false; 2]; 112];
    for t in [false, true] {
        acc[t as usize] = cost(0, g0 * f(t) + gp * (1.0 - f(t)));
    }
    for (k, fr) in from.iter_mut().enumerate().take(nb).skip(1) {
        let mut nc = [f64::MAX; 2];
        for t in [false, true] {
            for s in [false, true] {
                let (fs, ft) = (f(s), f(t));
                let c = acc[s as usize]
                    + cost(2 * k - 1, gm * fs + g0 * (1.0 - fs) + gp * ft)
                    + cost(2 * k, gm * (1.0 - fs) + g0 * ft + gp * (1.0 - ft));
                if c < nc[t as usize] {
                    nc[t as usize] = c;
                    fr[t as usize] = s;
                }
            }
        }
        acc = nc;
    }
    for s in [false, true] {
        acc[s as usize] += cost(2 * nb - 1, gm * f(s) + g0 * (1.0 - f(s)));
    }
    let mut bits = [false; 112];
    let mut s = acc[1] < acc[0];
    for k in (0..nb).rev() {
        bits[k] = s;
        s = from[k][s as usize];
    }
    bits
}

/// Separation from another reply on the air (port of the `sep` part of `sliceCoherent`). What is left of every half bit
/// after the frame's own model (the taps along its phase reference) is noise or a piece of the other reply, whose level is
/// about the same all through (beta: the median of the residuals well above the noise). The cost of a half bit is its
/// residual power up to a small fixed amount, flat (the other reply can be there) up to 1.25 beta, and growing again
/// after that: a wrong decision leaves the whole pulse of this frame in the residual, which the level of the other reply
/// does not explain. This does not depend on the phase between the two replies. None when nothing else is on the air.
fn separate(
    a1: &[C64; 112],
    a0: &[C64; 112],
    refs: &[C64; 112],
    bits: &[bool; 112],
    g: [f64; 3],
    nb: usize,
    sn: f64,
) -> Option<[bool; 112]> {
    let [gm, g0, gp] = g;
    let mut cz = [C64::default(); 224];
    let mut b = [0.0f64; 226];
    for k in 0..nb {
        cz[2 * k] = a1[k] * refs[k];
        cz[2 * k + 1] = a0[k] * refs[k];
        b[2 * k + 1] = if bits[k] { 1.0 } else { 0.0 };
        b[2 * k + 2] = 1.0 - b[2 * k + 1];
    }
    let mut mags: Vec<f64> = (0..2 * nb)
        .map(|j| (cz[j] - (gm * b[j] + g0 * b[j + 1] + gp * b[j + 2])).norm())
        .filter(|&m| m > 4.0 * sn)
        .collect();
    if mags.len() < 6 {
        return None;
    }
    let mid = mags.len() / 2;
    let beta = 1.25 * *mags.select_nth_unstable_by(mid, f64::total_cmp).1;
    let flat = 0.15 * beta * beta;
    let seq = viterbi(nb, g, |j, model| {
        let m = (cz[j] - model).norm();
        (m * m).min(
            flat + if m > beta {
                (m - beta) * (m - beta)
            } else {
                0.0
            },
        )
    });
    let mut out = *bits;
    out[..nb].copy_from_slice(&seq[..nb]);
    Some(out)
}
