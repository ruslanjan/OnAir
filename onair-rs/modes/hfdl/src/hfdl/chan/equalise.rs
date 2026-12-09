// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// One HFDL channel (C++ `hfdl_rx.cpp`): mixed to 0 Hz, a third-order CIC to 28.8 kHz, a 3.4 kHz low-pass to
// 7200 Hz (4 samples a symbol), the root raised cosine matched filter (roll-off 0.35). Then the preamble search over
// A1 + A2 with nine trial frequency offsets in 8-symbol chunks, the fine frequency (+-250 Hz) and timing, the rate from
// M1, and the burst decoded three ways until the PDU's check sequences come out right: a decision feedback equaliser
// (12 + 12 feed-forward taps half a symbol apart, 6 feedback taps, normalised LMS), a gain and phase tracker alone, and
// known symbols only (gain from the probes, interpolated, with a timing drift fit) for weak signals.

use super::*;

/// Modes 0 and 1: decision feedback equaliser (or without its taps adapting: the gain and phase tracker alone).
/// Fills the derotated data symbols and the error on each probe; returns the mean error on the known symbols.
pub(super) fn equalise(
    u: &[C],
    uoff: usize,
    h: C,
    eq_on: bool,
    bps: usize,
    blocks: usize,
    pre: &[i8; PRE_LEN],
    scr: &[i8],
    data: &mut [C],
    probe_err: &mut [f64],
) -> f64 {
    let nf = 2 * KL + 1;
    let mut w = vec![C::default(); nf];
    let mut b = [C::default(); NB];
    let mut dp = [C::default(); NB];
    w[KL] = h.conj() / (h.norm_sqr() + 1e-30);
    let mut theta = 0f32;
    let mut err_known = 0f64;
    let mut n_known = 0usize;
    let run = |i: usize,
               known: Option<C>,
               mu: f32,
               di: usize,
               w: &mut Vec<C>,
               b: &mut [C; NB],
               dp: &mut [C; NB],
               theta: &mut f32,
               ek: &mut f64,
               nk: &mut usize|
     -> C {
        let v = &u[uoff + 2 * i - KL..uoff + 2 * i - KL + nf];
        let mut yv = C::default();
        let mut nrm = 1e-9f32;
        for q in 0..nf {
            yv += w[q] * v[q];
            nrm += v[q].norm_sqr();
        }
        for q in 0..NB {
            yv += b[q] * dp[q];
            nrm += dp[q].norm_sqr();
        }
        let rr = C::from_polar(1.0, -*theta);
        let z = yv * rr;
        let d = match known {
            Some(r) => r,
            None => {
                let sg = scr[di] as f32;
                psk(bps, decide(bps, z * sg)) * sg
            }
        };
        let e = d - z;
        if known.is_some() {
            *ek += e.norm_sqr() as f64;
            *nk += 1;
        }
        let ee = e * rr.conj();
        let g = mu / nrm;
        if eq_on {
            for q in 0..nf {
                w[q] += ee * v[q].conj() * g;
            }
            for q in 0..NB {
                b[q] += ee * dp[q].conj() * g;
            }
        }
        *theta += 0.03 * (z * d.conj()).im / (d.norm_sqr() + 1e-9);
        for q in (1..NB).rev() {
            dp[q] = dp[q - 1];
        }
        dp[0] = d;
        z
    };
    for pass in 0..2 {
        dp = [C::default(); NB];
        theta = 0.0;
        err_known = 0.0;
        n_known = 0;
        for i in 0..PRE_LEN {
            run(
                i,
                Some(C::new(pre[i] as f32, 0.0)),
                if pass == 0 { 0.25 } else { 0.1 },
                0,
                &mut w,
                &mut b,
                &mut dp,
                &mut theta,
                &mut err_known,
                &mut n_known,
            );
        }
    }
    let pre_err = err_known / n_known.max(1) as f64;
    err_known = 0.0;
    n_known = 0;
    probe_err[0] = pre_err;
    let mut i = PRE_LEN;
    let mut di = 0;
    for blk in 0..blocks {
        for _ in 0..DATA_LEN {
            data[di] = run(
                i,
                None,
                0.15,
                di,
                &mut w,
                &mut b,
                &mut dp,
                &mut theta,
                &mut err_known,
                &mut n_known,
            ) * scr[di] as f32;
            i += 1;
            di += 1;
        }
        let (e0, n0) = (err_known, n_known);
        for q in 0..T_LEN {
            run(
                i,
                Some(C::new(phy::T[q] as f32, 0.0)),
                0.5,
                0,
                &mut w,
                &mut b,
                &mut dp,
                &mut theta,
                &mut err_known,
                &mut n_known,
            );
            i += 1;
        }
        probe_err[blk + 1] = (err_known - e0) / (n_known - n0).max(1) as f64;
    }
    (err_known / n_known.max(1) as f64).max(1e-4)
}

/// Mode 2: known symbols only. The gain from the last training blocks and every probe, interpolated across the data;
/// before that the symbol timing over the burst from the probes (offset and drift), the symbols taken again.
pub(super) fn known_only(
    u: &mut [C],
    uoff: usize,
    t0: f64,
    bf: f64,
    x: &[C],
    x_base: i64,
    m1: usize,
    data: &mut [C],
    probe_err: &mut [f64],
    scr: &[i8],
) -> f64 {
    let r = phy::rate(m1 as i32);
    let nb = r.blocks as usize;
    let pre = preamble(m1);
    let (mut sw, mut sx, mut sy, mut sxx, mut sxy) = (0f64, 0f64, 0f64, 0f64, 0f64);
    for b2 in 0..nb {
        let i0 = PRE_LEN + b2 * BLOCK_LEN + DATA_LEN;
        let mut c = [0f64; 3];
        for (k, d) in [-1i64, 0, 1].iter().enumerate() {
            let mut a = C::default();
            for q in 0..T_LEN {
                a += u[(uoff as i64 + 2 * (i0 + q) as i64 + d) as usize] * phy::T[q] as f32;
            }
            c[k] = a.norm() as f64;
        }
        let den = c[0] - 2.0 * c[1] + c[2];
        if den >= 0.0 || c[1] < c[0] || c[1] < c[2] {
            continue;
        }
        let tau = 0.25 * (c[0] - c[2]) / den;
        let wgt = c[1] * c[1];
        let xx = i0 as f64 + 0.5 * T_LEN as f64;
        sw += wgt;
        sx += wgt * xx;
        sy += wgt * tau;
        sxx += wgt * xx * xx;
        sxy += wgt * xx * tau;
    }
    let dd = sw * sxx - sx * sx;
    if sw > 0.0 && dd > 1e-9 * sw * sw {
        let slope = (sw * sxy - sx * sy) / dd;
        let off = (sy - slope * sx) / sw;
        if slope.abs() < 4e-4 && off.abs() < 0.5 {
            for m in 0..u.len() {
                let si = (m as f64 - uoff as f64) / 2.0;
                u[m] = cubic_at(x, t0 + (si + off + slope * si) * SPS as f64 - x_base as f64)
                    * C::from_polar(1.0, (-2.0 * PI * bf * si / BAUD) as f32);
            }
        }
    }
    let at = |i: usize| u[uoff + 2 * i];
    let mut g = vec![C::default(); nb + 1];
    let mut ctr = vec![0f64; nb + 1];
    {
        let i0 = PRE_LEN - TRAIN * T_LEN;
        let mut a = C::default();
        for i in i0..PRE_LEN {
            a += at(i) * pre[i] as f32;
        }
        g[0] = a / (PRE_LEN - i0) as f32;
        ctr[0] = 0.5 * (i0 + PRE_LEN) as f64;
    }
    for b2 in 0..nb {
        let i0 = PRE_LEN + b2 * BLOCK_LEN + DATA_LEN;
        let mut a = C::default();
        for q in 0..T_LEN {
            a += at(i0 + q) * phy::T[q] as f32;
        }
        g[b2 + 1] = a / T_LEN as f32;
        ctr[b2 + 1] = i0 as f64 + 0.5 * T_LEN as f64;
    }
    let gain_at = |i: f64| {
        let mut k = 0;
        while k + 2 < g.len() && i > ctr[k + 1] {
            k += 1;
        }
        let f = ((i - ctr[k]) / (ctr[k + 1] - ctr[k])) as f32;
        g[k] * (1.0 - f) + g[k + 1] * f
    };
    let (mut e_all, mut n_all) = (0f64, 0usize);
    let mut di = 0;
    for b2 in 0..nb {
        let i0 = PRE_LEN + b2 * BLOCK_LEN;
        for q in 0..DATA_LEN {
            let gi = gain_at((i0 + q) as f64);
            data[di] = at(i0 + q) * gi.conj() / (gi.norm_sqr() + 1e-12) * scr[di] as f32;
            di += 1;
        }
        let mut e = 0f64;
        for q in 0..T_LEN {
            let gi = gain_at((i0 + DATA_LEN + q) as f64);
            let z = at(i0 + DATA_LEN + q) * gi.conj() / (gi.norm_sqr() + 1e-12);
            e += (z - C::new(phy::T[q] as f32, 0.0)).norm_sqr() as f64;
        }
        probe_err[b2 + 1] = e / T_LEN as f64;
        e_all += e;
        n_all += T_LEN;
    }
    probe_err[0] = if probe_err.len() > 1 {
        probe_err[1]
    } else {
        1.0
    };
    (e_all / n_all.max(1) as f64).max(1e-4)
}
