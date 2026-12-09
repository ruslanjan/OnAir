// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Slot extraction, pilot tracking and the header decoder.

use super::*;

pub(super) fn interp(x: &[Complex32], pos: f64) -> Complex32 {
    if !pos.is_finite() {
        return Complex32::new(0.0, 0.0);
    }
    let i = pos.floor() as i64;
    let f = (pos - i as f64) as f32;
    if i < 1 || i + 2 >= x.len() as i64 {
        return Complex32::new(0.0, 0.0);
    }
    let i = i as usize;
    let (a, b, c, d) = (x[i - 1], x[i], x[i + 1], x[i + 2]);
    let w0 = -f * (f - 1.0) * (f - 2.0) / 6.0;
    let w1 = (f + 1.0) * (f - 1.0) * (f - 2.0) / 2.0;
    let w2 = -(f + 1.0) * f * (f - 2.0) / 2.0;
    let w3 = (f + 1.0) * f * (f - 1.0) / 6.0;
    a * w0 + b * w1 + c * w2 + d * w3
}

#[derive(Default)]
pub(super) struct Tracked {
    pub(super) y: Vec<Complex32>,
    pub(super) nv_norm: f64,
    pub(super) esn0: f64,
    pub(super) cfo_res_hz: f64,
}

pub(super) fn track_pilots(mut r: Vec<Complex32>, seg_pilots: usize) -> Tracked {
    let mut t = Tracked {
        nv_norm: 1.0,
        ..Tracked::default()
    };
    let n_slots = r.len();
    let n_p = n_slots / PILOT_PERIOD;
    if n_p < 8 {
        t.y = r;
        return t;
    }
    let refresh = |r: &[Complex32]| -> Vec<Complex32> {
        (0..n_p)
            .map(|i| r[i * PILOT_PERIOD + PILOT_GROUP] * pilot_sign(i))
            .collect()
    };
    let mut z = refresh(&r);
    for iter in 0..2 {
        let s = (seg_pilots >> iter).min(n_p / 3).max(4);
        let n_seg = n_p / s;
        if n_seg < 2 {
            break;
        }
        let c: Vec<Complex32> = (0..n_seg)
            .map(|k| z[k * s..k * s + s].iter().sum())
            .collect();
        let acc: Complex32 = (0..n_seg - 1).map(|k| c[k + 1] * c[k].conj()).sum();
        let f_per_slot = f64::from(acc.arg()) / (2.0 * PI * (s * PILOT_PERIOD) as f64);
        t.cfo_res_hz += f_per_slot * SYM_RATE;
        for (k, v) in r.iter_mut().enumerate() {
            let ph = -2.0 * PI * f_per_slot * k as f64;
            *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
        }
        z = refresh(&r);
    }
    let smooth = |w: usize| -> Vec<Complex32> {
        let mut pre = vec![Complex32::new(0.0, 0.0); n_p + 1];
        for i in 0..n_p {
            pre[i + 1] = pre[i] + z[i];
        }
        (0..n_p)
            .map(|i| {
                let lo = i.saturating_sub(w / 2);
                let hi = (i + w / 2 + 1).min(n_p);
                (pre[hi] - pre[lo]) / (hi - lo) as f32
            })
            .collect()
    };
    let stats = |h: &[Complex32]| {
        let (mut pw, mut nv) = (0f64, 0f64);
        for i in 0..n_p {
            pw += f64::from(h[i].norm_sqr());
            nv += f64::from((z[i] - h[i]).norm_sqr());
        }
        (pw / n_p as f64, nv / n_p as f64)
    };
    let h = smooth(257.min(n_p));
    let (pw, nv) = stats(&h);
    let snr_p = pw / nv.max(1e-9);
    let w = ((30.0 / snr_p.max(1e-3)).round().min(1e6) as usize | 1)
        .clamp(5, 401)
        .min(n_p | 1);
    let h = smooth(w);
    let (pw, nv) = stats(&h);
    let nv = nv * (w as f64 / (w as f64 - 1.0).max(1.0));
    t.esn0 = pw / nv.max(1e-9);
    t.nv_norm = nv / pw.max(1e-12);
    t.y = (0..n_slots)
        .map(|k| {
            let fi = (k as f64 - PILOT_GROUP as f64) / PILOT_PERIOD as f64;
            let mut i0 = fi.floor() as i64;
            let mut a = fi - i0 as f64;
            let mut i1 = i0 + 1;
            if i0 < 0 {
                i0 = 0;
                i1 = 0;
                a = 0.0;
            }
            if i1 >= n_p as i64 {
                i1 = n_p as i64 - 1;
                i0 = i0.min(i1);
                a = 0.0;
            }
            let g = h[i0 as usize] * (1.0 - a) as f32 + h[i1 as usize] * a as f32;
            r[k] / if g.norm() > 1e-9 {
                g
            } else {
                Complex32::new(1e-9, 0.0)
            }
        })
        .collect();
    t
}

pub(super) fn data_of(y: &[Complex32]) -> Vec<Complex32> {
    y.iter()
        .enumerate()
        .filter(|(k, _)| !is_pilot_slot(*k))
        .map(|(_, v)| *v)
        .collect()
}

pub(super) fn matched_filter(x: &[Complex32], lo: i64, hi: i64) -> Vec<Complex32> {
    let taps = rrc_taps();
    let half = (taps.len() - 1) / 2;
    let mut mf = vec![Complex32::new(0.0, 0.0); x.len()];
    let lo = lo.max(half as i64) as usize;
    let hi = hi.min(x.len() as i64 - half as i64 - 1);
    if hi < lo as i64 {
        return mf;
    }
    for n in lo..=hi as usize {
        let p = &x[n - half..n - half + taps.len()];
        let mut acc = Complex32::new(0.0, 0.0);
        for (v, &t) in p.iter().zip(taps) {
            acc += v * t;
        }
        mf[n] = acc;
    }
    mf
}

pub(super) fn extract_slots(mf: &[Complex32], s1: f64, ratio: f64, n: usize) -> Vec<Complex32> {
    let base = s1 + (2.0 * SWEEP_SAMPLES as f64 + GUARD_SAMPLES as f64) * ratio;
    (0..n)
        .map(|k| interp(mf, base + (k * SPS) as f64 * ratio))
        .collect()
}

pub(super) fn decode_header(y: &[Complex32], nv_norm: f64) -> Option<Header> {
    let d = data_of(y);
    if d.len() < HEADER_DATA_SYMS {
        return None;
    }
    let dm = Demapper::new(Mod::Bpsk);
    let mut acc = vec![0f32; HEADER_CODED_BITS];
    let mut llr = Vec::new();
    for c in 0..HEADER_REPEAT {
        dm.demap(
            &d[c * HEADER_CODED_BITS..(c + 1) * HEADER_CODED_BITS],
            nv_norm as f32,
            &mut llr,
        );
        let pn = scramble(0x4000 + c as u32, HEADER_CODED_BITS);
        for i in 0..HEADER_CODED_BITS {
            acc[i] += if pn[i] != 0 { -llr[i] } else { llr[i] };
        }
    }
    parse_header_bits(&kris::viterbi(1, &acc, true))
}
