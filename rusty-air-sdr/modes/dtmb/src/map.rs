// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DTMB constellation mapping and max-log soft demapping.

use crate::defs::*;
use rusty_air_sdr_core::Complex32;
use std::sync::OnceLock;

/// `out.len()` symbols from bits (one per byte); the first bit of a symbol is label bit 0. Qam4Nr maps like Qam4.
pub fn map_symbols(m: Mapping, bits: &[u8], out: &mut [Complex32]) {
    let pts = qam_points(m);
    let bps = bits_per_symbol(m);
    for (i, o) in out.iter_mut().enumerate() {
        let mut label = 0;
        for b in 0..bps {
            label |= ((bits[i * bps + b] & 1) as usize) << b;
        }
        *o = pts[label];
    }
}

/// Levels of one axis (unit power) and the label bits of each.
struct Axis {
    bits: usize,
    level: Vec<f32>,
    lab: Vec<u8>,
}

fn axis_of(m: Mapping) -> &'static Axis {
    static A: OnceLock<[Axis; 3]> = OnceLock::new();
    let a = A.get_or_init(|| {
        let mk = |k: usize, lv: &[f64], norm: f64| Axis {
            bits: k + 1,
            level: lv.iter().map(|&v| (v / norm) as f32).collect(),
            lab: (0..lv.len()).map(|i| (i ^ (i >> 1)) as u8).collect(),
        };
        [
            mk(0, &[-4.5, 4.5], 40.5f64.sqrt()),
            mk(1, &[-6.0, -2.0, 2.0, 6.0], 40f64.sqrt()),
            mk(
                2,
                &[-7.0, -5.0, -3.0, -1.0, 1.0, 3.0, 5.0, 7.0],
                42f64.sqrt(),
            ),
        ]
    });
    match m {
        Mapping::Qam16 => &a[1],
        Mapping::Qam64 => &a[2],
        _ => &a[0],
    }
}

#[inline]
fn axis_llr(ax: &Axis, y: f32, inv: f32, llr: &mut [f32]) {
    let mut d = [0f32; 8];
    for (i, &l) in ax.level.iter().enumerate() {
        let e = y - l;
        d[i] = e * e;
    }
    for b in 0..ax.bits {
        let mut d0 = f32::MAX;
        let mut d1 = f32::MAX;
        for (i, &lab) in ax.lab.iter().enumerate() {
            if (lab >> b) & 1 != 0 {
                d1 = d1.min(d[i]);
            } else {
                d0 = d0.min(d[i]);
            }
        }
        llr[b] = (d1 - d0) * inv;
    }
}

/// Max-log demapping of a run of symbols with a noise variance (E|n|^2) each: bits_per_symbol LLRs per symbol in transmit
/// order, positive favours a zero.
pub fn demap_block(m: Mapping, x: &[Complex32], var: &[f32], llr: &mut [f32]) {
    if m == Mapping::Qam32 {
        let pts = qam_points(Mapping::Qam32);
        for (i, (s, &v)) in x.iter().zip(var.iter()).enumerate() {
            let inv = 1.0 / v.max(1e-12);
            let mut d0 = [f32::MAX; 5];
            let mut d1 = [f32::MAX; 5];
            // clamp far points: the LLRs only need the nearest points
            let sr = s.re.clamp(-2.0, 2.0);
            let si = s.im.clamp(-2.0, 2.0);
            for (l, p) in pts.iter().enumerate() {
                let er = sr - p.re;
                let ei = si - p.im;
                let d = er * er + ei * ei;
                for b in 0..5 {
                    if (l >> b) & 1 != 0 {
                        d1[b] = d1[b].min(d);
                    } else {
                        d0[b] = d0[b].min(d);
                    }
                }
            }
            for b in 0..5 {
                llr[i * 5 + b] = (d1[b] - d0[b]) * inv;
            }
        }
        return;
    }
    let t = axis_tables(m);
    let bits = t.bits;
    let n = 2 * bits;
    for (i, (s, &v)) in x.iter().zip(var.iter()).enumerate() {
        let inv = 1.0 / v.max(1e-12);
        let ix = (((s.re + AXIS_RANGE) * t.inv) as i32).clamp(0, AXIS_BINS as i32 - 1) as usize;
        let iy = (((s.im + AXIS_RANGE) * t.inv) as i32).clamp(0, AXIS_BINS as i32 - 1) as usize;
        let o = &mut llr[i * n..i * n + n];
        for b in 0..bits {
            o[b] = t.t[b][ix] * inv;
            o[bits + b] = t.t[b][iy] * inv;
        }
    }
}

const AXIS_BINS: usize = 1024;
const AXIS_RANGE: f32 = 1.6; // levels beyond +-range clamp (unit power constellations reach 1.2)

/// Max-log LLR of every axis bit at unit noise variance, tabulated over the received level.
struct AxisTables {
    bits: usize,
    t: Vec<Vec<f32>>,
    inv: f32,
}

fn axis_tables(m: Mapping) -> &'static AxisTables {
    static T: OnceLock<[AxisTables; 3]> = OnceLock::new();
    let t = T.get_or_init(|| {
        [Mapping::Qam4, Mapping::Qam16, Mapping::Qam64].map(|m| {
            let ax = axis_of(m);
            let inv = AXIS_BINS as f32 / (2.0 * AXIS_RANGE);
            let mut t = vec![vec![0f32; AXIS_BINS]; ax.bits];
            for i in 0..AXIS_BINS {
                let y = (i as f32 + 0.5) / inv - AXIS_RANGE;
                let mut l = [0f32; 3];
                axis_llr(ax, y, 1.0, &mut l);
                for b in 0..ax.bits {
                    t[b][i] = l[b];
                }
            }
            AxisTables {
                bits: ax.bits,
                t,
                inv,
            }
        })
    });
    match m {
        Mapping::Qam16 => &t[1],
        Mapping::Qam64 => &t[2],
        _ => &t[0],
    }
}

/// Mean squared distance of every `stride`-th symbol to the nearest constellation point (decision based noise power).
pub fn decision_error(m: Mapping, x: &[Complex32], stride: usize) -> f64 {
    if x.is_empty() || stride == 0 {
        return 0.0;
    }
    let mut e = 0.0f64;
    let mut cnt = 0usize;
    if m == Mapping::Qam32 {
        let pts = qam_points(m);
        for s in x.iter().step_by(stride * 4) {
            let best = pts
                .iter()
                .map(|p| (s - p).norm_sqr())
                .fold(f32::MAX, f32::min);
            e += best as f64;
            cnt += 1;
        }
        return if cnt > 0 { e / cnt as f64 } else { 0.0 };
    }
    let ax = axis_of(m);
    let step = ax.level[1] - ax.level[0];
    let first = ax.level[0];
    let top = ax.level.len() as i32 - 1;
    let err = |v: f32| {
        let k = (((v - first) / step + 0.5).floor() as i32).clamp(0, top);
        let d = v - (first + k as f32 * step);
        d * d
    };
    for s in x.iter().step_by(stride) {
        e += (err(s.re) + err(s.im)) as f64;
        cnt += 1;
    }
    e / cnt as f64
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn map_demap() {
        for m in [
            Mapping::Qam4,
            Mapping::Qam16,
            Mapping::Qam32,
            Mapping::Qam64,
        ] {
            let bps = bits_per_symbol(m);
            let n = 1usize << bps;
            let bits: Vec<u8> = (0..n)
                .flat_map(|l| (0..bps).map(move |b| ((l >> b) & 1) as u8))
                .collect();
            let mut s = vec![Complex32::new(0.0, 0.0); n];
            map_symbols(m, &bits, &mut s);
            let var = vec![0.01f32; n];
            let mut llr = vec![0f32; n * bps];
            demap_block(m, &s, &var, &mut llr);
            for i in 0..n * bps {
                assert_eq!(llr[i] < 0.0, bits[i] == 1, "{m:?} {i}");
            }
            assert!(decision_error(m, &s, 1) < 1e-9);
        }
    }
}
