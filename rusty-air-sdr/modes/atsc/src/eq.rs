// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The channel equaliser of a field, solved by least squares:
//! `y[t] = sum_k ff[k] r[t + NF - k] + sum_j fb[j] a[t - 1 - j] + bias`, with `a[]` the decided symbols.
//! With no feedback taps it is the plain feed-forward equaliser (128 taps, trained on the field sync and the segment
//! syncs). With 128 feedback taps it is a decision feedback equaliser (65 feed-forward taps) for strong echoes,
//! trained on the field sync and on decoded symbols (of the previous field, or of the field itself).

use crate::fec::{FIELD_SEGS, FIELD_SYMS, SEG_SYMS};

/// Feed-forward taps after the cursor (future samples): plain equaliser and decision feedback equaliser.
pub const NF: usize = 24;
pub const NF_DFE: usize = 48;
/// Known symbols at the start of the field sync segment.
pub const FS_KNOWN: usize = 728;
const SYNC_LV: [f32; 4] = [5.0, -5.0, -5.0, 5.0];

/// Equaliser taps.
#[derive(Clone, Default, Debug)]
pub struct Taps {
    pub nf: usize,
    pub np: usize,
    pub b: usize,
    pub ff: Vec<f32>,
    pub fb: Vec<f32>,
    pub bias: f32,
    pub ok: bool,
}

impl Taps {
    pub fn len_ff(&self) -> usize {
        self.nf + self.np + 1
    }
}

/// One field's raw symbols: `s[k]` is the symbol of absolute index `base + k`; `f0` is the field's first symbol.
#[derive(Clone, Copy)]
pub struct View<'a> {
    pub s: &'a [f32],
    pub base: i64,
    pub f0: i64,
}

impl View<'_> {
    #[inline]
    pub fn at(&self, idx: i64) -> f32 {
        let k = idx - self.base;
        if k < 0 || k >= self.s.len() as i64 {
            0.0
        } else {
            self.s[k as usize]
        }
    }
}

/// The nearest of the eight levels (NaN gives 7).
#[inline]
pub fn quant8(y: f32) -> f32 {
    let h = (y * 0.5).clamp(-4.0, 3.0);
    if h.is_nan() {
        return 7.0;
    }
    (2.0 * h.floor() + 1.0).clamp(-7.0, 7.0)
}

/// Solves (A + ridge * mean diagonal * I) x = b for a symmetric positive definite A (lower triangle used), in place.
fn solve_spd(a: &mut [f64], b: &mut [f64], n: usize) -> bool {
    for j in 0..n {
        let mut d = a[j * n + j];
        for k in 0..j {
            d -= a[j * n + k] * a[j * n + k];
        }
        if !(d > 1e-12) {
            return false;
        }
        let d = d.sqrt();
        a[j * n + j] = d;
        for i in j + 1..n {
            let mut s = a[i * n + j];
            for k in 0..j {
                s -= a[i * n + k] * a[j * n + k];
            }
            a[i * n + j] = s / d;
        }
    }
    for i in 0..n {
        let mut s = b[i];
        for k in 0..i {
            s -= a[i * n + k] * b[k];
        }
        b[i] = s / a[i * n + i];
    }
    for i in (0..n).rev() {
        let mut s = b[i];
        for k in i + 1..n {
            s -= a[k * n + i] * b[k];
        }
        b[i] = s / a[i * n + i];
    }
    b.iter().all(|v| v.is_finite())
}

/// Least squares rows (n columns each) against targets.
struct Ls {
    n: usize,
    x: Vec<f32>,
    t: Vec<f32>,
}

impl Ls {
    fn new(n: usize, rows: usize) -> Self {
        Ls {
            n,
            x: Vec::with_capacity(rows * n),
            t: Vec::with_capacity(rows),
        }
    }
    fn row(&mut self, target: f32) -> &mut [f32] {
        let o = self.x.len();
        self.x.resize(o + self.n, 0.0);
        self.t.push(target);
        &mut self.x[o..]
    }
    fn solve(&self, ridge: f64) -> Option<Vec<f64>> {
        let n = self.n;
        let rows = self.t.len();
        if rows < n {
            return None;
        }
        let mut a = vec![0f64; n * n];
        let mut b = vec![0f64; n];
        // the lower triangle, accumulated in blocks of rows in f32 and summed in f64
        let mut af = vec![0f32; n * n];
        for chunk in 0..rows.div_ceil(256) {
            af.iter_mut().for_each(|v| *v = 0.0);
            for r in chunk * 256..((chunk + 1) * 256).min(rows) {
                let x = &self.x[r * n..(r + 1) * n];
                let t = self.t[r] as f64;
                for i in 0..n {
                    let xi = x[i];
                    if xi == 0.0 {
                        continue;
                    }
                    let row = &mut af[i * n..i * n + i + 1];
                    for (o, &xj) in row.iter_mut().zip(&x[..=i]) {
                        *o += xi * xj;
                    }
                    b[i] += xi as f64 * t;
                }
            }
            for (o, &v) in a.iter_mut().zip(af.iter()) {
                *o += v as f64;
            }
        }
        let tr: f64 = (0..n).map(|i| a[i * n + i]).sum();
        for i in 0..n {
            a[i * n + i] += ridge * tr / n as f64;
        }
        solve_spd(&mut a, &mut b, n).then_some(b)
    }
}

fn unpack(sol: &[f64], tp: &mut Taps) {
    let l = tp.len_ff();
    tp.ff = sol[..l].iter().map(|&v| v as f32).collect();
    tp.fb = sol[l..l + tp.b].iter().map(|&v| v as f32).collect();
    tp.bias = sol[l + tp.b] as f32;
    tp.ok = true;
}

/// Plain feed-forward taps from the field sync and the segment syncs.
pub fn train_ff(v: &View, fs_lv: &[f32]) -> Option<Taps> {
    let mut tp = Taps {
        nf: NF,
        np: 103,
        b: 0,
        ..Default::default()
    };
    let l = tp.len_ff();
    let mut ls = Ls::new(l + 1, FS_KNOWN + FIELD_SEGS * 4);
    let mut add = |t: i64, target: f32| {
        let x = ls.row(target);
        for k in 0..l {
            x[k] = v.at(t + tp.nf as i64 - k as i64);
        }
        x[l] = 1.0;
    };
    for i in 0..FS_KNOWN {
        add(v.f0 + i as i64, fs_lv[i]);
    }
    for sg in 1..FIELD_SEGS {
        for j in 0..4 {
            add(v.f0 + (sg * SEG_SYMS + j) as i64, SYNC_LV[j]);
        }
    }
    let sol = ls.solve(2e-5)?;
    unpack(&sol, &mut tp);
    Some(tp)
}

/// Decision feedback taps (feed-forward 65, feedback 128). Rows come from the field sync of `v` and, when `lvl` is not
/// empty, from the data of `dv` with its decided levels `lvl` (rows where the decision and the soft value `y` differ
/// by more than one are left out).
pub fn train_dfe(
    v: &View,
    dv: &View,
    fs_lv: &[f32],
    lvl: &[f32],
    y: &[f32],
    ridge: f64,
) -> Option<Taps> {
    let mut tp = Taps {
        nf: NF_DFE,
        np: 40,
        b: 128,
        ..Default::default()
    };
    let nf = tp.nf;
    let (l, b) = (tp.len_ff(), tp.b);
    let n = l + b + 1;
    let mut ls = Ls::new(n, 4000);
    for i in b..FS_KNOWN {
        let x = ls.row(fs_lv[i]);
        for k in 0..l {
            x[k] = v.at(v.f0 + (i + nf) as i64 - k as i64);
        }
        for j in 0..b {
            x[l + j] = fs_lv[i - 1 - j];
        }
        x[n - 1] = 1.0;
    }
    if lvl.len() >= FIELD_SYMS && y.len() >= FIELD_SYMS {
        let first = SEG_SYMS + b;
        let last = FIELD_SYMS - 1;
        let step = ((last - first) / 3000).max(1);
        let mut p = first;
        while p <= last {
            if (y[p] - lvl[p]).abs() <= 1.0 {
                let x = ls.row(lvl[p]);
                for k in 0..l {
                    x[k] = dv.at(dv.f0 + (p + nf) as i64 - k as i64);
                }
                for j in 0..b {
                    x[l + j] = lvl[p - 1 - j];
                }
                x[n - 1] = 1.0;
            }
            p += step;
        }
    }
    let sol = ls.solve(ridge)?;
    unpack(&sol, &mut tp);
    Some(tp)
}

/// Equalises a whole field. `hist` (B levels, oldest first) is the end of the previous field. Fills `lv` (soft values)
/// and `hv` (decisions, with B entries of history in front). Returns the SNR (dB) on the known field sync symbols.
pub fn equalize(
    v: &View,
    fs_lv: &[f32],
    tp: &Taps,
    hist: Option<&[f32]>,
    lv: &mut Vec<f32>,
    hv: &mut Vec<f32>,
) -> f64 {
    let l = tp.len_ff();
    let b = tp.b;
    lv.clear();
    lv.resize(FIELD_SYMS, 0.0);
    hv.clear();
    hv.resize(FIELD_SYMS + b, 0.0);
    if let Some(h) = hist
        && h.len() >= b
    {
        hv[..b].copy_from_slice(&h[h.len() - b..]);
    }
    // the feed-forward part as a correlation over a contiguous copy
    let first = v.f0 + tp.nf as i64 - (l as i64 - 1);
    let xr: Vec<f32> = (0..FIELD_SYMS + l - 1)
        .map(|k| v.at(first + k as i64))
        .collect();
    let wr: Vec<f32> = (0..l).map(|k| tp.ff[l - 1 - k]).collect();
    let mut mse = 0f64;
    let mut nm = 0usize;
    for i in 0..FIELD_SYMS {
        let mut y = tp.bias;
        let xs = &xr[i..i + l];
        let mut acc = [0f32; 4];
        let mut k = 0;
        while k + 4 <= l {
            for u in 0..4 {
                acc[u] += xs[k + u] * wr[k + u];
            }
            k += 4;
        }
        while k < l {
            acc[0] += xs[k] * wr[k];
            k += 1;
        }
        y += (acc[0] + acc[1]) + (acc[2] + acc[3]);
        if b > 0 {
            let past = &hv[i..i + b]; // past[b - 1 - j] = a[i - 1 - j]
            let mut s = 0f32;
            for (f, a) in tp.fb.iter().zip(past.iter().rev()) {
                s += f * a;
            }
            y += s;
        }
        let dec = if i < FS_KNOWN {
            fs_lv[i]
        } else if i % SEG_SYMS < 4 {
            SYNC_LV[i % SEG_SYMS]
        } else {
            quant8(y)
        };
        if i >= b.max(8) && i < FS_KNOWN {
            let e = (y - fs_lv[i]) as f64;
            mse += e * e;
            nm += 1;
        }
        lv[i] = if y.is_finite() { y } else { 0.0 };
        hv[b + i] = dec;
    }
    mse /= nm.max(1) as f64;
    10.0 * (25.0 / mse.max(1e-6)).log10()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quantiser() {
        assert_eq!(quant8(0.1), 1.0);
        assert_eq!(quant8(-0.1), -1.0);
        assert_eq!(quant8(6.5), 7.0);
        assert_eq!(quant8(100.0), 7.0);
        assert_eq!(quant8(-100.0), -7.0);
        assert_eq!(quant8(f32::NAN), 7.0);
        assert_eq!(quant8(3.9), 3.0);
    }
}
