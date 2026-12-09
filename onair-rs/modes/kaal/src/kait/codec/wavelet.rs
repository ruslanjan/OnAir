// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CDF 9/7 lifting wavelet.

// ---------------------------------------------------------------- wavelet
pub(super) const ALPHA: f32 = -1.586_134_3;
pub(super) const BETA: f32 = -0.052_980_118;
pub(super) const GAMMA: f32 = 0.882_911_1;
pub(super) const DELTA: f32 = 0.443_506_87;
pub(super) const K: f32 = 1.230_174_1;
pub(super) const LOW_SCALE: f32 = std::f32::consts::SQRT_2 / K;
pub(super) const HIGH_SCALE: f32 = K / std::f32::consts::SQRT_2;

pub(super) fn refl(i: isize, n: usize) -> usize {
    let n = n as isize;
    (if i < 0 {
        -i
    } else if i >= n {
        2 * (n - 1) - i
    } else {
        i
    })
    .clamp(0, n - 1) as usize
}

pub(super) fn lift_step(x: &mut [f32], start: usize, c: f32) {
    let n = x.len();
    let mut i = start;
    while i < n {
        let v = c * (x[refl(i as isize - 1, n)] + x[refl(i as isize + 1, n)]);
        x[i] += v;
        i += 2;
    }
}

pub(super) fn lift_fwd(x: &mut [f32]) {
    lift_step(x, 1, ALPHA);
    lift_step(x, 0, BETA);
    lift_step(x, 1, GAMMA);
    lift_step(x, 0, DELTA);
    for (i, v) in x.iter_mut().enumerate() {
        *v *= if i & 1 == 0 { LOW_SCALE } else { HIGH_SCALE };
    }
}

pub(super) fn lift_inv(x: &mut [f32]) {
    for (i, v) in x.iter_mut().enumerate() {
        *v /= if i & 1 == 0 { LOW_SCALE } else { HIGH_SCALE };
    }
    lift_step(x, 0, -DELTA);
    lift_step(x, 1, -GAMMA);
    lift_step(x, 0, -BETA);
    lift_step(x, 1, -ALPHA);
}

pub(super) fn line_fwd(p: &mut [f32], off: usize, n: usize, stride: usize, tmp: &mut Vec<f32>) {
    if n < 2 {
        return;
    }
    tmp.clear();
    tmp.extend((0..n).map(|i| p[off + i * stride]));
    lift_fwd(tmp);
    let nl = n.div_ceil(2);
    for (i, &v) in tmp.iter().enumerate() {
        p[off + (i >> 1) * stride + if i & 1 == 1 { nl * stride } else { 0 }] = v;
    }
}

pub(super) fn line_inv(p: &mut [f32], off: usize, n: usize, stride: usize, tmp: &mut Vec<f32>) {
    if n < 2 {
        return;
    }
    let nl = n.div_ceil(2);
    tmp.clear();
    tmp.extend(
        (0..n).map(|i| p[off + (i >> 1) * stride + if i & 1 == 1 { nl * stride } else { 0 }]),
    );
    lift_inv(tmp);
    for (i, &v) in tmp.iter().enumerate() {
        p[off + i * stride] = v;
    }
}

pub(super) fn dwt_fwd(pl: &mut [f32], w: usize, h: usize, levels: usize) {
    let mut tmp = Vec::new();
    let (mut cw, mut ch) = (w, h);
    for _ in 0..levels {
        for y in 0..ch {
            line_fwd(pl, y * w, cw, 1, &mut tmp);
        }
        for x in 0..cw {
            line_fwd(pl, x, ch, w, &mut tmp);
        }
        cw = cw.div_ceil(2);
        ch = ch.div_ceil(2);
    }
}

pub(super) fn dwt_inv(pl: &mut [f32], w: usize, h: usize, levels: usize) {
    let mut tmp = Vec::new();
    let mut cws = vec![w];
    let mut chs = vec![h];
    for _ in 0..levels {
        cws.push(cws[cws.len() - 1].div_ceil(2));
        chs.push(chs[chs.len() - 1].div_ceil(2));
    }
    for l in (0..levels).rev() {
        let (cw, ch) = (cws[l], chs[l]);
        for x in 0..cw {
            line_inv(pl, x, ch, w, &mut tmp);
        }
        for y in 0..ch {
            line_inv(pl, y * w, cw, 1, &mut tmp);
        }
    }
}
