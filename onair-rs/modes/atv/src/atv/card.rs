// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test picture of the generators (a simpler form of `atv_card.cpp`):
//! EBU colour bars over the top 60 %, a grey ramp, and a white box that moves
//! along the bottom band one step a frame.

use super::std::{EBU_BARS, rgb_to_yuv};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pattern {
    Card,
    Bars,
    Ramp,
}

/// Top of the ramp band and of the box band, as a fraction of the height.
pub const BARS_END: f64 = 0.6;
pub const RAMP_END: f64 = 0.75;

/// R'G'B' of the picture at (x, y) in 0..1 (x, y as fractions of the width and height).
pub fn rgb_at(p: Pattern, x: f64, y: f64, frame: u64) -> [f32; 3] {
    let bar = |x: f64| EBU_BARS[((x * 8.0) as usize).min(7)];
    match p {
        Pattern::Bars => bar(x),
        Pattern::Ramp => {
            let v = x.clamp(0.0, 1.0) as f32;
            [v, v, v]
        }
        Pattern::Card => {
            if y < BARS_END {
                bar(x)
            } else if y < RAMP_END {
                let v = x.clamp(0.0, 1.0) as f32;
                [v, v, v]
            } else {
                let pos = ((frame * 8) % 100) as f64 / 100.0;
                if x >= pos * 0.875 && x < pos * 0.875 + 0.125 && y > 0.8 && y < 0.95 {
                    [1.0, 1.0, 1.0]
                } else {
                    [0.0, 0.0, 0.0]
                }
            }
        }
    }
}

/// One field as luminance and colour difference rows (`w` x `rows`), the
/// rows of field `field` (picture row 2 r + field of 2 rows).
pub fn render_field(p: Pattern, w: usize, rows: usize, field: usize, frame: u64) -> [Vec<f32>; 3] {
    let n = w * rows;
    let mut out = [vec![0f32; n], vec![0f32; n], vec![0f32; n]];
    render_rows(p, w, rows, field, frame, 0, &mut out);
    out
}

/// Renders rows `from..rows` of a field into `out` (sized `w * rows` each).
pub fn render_rows(
    p: Pattern,
    w: usize,
    rows: usize,
    field: usize,
    frame: u64,
    from: usize,
    out: &mut [Vec<f32>; 3],
) {
    let [y, u, v] = out;
    for r in from..rows {
        let yy = (2 * r + field) as f64 / (2 * rows) as f64;
        for c in 0..w {
            let xx = (c as f64 + 0.5) / w as f64;
            let rgb = rgb_at(p, xx, yy, frame);
            let (a, b, d) = rgb_to_yuv(rgb[0], rgb[1], rgb[2]);
            y[r * w + c] = a;
            u[r * w + c] = b;
            v[r * w + c] = d;
        }
    }
    // soften the luminance a little and the colour difference much more (a
    // studio's band limits: about 5 MHz and 1.3 MHz)
    let soft = |row: &mut [f32], k: &[f32]| {
        let src = row.to_vec();
        let h = (k.len() / 2) as isize;
        for (i, o) in row.iter_mut().enumerate() {
            let mut s = 0.0;
            for (j, &kj) in k.iter().enumerate() {
                let idx = (i as isize + j as isize - h).clamp(0, src.len() as isize - 1) as usize;
                s += kj * src[idx];
            }
            *o = s;
        }
    };
    let ky = [0.25f32, 0.5, 0.25];
    let kc: Vec<f32> = {
        let n = 9;
        let v: Vec<f32> = (0..n)
            .map(|i| {
                let x = (i as f32 + 1.0) / (n as f32 + 1.0);
                (std::f32::consts::PI * x).sin().powi(2)
            })
            .collect();
        let s: f32 = v.iter().sum();
        v.into_iter().map(|a| a / s).collect()
    };
    for r in from..rows {
        soft(&mut y[r * w..(r + 1) * w], &ky);
        soft(&mut u[r * w..(r + 1) * w], &kc);
        soft(&mut v[r * w..(r + 1) * w], &kc);
    }
}
