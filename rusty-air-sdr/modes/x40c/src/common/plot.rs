// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The plots: the plot data and its rendering.

use super::*;

/// A graph of a measurement: one or more curves, shown as a table of points and as a picture.
#[derive(Clone, Debug, Default)]
pub struct Plot {
    pub title: String,
    pub x: String,
    pub y: String,
    /// (name, points); a single curve may have an empty name.
    pub series: Vec<(String, Vec<(f64, f64)>)>,
}

impl Plot {
    pub fn new(title: &str, x: &str, y: &str) -> Self {
        Plot {
            title: title.to_owned(),
            x: x.to_owned(),
            y: y.to_owned(),
            series: Vec::new(),
        }
    }
    pub fn add(&mut self, name: impl Into<String>, pts: Vec<(f64, f64)>) {
        self.series.push((name.into(), pts));
    }
}

pub(super) const PLOT_COLOURS: [[u8; 3]; 8] = [
    [90, 170, 250],
    [250, 160, 70],
    [120, 210, 120],
    [235, 95, 95],
    [190, 140, 240],
    [90, 210, 210],
    [230, 220, 90],
    [200, 200, 200],
];

/// Draw a plot as a small line chart (dark background, a frame, the curves auto-scaled).
pub fn render_plot(key: String, p: &Plot) -> Option<ImageOut> {
    const W: usize = 480;
    const H: usize = 220;
    const M: usize = 8;
    let pts = p
        .series
        .iter()
        .flat_map(|s| s.1.iter())
        .filter(|q| q.0.is_finite() && q.1.is_finite());
    let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    let mut n = 0;
    for &(x, y) in pts {
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
        n += 1;
    }
    if n < 2 {
        return None;
    }
    if x1 - x0 < 1e-12 {
        x1 = x0 + 1.0;
    }
    if y1 - y0 < 1e-9 {
        y0 -= 0.5;
        y1 += 0.5;
    }
    let pad = 0.05 * (y1 - y0);
    y0 -= pad;
    y1 += pad;
    let mut rgba = vec![0u8; W * H * 4];
    for px in rgba.chunks_mut(4) {
        px.copy_from_slice(&[18, 20, 24, 255]);
    }
    let mut put = |x: i64, y: i64, c: [u8; 3]| {
        if x >= 0 && y >= 0 && (x as usize) < W && (y as usize) < H {
            let i = (y as usize * W + x as usize) * 4;
            rgba[i..i + 3].copy_from_slice(&c);
        }
    };
    for x in M..W - M {
        put(x as i64, M as i64, [70, 70, 80]);
        put(x as i64, (H - M) as i64, [70, 70, 80]);
    }
    for y in M..H - M {
        put(M as i64, y as i64, [70, 70, 80]);
        put((W - M) as i64, y as i64, [70, 70, 80]);
    }
    let sx = |x: f64| M as f64 + (x - x0) / (x1 - x0) * (W - 2 * M) as f64;
    let sy = |y: f64| (H - M) as f64 - (y - y0) / (y1 - y0) * (H - 2 * M) as f64;
    for (si, (_, s)) in p.series.iter().enumerate() {
        let c = PLOT_COLOURS[si % PLOT_COLOURS.len()];
        let mut prev: Option<(i64, i64)> = None;
        for &(x, y) in s.iter() {
            if !(x.is_finite() && y.is_finite()) {
                prev = None;
                continue;
            }
            let q = (sx(x).round() as i64, sy(y).round() as i64);
            if let Some(a) = prev {
                // Bresenham
                let (mut xa, mut ya) = a;
                let (dx, dy) = ((q.0 - xa).abs(), -(q.1 - ya).abs());
                let (stx, sty) = (if xa < q.0 { 1 } else { -1 }, if ya < q.1 { 1 } else { -1 });
                let mut err = dx + dy;
                let mut guard = 0;
                loop {
                    put(xa, ya, c);
                    if (xa == q.0 && ya == q.1) || guard > 4 * (W + H) {
                        break;
                    }
                    guard += 1;
                    let e2 = 2 * err;
                    if e2 >= dy {
                        err += dy;
                        xa += stx;
                    }
                    if e2 <= dx {
                        err += dx;
                        ya += sty;
                    }
                }
            } else {
                put(q.0, q.1, c);
            }
            prev = Some(q);
        }
    }
    Some(ImageOut {
        key,
        title: format!(
            "{} ({}: {:.4} to {:.4}; {}: {:.4} to {:.4})",
            p.title,
            p.x,
            x0,
            x1,
            p.y,
            y0 + pad,
            y1 - pad
        ),
        width: W as u32,
        height: H as u32,
        rgba,
        partial: false,
    })
}
