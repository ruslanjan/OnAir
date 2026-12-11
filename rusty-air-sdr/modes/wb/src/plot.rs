// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small RGBA drawing for the measurement pictures: spectrum traces with a
//! grid and markers, a waterfall, a constellation and an eye diagram. No text:
//! the scale goes in the picture's title.

use rusty_air_sdr_core::{Complex32, ImageOut};

pub type Rgb = [u8; 3];

pub const BG: Rgb = [12, 14, 20];
pub const GRID: Rgb = [44, 50, 64];
pub const LIVE: Rgb = [250, 220, 80];
pub const PEAK: Rgb = [240, 90, 80];
pub const AVG: Rgb = [90, 200, 250];
pub const MARK_A: Rgb = [120, 250, 120];
pub const MARK_B: Rgb = [250, 120, 250];
pub const BAND: Rgb = [40, 70, 110];

/// A picture being drawn.
pub struct Canvas {
    pub w: u32,
    pub h: u32,
    pub rgba: Vec<u8>,
}

impl Canvas {
    pub fn new(w: u32, h: u32, bg: Rgb) -> Canvas {
        let w = w.max(1);
        let h = h.max(1);
        let mut rgba = Vec::with_capacity((w * h * 4) as usize);
        for _ in 0..w * h {
            rgba.extend_from_slice(&[bg[0], bg[1], bg[2], 255]);
        }
        Canvas { w, h, rgba }
    }

    pub fn set(&mut self, x: i64, y: i64, c: Rgb) {
        if x < 0 || y < 0 || x >= self.w as i64 || y >= self.h as i64 {
            return;
        }
        let i = ((y as u64 * self.w as u64 + x as u64) * 4) as usize;
        self.rgba[i..i + 3].copy_from_slice(&c);
    }

    pub fn vline(&mut self, x: i64, c: Rgb) {
        for y in 0..self.h as i64 {
            self.set(x, y, c);
        }
    }

    pub fn hline(&mut self, y: i64, c: Rgb) {
        for x in 0..self.w as i64 {
            self.set(x, y, c);
        }
    }

    /// Fill columns `x0 ..= x1` (a band behind the traces).
    pub fn band(&mut self, x0: i64, x1: i64, c: Rgb) {
        for x in x0.max(0)..=x1.min(self.w as i64 - 1) {
            self.vline(x, c);
        }
    }

    pub fn line(&mut self, x0: i64, y0: i64, x1: i64, y1: i64, c: Rgb) {
        let (dx, dy) = ((x1 - x0).abs(), -(y1 - y0).abs());
        let (sx, sy) = (if x0 < x1 { 1 } else { -1 }, if y0 < y1 { 1 } else { -1 });
        let (mut x, mut y, mut e) = (x0, y0, dx + dy);
        for _ in 0..(dx - dy + 2).min(100_000) {
            self.set(x, y, c);
            if x == x1 && y == y1 {
                break;
            }
            let e2 = 2 * e;
            if e2 >= dy {
                e += dy;
                x += sx;
            }
            if e2 <= dx {
                e += dx;
                y += sy;
            }
        }
    }

    pub fn grid(&mut self, nx: u32, ny: u32) {
        for i in 1..nx {
            self.vline((i as u64 * self.w as u64 / nx as u64) as i64, GRID);
        }
        for i in 1..ny {
            self.hline((i as u64 * self.h as u64 / ny as u64) as i64, GRID);
        }
    }

    pub fn image(self, key: &str, title: String) -> ImageOut {
        ImageOut {
            key: key.into(),
            title,
            width: self.w,
            height: self.h,
            rgba: self.rgba,
            partial: false,
        }
    }
}

/// Draw a dB trace (bins spread over the width) between `bottom` and `top` dB.
/// Each column shows the maximum of the bins under it.
pub fn trace(c: &mut Canvas, db: &[f32], bottom: f32, top: f32, col: Rgb) {
    if db.is_empty() || !(top > bottom) {
        return;
    }
    let w = c.w as usize;
    let h = c.h as f32;
    let mut prev: Option<i64> = None;
    for x in 0..w {
        let a = x * db.len() / w;
        let b = ((x + 1) * db.len() / w).max(a + 1).min(db.len());
        let v = db[a..b].iter().cloned().fold(f32::MIN, f32::max);
        if !v.is_finite() || v < -199.0 {
            prev = None;
            continue;
        }
        let y = ((top - v) / (top - bottom) * (h - 1.0)).clamp(0.0, h - 1.0) as i64;
        match prev {
            Some(py) => c.line(x as i64 - 1, py, x as i64, y, col),
            None => c.set(x as i64, y, col),
        }
        prev = Some(y);
    }
}

/// A colour for a level 0 ..= 1 (dark blue, cyan, yellow, red, white).
pub fn heat(t: f32) -> Rgb {
    let t = if t.is_finite() {
        t.clamp(0.0, 1.0)
    } else {
        0.0
    };
    const S: [(f32, [f32; 3]); 5] = [
        (0.0, [0.0, 0.0, 30.0]),
        (0.3, [0.0, 120.0, 200.0]),
        (0.6, [240.0, 230.0, 40.0]),
        (0.85, [240.0, 60.0, 30.0]),
        (1.0, [255.0, 255.0, 255.0]),
    ];
    for k in 1..S.len() {
        if t <= S[k].0 {
            let (t0, a) = S[k - 1];
            let (t1, b) = S[k];
            let f = (t - t0) / (t1 - t0);
            return [
                (a[0] + (b[0] - a[0]) * f) as u8,
                (a[1] + (b[1] - a[1]) * f) as u8,
                (a[2] + (b[2] - a[2]) * f) as u8,
            ];
        }
    }
    [255, 255, 255]
}

/// A waterfall kept as RGBA rows, newest on top.
pub struct Waterfall {
    pub w: u32,
    pub h: u32,
    rgba: Vec<u8>,
}

impl Waterfall {
    pub fn new(w: u32, h: u32) -> Waterfall {
        let c = Canvas::new(w, h, [0, 0, 30]);
        Waterfall {
            w: c.w,
            h: c.h,
            rgba: c.rgba,
        }
    }

    /// Push one spectrum, coloured between `bottom` and `top` dB.
    pub fn push(&mut self, db: &[f32], bottom: f32, top: f32) {
        if db.is_empty() {
            return;
        }
        let row = (self.w * 4) as usize;
        let len = self.rgba.len();
        self.rgba.copy_within(0..len - row, row);
        let w = self.w as usize;
        for x in 0..w {
            let a = x * db.len() / w;
            let b = ((x + 1) * db.len() / w).max(a + 1).min(db.len());
            let v = db[a..b].iter().cloned().fold(f32::MIN, f32::max);
            let c = heat((v - bottom) / (top - bottom).max(1e-3));
            self.rgba[x * 4..x * 4 + 3].copy_from_slice(&c);
            self.rgba[x * 4 + 3] = 255;
        }
    }

    pub fn image(&self, key: &str, title: String) -> ImageOut {
        ImageOut {
            key: key.into(),
            title,
            width: self.w,
            height: self.h,
            rgba: self.rgba.clone(),
            partial: false,
        }
    }
}

/// Density plot of complex points within +-`range` on both axes.
pub fn constellation(pts: &[Complex32], range: f32, size: u32) -> Canvas {
    let mut c = Canvas::new(size, size, BG);
    c.grid(4, 4);
    let n = c.w as usize;
    let mut hist = vec![0u32; n * n];
    for p in pts {
        if !(p.re.is_finite() && p.im.is_finite()) {
            continue;
        }
        let x = ((p.re / range + 1.0) * 0.5 * n as f32) as i64;
        let y = ((1.0 - p.im / range) * 0.5 * n as f32) as i64;
        if x >= 0 && y >= 0 && (x as usize) < n && (y as usize) < n {
            hist[y as usize * n + x as usize] += 1;
        }
    }
    density(&mut c, &hist);
    c
}

/// Eye diagram: `traces` of `len` points each, values within +-`range`.
pub fn eye(values: &[f32], len: usize, range: f32, w: u32, h: u32) -> Canvas {
    let mut c = Canvas::new(w, h, BG);
    c.grid(2, 4);
    if len < 2 {
        return c;
    }
    let (wi, hi) = (c.w as usize, c.h as usize);
    let mut hist = vec![0u32; wi * hi];
    for tr in values.chunks_exact(len) {
        for k in 0..len - 1 {
            // draw the segment as 8 sub-steps
            for s in 0..8 {
                let f = s as f32 / 8.0;
                let v = tr[k] * (1.0 - f) + tr[k + 1] * f;
                if !v.is_finite() {
                    continue;
                }
                let x = ((k as f32 + f) / (len - 1) as f32 * (wi - 1) as f32) as usize;
                let y = ((1.0 - v / range) * 0.5 * hi as f32) as i64;
                if y >= 0 && (y as usize) < hi && x < wi {
                    hist[y as usize * wi + x] += 1;
                }
            }
        }
    }
    density(&mut c, &hist);
    c
}

fn density(c: &mut Canvas, hist: &[u32]) {
    let mx = hist.iter().cloned().max().unwrap_or(0);
    if mx == 0 {
        return;
    }
    let lm = (mx as f32 + 1.0).ln();
    let w = c.w as usize;
    for (i, &v) in hist.iter().enumerate() {
        if v > 0 {
            let t = 0.25 + 0.75 * (v as f32 + 1.0).ln() / lm;
            c.set((i % w) as i64, (i / w) as i64, heat(t));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pictures_are_valid() {
        let mut c = Canvas::new(100, 50, BG);
        trace(
            &mut c,
            &[-10.0, f32::NAN, -50.0, -200.0, 0.0],
            -100.0,
            0.0,
            LIVE,
        );
        c.line(-5, -5, 500, 500, PEAK);
        assert!(c.image("a", "a".into()).is_valid());
        let mut w = Waterfall::new(64, 20);
        w.push(&[0.0; 3], -100.0, 0.0);
        w.push(&[], -100.0, 0.0);
        assert!(w.image("w", "w".into()).is_valid());
        let pts = [Complex32::new(0.5, 0.5), Complex32::new(f32::NAN, 0.0)];
        assert!(
            constellation(&pts, 1.5, 64)
                .image("c", "c".into())
                .is_valid()
        );
        assert!(
            eye(&[0.0, 1.0, -1.0, 0.5], 2, 1.5, 64, 32)
                .image("e", "e".into())
                .is_valid()
        );
    }
}
