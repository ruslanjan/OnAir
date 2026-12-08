// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The channels of a pass (port of `Plane` and `Store` in core/src/xband/xband_proto.cpp): one 16-bit
//! picture per instrument channel, growing line by line. Unlike the C++ (which kept a whole pass, hundreds
//! of MB for VIIRS or MODIS) the store has a memory budget: each plane keeps its latest lines, older lines
//! scroll out.

use onair_core::ImageOut;

/// Bytes of 16-bit pixels the planes of one store may hold together.
pub const BUDGET_BYTES: usize = 96 << 20;
const MIN_ROWS: usize = 64;

#[derive(Clone, Debug, Default)]
pub struct Plane {
    pub name: String,
    pub um: f64,
    pub width: usize,
    /// Lines of the pass so far (the highest line written + 1).
    pub lines: usize,
    /// First line still held.
    pub base: usize,
    max_rows: usize,
    px: Vec<u16>,
}

impl Plane {
    fn ensure(&mut self, y: usize) -> bool {
        if self.width == 0 || y < self.base {
            return false;
        }
        if y >= self.base + self.max_rows {
            // scroll: drop the oldest lines, with a quarter of slack
            let new_base = (y + 1).saturating_sub(self.max_rows * 3 / 4).max(self.base);
            let drop = (new_base - self.base).min(self.px.len() / self.width);
            self.px.drain(..drop * self.width);
            self.base = new_base;
        }
        if y >= self.lines {
            self.lines = y + 1;
        }
        let rows = self.lines - self.base;
        if self.px.len() < rows * self.width {
            self.px.resize(rows * self.width, 0);
        }
        true
    }
    pub fn set_row(&mut self, y: usize, row: &[u16]) {
        if row.len() < self.width || !self.ensure(y) {
            return;
        }
        let o = (y - self.base) * self.width;
        self.px[o..o + self.width].copy_from_slice(&row[..self.width]);
    }
    pub fn set_pixel(&mut self, y: usize, x: usize, v: u16) {
        if x >= self.width || !self.ensure(y) {
            return;
        }
        self.px[(y - self.base) * self.width + x] = v;
    }
    /// The pixel at line `y` (of the pass), None when not held.
    pub fn get(&self, y: usize, x: usize) -> Option<u16> {
        if x >= self.width || y < self.base || y >= self.lines {
            return None;
        }
        self.px.get((y - self.base) * self.width + x).copied()
    }
    /// The held lines, first line first.
    pub fn held(&self) -> (usize, &[u16]) {
        (self.base, &self.px)
    }
    pub fn held_rows(&self) -> usize {
        self.lines - self.base
    }
    fn clear(&mut self) {
        self.px.clear();
        self.lines = 0;
        self.base = 0;
    }
}

#[derive(Clone, Debug, Default)]
pub struct Store {
    p: Vec<Plane>,
    published: Vec<usize>,
}

impl Store {
    pub fn add(&mut self, name: &str, um: f64, width: usize) -> usize {
        self.p.push(Plane {
            name: name.to_owned(),
            um,
            width,
            ..Default::default()
        });
        self.published.push(0);
        let per = BUDGET_BYTES / 2 / self.p.len();
        for pl in &mut self.p {
            pl.max_rows = (per / pl.width.max(1)).max(MIN_ROWS);
        }
        self.p.len() - 1
    }
    pub fn plane(&self, i: usize) -> &Plane {
        &self.p[i]
    }
    pub fn plane_mut(&mut self, i: usize) -> &mut Plane {
        &mut self.p[i]
    }
    pub fn count(&self) -> usize {
        self.p.len()
    }
    pub fn find(&self, name: &str) -> Option<&Plane> {
        self.p.iter().find(|p| p.name == name)
    }
    pub fn clear(&mut self) {
        for p in &mut self.p {
            p.clear();
        }
        self.published.fill(0);
    }
    /// The planes that changed since the last call, as grey images at most `max_width` wide (1 and 99 percentile
    /// stretch on the pixels that hold data).
    pub fn images(&mut self, max_width: usize, partial: bool) -> Vec<ImageOut> {
        let mut out = Vec::new();
        for (i, p) in self.p.iter().enumerate() {
            if p.lines == self.published[i] || p.held_rows() == 0 {
                continue;
            }
            self.published[i] = p.lines;
            let step = p.width.div_ceil(max_width.max(1)).max(1);
            let (w, h) = (p.width / step, p.held_rows() / step);
            if w == 0 || h == 0 {
                continue;
            }
            let mut hist = [0u32; 256];
            let mut total = 0u64;
            for &v in p.px.iter().step_by(7) {
                if v != 0 {
                    hist[(v >> 8) as usize] += 1;
                    total += 1;
                }
            }
            let (mut lo, mut hi) = (0usize, 255usize);
            let mut acc = 0u64;
            for (b, &c) in hist.iter().enumerate() {
                acc += c as u64;
                if acc * 100 > total {
                    lo = b;
                    break;
                }
            }
            acc = 0;
            for (b, &c) in hist.iter().enumerate().rev() {
                acc += c as u64;
                if acc * 100 > total {
                    hi = b;
                    break;
                }
            }
            let lv = (lo as i64) << 8;
            let ra = (((hi as i64) + 1) << 8).saturating_sub(lv).max(1);
            let mut rgba = Vec::with_capacity(w * h * 4);
            for y in 0..h {
                let r = &p.px[y * step * p.width..];
                for x in 0..w {
                    let v = ((r[x * step] as i64 - lv) * 255 / ra).clamp(0, 255) as u8;
                    rgba.extend_from_slice(&[v, v, v, 255]);
                }
            }
            let um = if p.um > 0.0 {
                format!(", {:.3} um", p.um)
            } else {
                String::new()
            };
            out.push(ImageOut {
                key: format!("xb_ch_{}", p.name.replace(' ', "_")),
                title: format!(
                    "{}{}, lines {}..{} of {} x {}",
                    p.name,
                    um,
                    p.base,
                    p.lines,
                    p.width,
                    p.lines
                ),
                width: w as u32,
                height: h as u32,
                rgba,
                partial,
            });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn planes_scroll_within_budget() {
        let mut s = Store::default();
        let a = s.add("A", 0.0, 4000);
        let max = s.plane(a).max_rows;
        let row = vec![7u16; 4000];
        for y in 0..max * 3 {
            s.plane_mut(a).set_row(y, &row);
        }
        let p = s.plane(a);
        assert_eq!(p.lines, max * 3);
        assert!(p.held_rows() <= max);
        assert_eq!(p.get(max * 3 - 1, 5), Some(7));
        assert_eq!(p.get(0, 5), None);
        s.plane_mut(a).set_row(0, &row); // scrolled out: ignored
        s.plane_mut(a).set_pixel(1 << 40, 3, 1);
        assert!(s.plane(a).held_rows() <= max);
        let im = s.images(1600, true);
        assert_eq!(im.len(), 1);
        assert!(im[0].is_valid());
        assert!(s.images(1600, true).is_empty());
    }
}
