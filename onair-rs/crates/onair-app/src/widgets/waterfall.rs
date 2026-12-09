// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The waterfall: a ring of spectrum rows in an egui texture, newest on top.
//! A row is added only when `Snapshot::spectrum_seq` changes. The ring keeps
//! the levels in dB, so a new colour map or range recolours the old rows too.

use crate::colormap::{ColorMap, level};
use egui::{Color32, ColorImage, Rect, TextureHandle, TextureOptions, Ui, pos2};

/// Widest texture we make (the spectrum is reduced to this many columns).
pub const MAX_COLUMNS: usize = 2048;
/// Tallest history in rows.
pub const MAX_ROWS: usize = 2048;
const MIN_ROWS: usize = 16;

/// Reduce `src` to `dst` columns, keeping the maximum of each group of bins
/// (a narrow carrier must not vanish). If `dst >= src.len()` the input is copied.
pub fn reduce_max(src: &[f32], dst: usize) -> Vec<f32> {
    if dst == 0 || src.is_empty() {
        return Vec::new();
    }
    if dst >= src.len() {
        return src.to_vec();
    }
    (0..dst)
        .map(|i| {
            let a = i * src.len() / dst;
            let b = ((i + 1) * src.len() / dst).max(a + 1);
            src[a..b]
                .iter()
                .copied()
                .filter(|v| !v.is_nan())
                .fold(f32::NEG_INFINITY, f32::max)
        })
        .collect()
}

/// The ring of rows (levels in dB). `head` is the newest row; older rows
/// follow it downwards and wrap at the end.
#[derive(Debug, Clone)]
pub struct Ring {
    width: usize,
    height: usize,
    db: Vec<f32>,
    head: usize,
}

impl Ring {
    pub fn new(width: usize, height: usize) -> Self {
        let (width, height) = (width.max(1), height.max(1));
        Ring {
            width,
            height,
            db: vec![f32::NEG_INFINITY; width * height],
            head: 0,
        }
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn head(&self) -> usize {
        self.head
    }

    /// Add a row (it must be `width` long; extra values are cut, missing ones are -inf).
    pub fn push(&mut self, row: &[f32]) {
        self.head = (self.head + self.height - 1) % self.height;
        let dst = &mut self.db[self.head * self.width..(self.head + 1) * self.width];
        for (i, d) in dst.iter_mut().enumerate() {
            *d = row.get(i).copied().unwrap_or(f32::NEG_INFINITY);
        }
    }

    /// The row in storage order `r`.
    pub fn stored_row(&self, r: usize) -> &[f32] {
        &self.db[r * self.width..(r + 1) * self.width]
    }

    /// The row `age` steps old (0 = newest).
    pub fn row_by_age(&self, age: usize) -> &[f32] {
        self.stored_row((self.head + age) % self.height)
    }

    /// Moves every row `cols` columns to the right (to the left when
    /// negative). The columns that become free are -inf.
    pub fn shift(&mut self, cols: isize) {
        let w = self.width;
        if cols == 0 {
            return;
        }
        if cols.unsigned_abs() >= w {
            self.db.fill(f32::NEG_INFINITY);
            return;
        }
        let k = cols.unsigned_abs();
        for row in self.db.chunks_exact_mut(w) {
            if cols > 0 {
                row.copy_within(..w - k, k);
                row[..k].fill(f32::NEG_INFINITY);
            } else {
                row.copy_within(k.., 0);
                row[w - k..].fill(f32::NEG_INFINITY);
            }
        }
    }

    /// Change the count of rows, keeping the newest ones.
    pub fn set_height(&mut self, height: usize) {
        let height = height.max(1);
        if height == self.height {
            return;
        }
        let mut n = Ring::new(self.width, height);
        for age in 0..height.min(self.height) {
            n.db[age * self.width..(age + 1) * self.width].copy_from_slice(self.row_by_age(age));
        }
        *self = n;
    }
}

/// Colour one row with a 256-entry table.
fn color_row(db: &[f32], lut: &[Color32; 256], min_db: f32, max_db: f32, out: &mut Vec<Color32>) {
    out.clear();
    out.extend(
        db.iter()
            .map(|&v| lut[(level(v, min_db, max_db) * 255.0 + 0.5) as usize]),
    );
}

/// The waterfall widget state.
pub struct Waterfall {
    ring: Ring,
    texture: Option<TextureHandle>,
    last_seq: Option<u64>,
    /// (map, min, max) of the colours in the texture.
    colored: Option<(ColorMap, f32, f32)>,
    lut: [Color32; 256],
    full_upload: bool,
    scratch: Vec<Color32>,
}

impl Default for Waterfall {
    fn default() -> Self {
        Waterfall {
            ring: Ring::new(1, MIN_ROWS),
            texture: None,
            last_seq: None,
            colored: None,
            lut: ColorMap::Turbo.lut(),
            full_upload: true,
            scratch: Vec::new(),
        }
    }
}

impl Waterfall {
    /// Columns of the history.
    pub fn width(&self) -> usize {
        self.ring.width()
    }

    /// Moves the history `cols` columns to the right (the view moved to
    /// lower frequencies) or to the left (negative), so the old rows stay
    /// at their frequencies after a pan or a retune.
    pub fn shift(&mut self, cols: isize) {
        if cols != 0 {
            self.ring.shift(cols);
            self.full_upload = true;
        }
    }

    /// Forget the history (new source or FFT size).
    pub fn clear(&mut self) {
        self.ring = Ring::new(self.ring.width(), self.ring.height());
        self.full_upload = true;
    }

    /// Add the spectrum as a row if `seq` is new. Returns true if a row was added.
    pub fn feed(&mut self, spectrum: &[f32], seq: u64, max_columns: usize) -> bool {
        if spectrum.is_empty() || self.last_seq == Some(seq) {
            return false;
        }
        self.last_seq = Some(seq);
        let cols = spectrum.len().min(max_columns.clamp(1, MAX_COLUMNS));
        let row = reduce_max(spectrum, cols);
        if row.len() != self.ring.width() {
            self.ring = Ring::new(row.len(), self.ring.height());
            self.full_upload = true;
        }
        self.ring.push(&row);
        if !self.full_upload
            && let (Some(tex), Some((_, lo, hi))) = (self.texture.as_mut(), self.colored)
        {
            color_row(
                self.ring.stored_row(self.ring.head()),
                &self.lut,
                lo,
                hi,
                &mut self.scratch,
            );
            let img = ColorImage::new([self.ring.width(), 1], std::mem::take(&mut self.scratch));
            tex.set_partial([0, self.ring.head()], img, TextureOptions::LINEAR);
        }
        true
    }

    fn upload(&mut self, ui: &Ui) {
        let Some((_, lo, hi)) = self.colored else {
            return;
        };
        let (w, h) = (self.ring.width(), self.ring.height());
        let mut px = Vec::with_capacity(w * h);
        for r in 0..h {
            color_row(
                self.ring.stored_row(r),
                &self.lut,
                lo,
                hi,
                &mut self.scratch,
            );
            px.extend_from_slice(&self.scratch);
        }
        let img = ColorImage::new([w, h], px);
        match &mut self.texture {
            Some(t) if t.resolution() == [w, h] => t.set(img, TextureOptions::LINEAR),
            _ => {
                self.texture = Some(ui.ctx().load_texture(
                    "onair-waterfall",
                    img,
                    TextureOptions::LINEAR,
                ))
            }
        }
        self.full_upload = false;
    }

    /// Draw into `rect`. The history has one row per physical pixel of height.
    pub fn paint(&mut self, ui: &Ui, rect: Rect, map: ColorMap, min_db: f32, max_db: f32) {
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, Color32::BLACK);
        if rect.width() < 1.0 || rect.height() < 1.0 {
            return;
        }
        let max_side = ui.ctx().input(|i| i.max_texture_side).max(64);
        let rows = ((rect.height() * ui.ctx().pixels_per_point()).round() as usize)
            .clamp(MIN_ROWS, MAX_ROWS.min(max_side));
        if rows != self.ring.height() {
            self.ring.set_height(rows);
            self.full_upload = true;
        }
        let recolor = match self.colored {
            Some((m, lo, hi)) => {
                m != map || (lo - min_db).abs() >= 1.0 || (hi - max_db).abs() >= 1.0
            }
            None => true,
        };
        if recolor {
            if self.colored.map(|c| c.0) != Some(map) {
                self.lut = map.lut();
            }
            self.colored = Some((map, min_db, max_db));
            self.full_upload = true;
        }
        if self.full_upload || self.texture.is_none() {
            self.upload(ui);
        }
        let Some(tex) = &self.texture else { return };
        // storage rows head..h are the newest and go on top, then 0..head
        let h = self.ring.height() as f32;
        let head = self.ring.head() as f32;
        let split = rect.top() + rect.height() * (h - head) / h;
        let white = Color32::WHITE;
        painter.image(
            tex.id(),
            Rect::from_min_max(rect.min, pos2(rect.right(), split)),
            Rect::from_min_max(pos2(0.0, head / h), pos2(1.0, 1.0)),
            white,
        );
        if head > 0.0 {
            painter.image(
                tex.id(),
                Rect::from_min_max(pos2(rect.left(), split), rect.max),
                Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, head / h)),
                white,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reduce_keeps_peaks() {
        let mut s = vec![-100.0f32; 16];
        s[5] = -10.0;
        let r = reduce_max(&s, 4);
        assert_eq!(r, vec![-100.0, -10.0, -100.0, -100.0]);
        assert_eq!(reduce_max(&s, 32), s);
        assert!(reduce_max(&s, 0).is_empty());
        assert_eq!(reduce_max(&[f32::NAN, 1.0], 1), vec![1.0]);
        assert_eq!(
            reduce_max(&(0..10).map(|v| v as f32).collect::<Vec<_>>(), 3),
            vec![2.0, 5.0, 9.0]
        );
    }

    #[test]
    fn ring_order() {
        let mut r = Ring::new(2, 3);
        for v in 1..=4 {
            r.push(&[v as f32, v as f32]);
        }
        assert_eq!(r.row_by_age(0), &[4.0, 4.0]);
        assert_eq!(r.row_by_age(1), &[3.0, 3.0]);
        assert_eq!(r.row_by_age(2), &[2.0, 2.0]);
        // short rows are padded, long rows cut
        r.push(&[9.0]);
        assert_eq!(r.row_by_age(0), &[9.0, f32::NEG_INFINITY]);
        r.push(&[1.0, 2.0, 3.0]);
        assert_eq!(r.row_by_age(0), &[1.0, 2.0]);
    }

    #[test]
    fn ring_shift() {
        let n = f32::NEG_INFINITY;
        let mut r = Ring::new(4, 2);
        r.push(&[1.0, 2.0, 3.0, 4.0]);
        r.shift(1);
        assert_eq!(r.row_by_age(0), &[n, 1.0, 2.0, 3.0]);
        r.shift(-2);
        assert_eq!(r.row_by_age(0), &[2.0, 3.0, n, n]);
        assert_eq!(r.row_by_age(1), &[n, n, n, n]);
        r.shift(0);
        assert_eq!(r.row_by_age(0), &[2.0, 3.0, n, n]);
        r.shift(-9);
        assert_eq!(r.row_by_age(0), &[n, n, n, n]);
    }

    #[test]
    fn resize_keeps_newest() {
        let mut r = Ring::new(1, 4);
        for v in 1..=6 {
            r.push(&[v as f32]);
        }
        r.set_height(2);
        assert_eq!((r.row_by_age(0)[0], r.row_by_age(1)[0]), (6.0, 5.0));
        r.set_height(5);
        assert_eq!(r.height(), 5);
        assert_eq!((r.row_by_age(0)[0], r.row_by_age(1)[0]), (6.0, 5.0));
        assert_eq!(r.row_by_age(2)[0], f32::NEG_INFINITY);
        r.push(&[7.0]);
        assert_eq!(
            (r.row_by_age(0)[0], r.row_by_age(1)[0], r.row_by_age(2)[0]),
            (7.0, 6.0, 5.0)
        );
    }

    #[test]
    fn feed_once_per_seq() {
        let mut w = Waterfall::default();
        let s = vec![-50.0f32; 4096];
        assert!(w.feed(&s, 1, 1024));
        assert!(!w.feed(&s, 1, 1024));
        assert_eq!(w.ring.width(), 1024);
        assert!(w.feed(&s[..512], 2, 1024));
        assert_eq!(w.ring.width(), 512);
        assert!(!w.feed(&[], 3, 1024));
    }
}
