// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The waterfall: a ring of spectrum rows in an egui texture, newest on top.
//! A row is added only when `Snapshot::spectrum_seq` changes. The ring keeps
//! the levels in dB for the whole band, so a new colour map, range, zoom or
//! pan draws the old rows again. The texture holds only the part on the screen.

use crate::colormap::{ColorMap, level};
use egui::{Color32, ColorImage, Rect, TextureHandle, TextureOptions, Ui, pos2};
use std::ops::Range;

/// Widest texture we make (the view is reduced to this many columns).
pub const MAX_COLUMNS: usize = 4096;
/// Widest history row (a larger spectrum is reduced to this many columns).
pub const RING_COLUMNS: usize = 4096;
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
    /// The columns of the ring that the texture shows, and its width.
    shown: (Range<usize>, usize),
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
            shown: (0..1, 1),
        }
    }
}

/// The columns of a ring of `width` columns that touch the part `lo..hi`
/// of the band (fractions, 0 = the low edge). At least one column.
pub fn view_columns(width: usize, lo: f64, hi: f64) -> Range<usize> {
    let w = width.max(1);
    let (lo, hi) = if lo.is_finite() && hi.is_finite() && hi > lo {
        (lo, hi)
    } else {
        (0.0, 1.0)
    };
    let a = ((lo * w as f64).floor().max(0.0) as usize).min(w - 1);
    let b = ((hi * w as f64).ceil().max(0.0) as usize).clamp(a + 1, w);
    a..b
}

impl Waterfall {
    /// Columns of the history.
    pub fn width(&self) -> usize {
        self.ring.width()
    }

    /// The columns on the screen and the width of the texture (tests).
    #[cfg(test)]
    pub fn shown(&self) -> (Range<usize>, usize) {
        self.shown.clone()
    }

    /// Moves the history `cols` columns to the right (the view moved to
    /// lower frequencies) or to the left (negative), so the old rows stay
    /// at their frequencies after a retune.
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

    /// Colour the part of a row that is on the screen.
    fn render_row(&mut self, stored: usize, lo: f32, hi: f32) {
        let (cols, tex_w) = self.shown.clone();
        let row = self.ring.stored_row(stored);
        let part = row.get(cols).unwrap_or(row);
        color_row(
            &reduce_max(part, tex_w),
            &self.lut,
            lo,
            hi,
            &mut self.scratch,
        );
        self.scratch.resize(tex_w, Color32::BLACK);
    }

    /// Add the spectrum of the whole band as a row if `seq` is new. Returns
    /// true if a row was added. The history keeps up to [`RING_COLUMNS`]
    /// columns, so a zoom or a pan shows the old rows too.
    pub fn feed(&mut self, spectrum: &[f32], seq: u64) -> bool {
        if spectrum.is_empty() || self.last_seq == Some(seq) {
            return false;
        }
        self.last_seq = Some(seq);
        let row = reduce_max(spectrum, spectrum.len().min(RING_COLUMNS));
        if row.len() != self.ring.width() {
            self.ring = Ring::new(row.len(), self.ring.height());
            self.full_upload = true;
        }
        self.ring.push(&row);
        if !self.full_upload
            && let (true, Some((_, lo, hi))) = (self.texture.is_some(), self.colored)
        {
            let head = self.ring.head();
            self.render_row(head, lo, hi);
            let img = ColorImage::new([self.shown.1, 1], std::mem::take(&mut self.scratch));
            if let Some(tex) = self.texture.as_mut() {
                tex.set_partial([0, head], img, TextureOptions::LINEAR);
            }
        }
        true
    }

    fn upload(&mut self, ui: &Ui) {
        let Some((_, lo, hi)) = self.colored else {
            return;
        };
        let (w, h) = (self.shown.1, self.ring.height());
        let mut px = Vec::with_capacity(w * h);
        for r in 0..h {
            self.render_row(r, lo, hi);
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

    /// Draw into `rect` the part `view` of the band (fractions of the band,
    /// low and high edge). The history has one row per physical pixel of
    /// height, and the texture at most one column per pixel of width.
    pub fn paint(
        &mut self,
        ui: &Ui,
        rect: Rect,
        view: (f64, f64),
        map: ColorMap,
        min_db: f32,
        max_db: f32,
    ) {
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, Color32::BLACK);
        if rect.width() < 1.0 || rect.height() < 1.0 {
            return;
        }
        let ppp = ui.ctx().pixels_per_point();
        let max_side = ui.ctx().input(|i| i.max_texture_side).max(64);
        let rows = ((rect.height() * ppp).round() as usize).clamp(MIN_ROWS, MAX_ROWS.min(max_side));
        if rows != self.ring.height() {
            self.ring.set_height(rows);
            self.full_upload = true;
        }
        let cols = view_columns(self.ring.width(), view.0, view.1);
        let px = ((rect.width() * ppp) as usize).clamp(1, MAX_COLUMNS.min(max_side));
        let shown = (cols.clone(), cols.len().min(px));
        if shown != self.shown {
            self.shown = shown;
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
        // the texture covers whole columns: it can reach past the view edges
        let w = self.ring.width() as f64;
        let span = (view.1 - view.0).max(1e-12);
        let x_of =
            |col: usize| rect.left() + ((col as f64 / w - view.0) / span) as f32 * rect.width();
        let (left, right) = (x_of(cols.start), x_of(cols.end));
        // storage rows head..h are the newest and go on top, then 0..head
        let h = self.ring.height() as f32;
        let head = self.ring.head() as f32;
        let split = rect.top() + rect.height() * (h - head) / h;
        let white = Color32::WHITE;
        painter.image(
            tex.id(),
            Rect::from_min_max(pos2(left, rect.top()), pos2(right, split)),
            Rect::from_min_max(pos2(0.0, head / h), pos2(1.0, 1.0)),
            white,
        );
        if head > 0.0 {
            painter.image(
                tex.id(),
                Rect::from_min_max(pos2(left, split), pos2(right, rect.bottom())),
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
        let s = vec![-50.0f32; 8192];
        assert!(w.feed(&s, 1));
        assert!(!w.feed(&s, 1));
        assert_eq!(w.ring.width(), RING_COLUMNS);
        assert!(w.feed(&s[..512], 2));
        assert_eq!(w.ring.width(), 512);
        assert!(!w.feed(&[], 3));
    }

    #[test]
    fn columns_of_a_view() {
        assert_eq!(view_columns(1000, 0.0, 1.0), 0..1000);
        assert_eq!(view_columns(1000, 0.25, 0.5), 250..500);
        // part columns are whole columns
        assert_eq!(view_columns(1000, 0.2504, 0.2506), 250..251);
        assert_eq!(view_columns(1000, 0.9999, 1.5), 999..1000);
        assert_eq!(view_columns(1000, f64::NAN, 1.0), 0..1000);
        assert_eq!(view_columns(0, 0.0, 1.0), 0..1);
    }

    #[test]
    fn row_of_the_view() {
        let mut w = Waterfall::default();
        let mut s = vec![-100.0f32; 1000];
        s[300] = -10.0;
        w.feed(&s, 1);
        w.shown = (250..350, 50);
        w.render_row(w.ring.head(), -100.0, 0.0);
        assert_eq!(w.scratch.len(), 50);
        // bin 300 is column 25 of the 50
        let bright = w.scratch.iter().position(|&c| c == w.lut[230]);
        assert_eq!(bright, Some(25));
    }

    #[test]
    fn shift_moves_the_rows() {
        let mut r = Ring::new(4, 2);
        r.push(&[1.0, 2.0, 3.0, 4.0]);
        r.shift(1);
        assert_eq!(r.row_by_age(0), &[f32::NEG_INFINITY, 1.0, 2.0, 3.0]);
        r.shift(-2);
        assert_eq!(
            r.row_by_age(0),
            &[2.0, 3.0, f32::NEG_INFINITY, f32::NEG_INFINITY]
        );
        r.shift(9);
        assert!(r.row_by_age(0).iter().all(|v| *v == f32::NEG_INFINITY));
    }
}
