// SPDX-License-Identifier: GPL-3.0-or-later

//! The finer history of the waterfall for a zoomed view.
//!
//! The engine publishes a finer spectrum of the part of the band on the
//! screen (`Snapshot::detail`). The waterfall keeps a second ring for that
//! part: [`Fine`]. It has a row for each row of the ring of the whole band
//! (the same height and the same newest row), so when the part changes it
//! is made again from the old fine rows where they cover it and from the
//! rows of the whole band elsewhere. Old rows are then as sharp as they
//! were recorded; new rows are sharp.

use super::waterfall::{RING_COLUMNS, Ring, reduce_max};

/// What a level of noise changes by when the FFT grows from `from` to `to`
/// bins (dB): the bins get narrower, so each holds less noise.
pub fn noise_gain_db(from: usize, to: usize) -> f32 {
    if from == 0 || to == 0 { 0.0 } else { -10.0 * (to as f32 / from as f32).log10() }
}

/// True when the part `span` of the band holds the part `view` (fractions).
pub fn covers(span: (f64, f64), view: (f64, f64)) -> bool {
    span.1 > span.0 && span.0 <= view.0 + 1e-9 && span.1 >= view.1 - 1e-9
}

/// Draw the row `src` (it covers the part `src_span` of the band) into
/// `dst` (the part `dst_span`), plus `add_db`. A column of `dst` gets the
/// maximum of the columns of `src` that it covers (the nearest one when
/// `src` is coarser). Columns of `dst` outside `src_span` keep their value.
pub fn remap(src: &[f32], src_span: (f64, f64), dst_span: (f64, f64), add_db: f32, dst: &mut [f32]) {
    let (sw, dw) = (src_span.1 - src_span.0, dst_span.1 - dst_span.0);
    if src.is_empty() || dst.is_empty() || !(sw > 0.0 && dw > 0.0) {
        return;
    }
    let col = dw / dst.len() as f64;
    let k = src.len() as f64 / sw;
    for (i, d) in dst.iter_mut().enumerate() {
        let lo = dst_span.0 + i as f64 * col;
        let mid = lo + col / 2.0;
        if mid < src_span.0 || mid >= src_span.1 {
            continue;
        }
        let a = (((lo - src_span.0) * k + 1e-6).floor().max(0.0) as usize).min(src.len() - 1);
        let b = (((lo + col - src_span.0) * k - 1e-6).ceil().max(0.0) as usize).clamp(a + 1, src.len());
        *d = src[a..b].iter().copied().filter(|v| !v.is_nan()).fold(f32::NEG_INFINITY, f32::max) + add_db;
    }
}

/// The finer spectrum of one frame (`Snapshot::detail`).
#[derive(Debug, Clone, Copy)]
pub struct DetailRow<'a> {
    pub db: &'a [f32],
    /// The part of the band it covers (fractions).
    pub span: (f64, f64),
    /// Size of its FFT (bins over the whole band).
    pub fft: usize,
    /// It was made with the spectrum frame that is fed now.
    pub fresh: bool,
}

/// The history of a part of the band, finer than the ring of the band.
#[derive(Debug, Clone)]
pub struct Fine {
    pub ring: Ring,
    pub span: (f64, f64),
    pub fft: usize,
}

impl Fine {
    /// Columns of the fine ring for a detail of `bins` bins.
    pub fn width_for(bins: usize) -> usize {
        bins.clamp(1, RING_COLUMNS)
    }

    /// True when this history is the one for `d`.
    pub fn is_for(&self, d: &DetailRow<'_>) -> bool {
        self.span == d.span && self.fft == d.fft && self.ring.width() == Fine::width_for(d.db.len())
    }

    /// The history for `d` from `coarse` (the ring of the whole band, made
    /// with an FFT of `coarse_fft` bins) and from the fine history before.
    pub fn rebuild(coarse: &Ring, coarse_fft: usize, old: Option<Fine>, d: &DetailRow<'_>) -> Fine {
        let mut ring = coarse.like(Fine::width_for(d.db.len()));
        let old = old.filter(|o| o.ring.height() == ring.height() && o.ring.head() == ring.head());
        let gain = noise_gain_db(coarse_fft, d.fft);
        for r in 0..ring.height() {
            let dst = ring.stored_row_mut(r);
            remap(coarse.stored_row(r), (0.0, 1.0), d.span, gain, dst);
            if let Some(o) = &old {
                remap(o.ring.stored_row(r), o.span, d.span, noise_gain_db(o.fft, d.fft), dst);
            }
        }
        Fine { ring, span: d.span, fft: d.fft }
    }

    /// Add the row of a frame: the detail when it is of this frame, else
    /// the row of the whole band (`coarse`, from an FFT of `coarse_fft` bins).
    pub fn push(&mut self, coarse: &[f32], coarse_fft: usize, d: &DetailRow<'_>) {
        if d.fresh {
            self.ring.push(&reduce_max(d.db, self.ring.width()));
        } else {
            let mut row = vec![f32::NEG_INFINITY; self.ring.width()];
            remap(coarse, (0.0, 1.0), self.span, noise_gain_db(coarse_fft, self.fft), &mut row);
            self.ring.push(&row);
        }
    }

    /// The part `view` of the band as a part of this history, when the
    /// history covers it.
    pub fn local(&self, view: (f64, f64)) -> Option<(f64, f64)> {
        let w = self.span.1 - self.span.0;
        covers(self.span, view).then(|| ((view.0 - self.span.0) / w, (view.1 - self.span.0) / w))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn remap_rows() {
        // coarser to finer: each source column fills the columns under it
        let src = [1.0, 2.0, 3.0, 4.0];
        let mut dst = [0.0f32; 4];
        remap(&src, (0.0, 1.0), (0.25, 0.75), 0.0, &mut dst);
        assert_eq!(dst, [2.0, 2.0, 3.0, 3.0]);
        // finer to coarser: the maximum, plus the gain
        let mut dst = [0.0f32; 2];
        remap(&[1.0, 5.0, 2.0, f32::NAN], (0.0, 1.0), (0.0, 1.0), -3.0, &mut dst);
        assert_eq!(dst, [2.0, -1.0]);
        // only the part that the source covers is written
        let mut dst = [9.0f32; 4];
        remap(&[1.0, 2.0], (0.5, 1.0), (0.0, 1.0), 0.0, &mut dst);
        assert_eq!(dst, [9.0, 9.0, 1.0, 2.0]);
        // the same grid: a copy
        let mut dst = [0.0f32; 3];
        remap(&[7.0, 8.0, 9.0], (0.2, 0.5), (0.2, 0.5), 0.0, &mut dst);
        assert_eq!(dst, [7.0, 8.0, 9.0]);
        // nothing to do
        remap(&[], (0.0, 1.0), (0.0, 1.0), 0.0, &mut dst);
        remap(&[1.0], (0.5, 0.5), (0.0, 1.0), 0.0, &mut dst);
        remap(&[1.0], (0.0, 1.0), (0.0, 1.0), 0.0, &mut []);
        assert_eq!(dst, [7.0, 8.0, 9.0]);
    }

    #[test]
    fn gains_and_covers() {
        assert!((noise_gain_db(8192, 131_072) + 12.04).abs() < 0.01);
        assert_eq!(noise_gain_db(4096, 4096), 0.0);
        assert_eq!(noise_gain_db(0, 4096), 0.0);
        assert!(covers((0.25, 0.75), (0.25, 0.5)));
        assert!(covers((0.0, 1.0), (0.0, 1.0)));
        assert!(!covers((0.25, 0.75), (0.2, 0.5)));
        assert!(!covers((0.5, 0.5), (0.5, 0.5)));
    }

    #[test]
    fn the_fine_history_is_made_from_what_there_is() {
        // the band: 8 columns, 2 rows; a carrier in column 5 of the older row
        let mut coarse = Ring::new(8, 2);
        let mut old_row = [-90.0f32; 8];
        old_row[5] = -20.0;
        coarse.push(&old_row);
        coarse.push(&[-90.0; 8]);
        // the detail: the upper half of the band, 8 bins of an FFT of 16
        let db = [-93.0f32, -93.0, -93.0, -30.0, -93.0, -93.0, -93.0, -93.0];
        let d = DetailRow { db: &db, span: (0.5, 1.0), fft: 16, fresh: true };
        let mut f = Fine::rebuild(&coarse, 8, None, &d);
        assert!(f.is_for(&d));
        assert_eq!((f.ring.width(), f.ring.height(), f.ring.head()), (8, 2, coarse.head()));
        // the old row is the coarse one, twice as wide and 3 dB down
        let want: Vec<f32> = [-90.0, -90.0, -20.0, -20.0, -90.0, -90.0, -90.0, -90.0].iter().map(|v| v - 3.0103).collect();
        assert!(f.ring.row_by_age(1).iter().zip(&want).all(|(a, b)| (a - b).abs() < 1e-3));
        // a fresh frame is sharp; one that is not of this frame is the coarse row
        coarse.push(&[-90.0; 8]);
        f.push(&[-90.0; 8], 8, &d);
        assert_eq!(f.ring.row_by_age(0), &db);
        coarse.push(&old_row);
        f.push(&old_row, 8, &DetailRow { fresh: false, ..d });
        assert!((f.ring.row_by_age(0)[2] + 23.0103).abs() < 1e-3);
        assert_eq!(f.ring.head(), coarse.head());

        // the view moves: the rows that the old history has stay sharp
        coarse.push(&[-90.0; 8]);
        f.push(&[-90.0; 8], 8, &d);
        let d2 = DetailRow { db: &db, span: (0.25, 0.75), fft: 16, fresh: true };
        assert!(!f.is_for(&d2));
        let g = Fine::rebuild(&coarse, 8, Some(f), &d2);
        let newest = g.ring.row_by_age(0);
        // columns 0..4 are from the band (0.25..0.5), columns 4..8 are the old detail (0.5..0.75)
        assert!(newest[..4].iter().all(|v| (v + 93.0103).abs() < 1e-3));
        assert_eq!(&newest[4..], &db[..4]);
        assert_eq!(g.local((0.25, 0.5)), Some((0.0, 0.5)));
        assert_eq!(g.local((0.2, 0.5)), None);
    }
}
