// SPDX-License-Identifier: GPL-3.0-or-later

//! More bins for a zoomed plot.
//!
//! [`Snapshot::spectrum`](crate::Snapshot::spectrum) has one size for the
//! whole band, so a plot that shows a small part of the band has few bins
//! to draw. The UI tells the engine which part it shows
//! ([`Command::SetSpectrumView`](crate::Command::SetSpectrumView)); the
//! engine then makes a larger FFT of the same samples and publishes its
//! bins of that part as [`Snapshot::detail`](crate::Snapshot::detail). The
//! size follows the zoom: at least [`DETAIL_VIEW_BINS`] bins across the
//! view, held to [`DETAIL_SECONDS`] of samples (a longer frame would show
//! a change of the signal too late).

use crate::deps::{WINDOW_ENBW_BINS, ZoomSpectrum};
use rusty_air_sdr_core::{Complex32, Hz};
use std::ops::Range;
use std::sync::Arc;

/// Least bins of the detail across the view.
pub const DETAIL_VIEW_BINS: usize = 2048;
/// Longest frame of the detail, in seconds of samples.
pub const DETAIL_SECONDS: f64 = 0.5;
/// Largest FFT of the detail.
pub const DETAIL_MAX_SIZE: usize = 1 << 18;

/// A finer spectrum of the part of the band that the UI shows.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SpectrumDetail {
    /// Power in dBFS, one value per bin, low frequency first. The scale is
    /// the one of `Snapshot::spectrum`; the bins are narrower, so noise
    /// reads lower (see `rbw_hz`) and a carrier reads the same.
    pub spectrum: Vec<f32>,
    /// The part of the band that `spectrum` covers: its low and high edge
    /// as fractions of the band (0 = centre - rate/2, 1 = centre + rate/2).
    /// It is wider than the view that was asked for, so a small pan stays
    /// inside it.
    pub span: (f64, f64),
    /// Size of the FFT (bins over the whole band).
    pub fft_size: usize,
    /// Resolution bandwidth of one bin, Hz.
    pub rbw_hz: f64,
    /// `Snapshot::spectrum_seq` of the frame made at the same time.
    pub seq: u64,
}

/// The largest FFT of the detail at `rate`.
pub fn detail_max_size(rate: f64) -> usize {
    // a rate that is not a number gives the smallest size
    let seconds = if rate.is_finite() { rate * DETAIL_SECONDS } else { 0.0 };
    let most = (seconds.min(DETAIL_MAX_SIZE as f64) as usize).max(256);
    // the power of two at or below `most`
    1 << most.ilog2()
}

/// The FFT size for a plot that shows the part `view` of the band (low and
/// high edge, fractions of the band), or None when the spectrum of `base`
/// bins is as fine.
pub fn detail_size(base: usize, rate: f64, view: (f64, f64)) -> Option<usize> {
    let width = view.1 - view.0;
    if !(width > 0.0 && width < 1.0 && rate.is_finite() && rate > 0.0) {
        return None;
    }
    let want = (DETAIL_VIEW_BINS as f64 / width).min(DETAIL_MAX_SIZE as f64).ceil() as usize;
    let n = want.next_power_of_two().min(detail_max_size(rate));
    (n > base).then_some(n)
}

/// The bins of an FFT of `n` bins to publish for `view`: the view and half
/// its width on each side. The window `old` stays while the view (and a
/// little room) is inside it and it is not much too wide, so that a pan
/// does not move the window with each frame.
fn window(n: usize, view: (f64, f64), old: Option<Range<usize>>) -> Range<usize> {
    let a = ((view.0 * n as f64).floor().max(0.0) as usize).min(n.saturating_sub(1));
    let b = ((view.1 * n as f64).ceil().max(0.0) as usize).clamp(a + 1, n.max(a + 1));
    let len = b - a;
    if let Some(o) = old
        && o.start <= a.saturating_sub(len / 8)
        && o.end >= (b + len / 8).min(n)
        && o.len() <= 3 * len
    {
        return o;
    }
    a.saturating_sub(len / 2)..(b + len / 2).min(n)
}

/// The detail of the worker: the view asked for and the frames made.
#[derive(Debug, Default)]
pub(crate) struct Detail {
    view: Option<(f64, f64)>,
    zoom: Option<ZoomSpectrum>,
    /// The bins published last, and the FFT size they are of.
    window: Option<(usize, Range<usize>)>,
    out: Option<Arc<SpectrumDetail>>,
}

impl Detail {
    /// `Command::SetSpectrumView`.
    pub fn set_view(&mut self, view: Option<(f64, f64)>) {
        self.view = view
            .map(|(lo, hi)| (lo.clamp(0.0, 1.0), hi.clamp(0.0, 1.0)))
            .filter(|(lo, hi)| hi > lo && hi - lo < 1.0);
        if self.view.is_none() {
            // the whole band: no samples are kept
            *self = Detail::default();
        }
    }

    pub fn push(&mut self, block: &[Complex32]) {
        if let Some(z) = self.zoom.as_mut() {
            z.push(block);
        }
    }

    /// The samples changed their frequency (a retune): start again.
    pub fn reset(&mut self) {
        if let Some(z) = self.zoom.as_mut() {
            z.reset();
        }
        self.out = None;
    }

    /// Make the detail that goes with the spectrum frame `seq` of `base`
    /// bins. `shift`: the DC shift (its wrapped edge is made flat, as in
    /// the spectrum). True when there is a new detail (or it went away).
    pub fn frame(&mut self, base: usize, rate: f64, shift: Hz, seq: u64, averaging: f32) -> bool {
        let Some(view) = self.view else {
            return false;
        };
        let cap = detail_max_size(rate);
        if cap <= base {
            self.zoom = None;
            return self.out.take().is_some();
        }
        if self.zoom.as_ref().is_none_or(|z| z.capacity() != cap) {
            let mut z = ZoomSpectrum::new(cap);
            z.set_averaging(averaging);
            self.zoom = Some(z);
            self.out = None;
        }
        let Some(z) = self.zoom.as_mut() else {
            return false;
        };
        let Some(n) = detail_size(base, rate, view) else {
            return self.out.take().is_some();
        };
        z.set_size(n);
        if !z.frame() {
            // not enough samples yet: the last detail stays
            return false;
        }
        let old = self.window.take().filter(|w| w.0 == n).map(|w| w.1);
        let bins = window(n, view, old);
        let mut spectrum = z.db(bins.clone());
        blank_wrapped(&mut spectrum, bins.start, n, rate, shift);
        self.out = Some(Arc::new(SpectrumDetail {
            spectrum,
            span: (bins.start as f64 / n as f64, bins.end as f64 / n as f64),
            fft_size: n,
            rbw_hz: rate / n as f64 * WINDOW_ENBW_BINS,
            seq,
        }));
        self.window = Some((n, bins));
        true
    }

    pub fn out(&self) -> Option<Arc<SpectrumDetail>> {
        self.out.clone()
    }
}

/// As the worker's `dc::blank_wrapped`, for the bins `first..` of `n`.
fn blank_wrapped(db: &mut [f32], first: usize, n: usize, rate: f64, shift: Hz) {
    if shift == 0.0 || n == 0 || rate <= 0.0 {
        return;
    }
    let (lo, hi) = crate::valid_span(rate, shift);
    let bin = rate / n as f64;
    let valid = |i: usize| {
        let f = ((first + i) as f64 - (n / 2) as f64) * bin;
        f >= lo && f <= hi
    };
    let floor = (0..db.len()).filter(|&i| valid(i) && db[i].is_finite()).map(|i| db[i]).fold(f32::INFINITY, f32::min);
    let floor = if floor.is_finite() { floor } else { -200.0 };
    for (i, v) in db.iter_mut().enumerate() {
        if !valid(i) {
            *v = floor;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_size_follows_the_zoom_and_the_rate() {
        // 2.4 Msps, 8192 bins: zoom 2 and 4 need no more, zoom 8 does
        let v = |zoom: f64| (0.5 - 0.5 / zoom, 0.5 + 0.5 / zoom);
        assert_eq!(detail_size(8192, 2.4e6, v(1.0)), None);
        assert_eq!(detail_size(8192, 2.4e6, v(4.0)), None);
        assert_eq!(detail_size(8192, 2.4e6, v(8.0)), Some(16384));
        assert_eq!(detail_size(8192, 2.4e6, v(64.0)), Some(131_072));
        assert_eq!(detail_size(2048, 2.4e6, v(2.0)), Some(4096));
        // every size shows 2048 bins or more
        for zoom in [3.0, 9.5, 33.0, 64.0] {
            let n = detail_size(256, 2.4e6, v(zoom)).unwrap();
            assert!(n as f64 / zoom >= 2048.0, "{zoom}: {n}");
        }
        // a slow source: at most half a second of samples
        assert_eq!(detail_max_size(48_000.0), 16384);
        assert_eq!(detail_size(8192, 48_000.0, v(64.0)), Some(16384));
        assert_eq!(detail_size(16384, 48_000.0, v(64.0)), None);
        assert_eq!(detail_max_size(20e6), DETAIL_MAX_SIZE);
        assert_eq!(detail_max_size(f64::NAN), 256);
        assert_eq!(detail_size(8192, 0.0, v(8.0)), None);
        assert_eq!(detail_size(8192, 2.4e6, (0.6, 0.4)), None);
        assert_eq!(detail_size(8192, 2.4e6, (0.5, 0.5 + 1e-12)), Some(DETAIL_MAX_SIZE));
    }

    #[test]
    fn the_window_has_room_and_stays_for_a_small_pan() {
        let n = 16384;
        let w = window(n, (0.5, 0.625), None);
        assert_eq!(w, 7168..11264);
        // a pan by a quarter of the view: the same window
        assert_eq!(window(n, (0.53, 0.655), Some(w.clone())), w);
        // a pan by the whole view: a new one around the view
        let far = window(n, (0.625, 0.75), Some(w.clone()));
        assert_eq!(far, 9216..13312);
        // a much smaller view: the window gets smaller too
        assert_eq!(window(n, (0.55, 0.56), Some(w.clone())).len(), 329);
        // the edges of the band
        assert_eq!(window(n, (0.0, 0.125), None), 0..3072);
        assert_eq!(window(n, (0.0, 0.125), Some(0..3072)), 0..3072);
        assert_eq!(window(n, (0.9, 1.0), None).end, n);
        assert_eq!(window(0, (0.0, 1.0), None), 0..0);
    }

    #[test]
    fn frames_follow_the_view() {
        let rate = 2.4e6;
        let x: Vec<Complex32> = (0..24_000)
            .map(|i| {
                let ph = std::f64::consts::TAU * 150_000.0 * i as f64 / rate;
                Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        let mut d = Detail::default();
        // no view: nothing is kept and nothing is made
        d.push(&x);
        assert!(!d.frame(8192, rate, 0.0, 1, 0.5));
        assert!(d.out().is_none() && d.zoom.is_none());

        d.set_view(Some((0.55, 0.575))); // zoom 40 around +150 kHz
        assert!(!d.frame(8192, rate, 0.0, 2, 0.5), "no samples yet");
        for _ in 0..6 {
            d.push(&x);
        }
        assert!(d.frame(8192, rate, 0.0, 3, 0.5));
        let o = d.out().unwrap();
        assert_eq!((o.fft_size, o.seq), (131_072, 3));
        assert!(o.span.0 <= 0.55 && o.span.1 >= 0.575);
        assert!((o.rbw_hz - rate / 131_072.0 * WINDOW_ENBW_BINS).abs() < 1e-9);
        // the tone is where the span says, at 0 dBFS (12 phase steps of the block do not line up: about)
        let (imax, top) = o.spectrum.iter().enumerate().fold((0, f32::MIN), |m, (i, &v)| if v > m.1 { (i, v) } else { m });
        let frac = o.span.0 + (imax as f64 + 0.5) / o.spectrum.len() as f64 * (o.span.1 - o.span.0);
        assert!(((frac - 0.5) * rate - 150_000.0).abs() < 2.0 * rate / 131_072.0, "{frac}");
        assert!(top > -3.0 && top < 0.5, "{top}");

        // a wider view at once (the samples are there), then the whole band
        d.set_view(Some((0.4, 0.6)));
        assert!(d.frame(8192, rate, 0.0, 4, 0.5));
        assert_eq!(d.out().unwrap().fft_size, 16384);
        d.set_view(Some((0.3, 0.7)));
        assert!(d.frame(8192, rate, 0.0, 5, 0.5), "the detail goes away");
        assert!(d.out().is_none());
        d.set_view(Some((0.4, 0.6)));
        d.reset();
        assert!(!d.frame(8192, rate, 0.0, 6, 0.5));
        d.set_view(Some((f64::NAN, 0.5)));
        assert!(d.view.is_none() && d.zoom.is_none());
        d.set_view(Some((-1.0, 2.0)));
        assert!(d.view.is_none());
    }

    #[test]
    fn the_wrapped_edge_is_flat() {
        // 1 Msps, shift +100 kHz: the top 100 kHz are not valid
        let n = 1000;
        let mut db: Vec<f32> = (0..200).map(|i| -(i as f32)).collect();
        blank_wrapped(&mut db, 800, n, 1e6, 100e3);
        assert_eq!(db[100], -100.0);
        assert!(db[101..].iter().all(|&v| v == -100.0));
        let mut all = vec![-5.0f32; 50];
        blank_wrapped(&mut all, 950, n, 1e6, 100e3);
        assert!(all.iter().all(|&v| v == -200.0));
        let mut same = vec![-5.0f32; 50];
        blank_wrapped(&mut same, 950, n, 1e6, 0.0);
        assert_eq!(same, vec![-5.0f32; 50]);
    }
}
