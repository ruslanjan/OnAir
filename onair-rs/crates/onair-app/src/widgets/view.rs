// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frequency view of the spectrum and the waterfall: which part of the
//! source's band is on the screen. The view is a zoom factor (1 = the whole
//! band) and a pan (the view centre minus the band centre, in Hz). It is not
//! tied to FFT bins, so a pan or a zoom moves the picture smoothly.

use super::spectrum::Band;
use onair_core::Hz;
use std::ops::Range;

/// The view can not show less than this many FFT bins.
pub const MIN_VIEW_BINS: f64 = 16.0;

/// Zoom and pan of the frequency axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FreqView {
    /// 1 = the whole band.
    pub zoom: f32,
    /// View centre minus band centre, Hz.
    pub pan: Hz,
}

impl Default for FreqView {
    fn default() -> Self {
        FreqView {
            zoom: 1.0,
            pan: 0.0,
        }
    }
}

fn sane_zoom(zoom: f32, max_zoom: f32) -> f32 {
    if zoom.is_finite() {
        zoom.clamp(1.0, max_zoom.max(1.0))
    } else {
        1.0
    }
}

impl FreqView {
    /// The same view with a valid zoom and a pan that keeps it inside `band`.
    pub fn clamped(self, band: Band, max_zoom: f32) -> FreqView {
        let zoom = sane_zoom(self.zoom, max_zoom);
        if !(band.rate.is_finite() && band.rate > 0.0) {
            return FreqView { zoom, pan: 0.0 };
        }
        let room = (band.rate - band.rate / f64::from(zoom)) / 2.0;
        let pan = if self.pan.is_finite() {
            self.pan.clamp(-room, room)
        } else {
            0.0
        };
        FreqView { zoom, pan }
    }

    /// The part of `band` on the screen (the view must be clamped).
    pub fn visible(self, band: Band) -> Band {
        Band {
            center: band.center + self.pan,
            rate: band.rate / f64::from(self.zoom.max(1.0)),
        }
    }

    /// Zoom by `factor` (> 1 = closer) and keep the frequency `anchor` at the
    /// same place on the screen (the frequency under the pointer).
    pub fn zoom_at(self, band: Band, factor: f32, anchor: Hz, max_zoom: f32) -> FreqView {
        if !(factor.is_finite() && factor > 0.0 && anchor.is_finite()) {
            return self;
        }
        let old = self.visible(band);
        let zoom = sane_zoom(self.zoom * factor, max_zoom);
        let rate = band.rate / f64::from(zoom);
        // the anchor keeps its fraction of the view width
        let frac = if old.rate > 0.0 {
            (anchor - old.lo()) / old.rate
        } else {
            0.5
        };
        let lo = anchor - frac * rate;
        FreqView {
            zoom,
            pan: lo + rate / 2.0 - band.center,
        }
        .clamped(band, max_zoom)
    }

    /// Move the view by `delta` Hz (positive = to higher frequencies).
    pub fn panned(self, band: Band, delta: Hz, max_zoom: f32) -> FreqView {
        FreqView {
            zoom: self.zoom,
            pan: self.pan + delta,
        }
        .clamped(band, max_zoom)
    }

    /// When `freq` is not on the screen, centre the view on it.
    pub fn following(self, band: Band, freq: Hz, max_zoom: f32) -> FreqView {
        let v = self.visible(band);
        if (v.lo()..=v.hi()).contains(&freq) {
            self
        } else {
            FreqView {
                zoom: self.zoom,
                pan: freq - band.center,
            }
            .clamped(band, max_zoom)
        }
    }
}

/// The highest zoom that still shows [`MIN_VIEW_BINS`] of `bins` bins.
pub fn max_zoom_for(bins: usize, limit: f32) -> f32 {
    ((bins as f64 / MIN_VIEW_BINS) as f32).clamp(1.0, limit.max(1.0))
}

/// The bins of a spectrum of `n` bins over `band` that touch `view` (one
/// spare bin on each side, so the trace reaches the edges of the plot).
pub fn bin_range(band: Band, n: usize, view: Band) -> Range<usize> {
    if n == 0 || !(band.rate.is_finite() && band.rate > 0.0) {
        return 0..n;
    }
    let bin = band.rate / n as f64;
    let a = ((view.lo() - band.lo()) / bin).floor() - 1.0;
    let b = ((view.hi() - band.lo()) / bin).ceil() + 1.0;
    let a = a.clamp(0.0, n as f64) as usize;
    let b = b.clamp(0.0, n as f64) as usize;
    a..b.max(a)
}

/// The band that `bins` of a spectrum of `n` bins over `band` cover.
pub fn bins_band(band: Band, n: usize, bins: &Range<usize>) -> Band {
    if n == 0 {
        return band;
    }
    let bin = band.rate / n as f64;
    let lo = band.lo() + bins.start as f64 * bin;
    let rate = bins.len() as f64 * bin;
    Band {
        center: lo + rate / 2.0,
        rate,
    }
}

/// Whole steps of a mouse wheel. A wheel with notches gives one step per
/// notch; a touch pad gives small movements, which add up in `acc` until
/// they make a step (`points_per_step` points).
pub fn wheel_steps(acc: &mut f32, lines: f32, points: f32, points_per_step: f32) -> i32 {
    let mut steps = lines.round() as i32;
    if points != 0.0 && points_per_step > 0.0 {
        if *acc != 0.0 && acc.signum() != points.signum() {
            *acc = 0.0;
        }
        *acc += points / points_per_step;
        let whole = acc.trunc();
        *acc -= whole;
        steps += whole as i32;
    }
    steps
}

#[cfg(test)]
mod tests {
    use super::*;

    const B: Band = Band {
        center: 100e6,
        rate: 2e6,
    };

    #[test]
    fn whole_band_at_zoom_one() {
        let v = FreqView {
            zoom: 1.0,
            pan: 5e5,
        }
        .clamped(B, 64.0);
        assert_eq!(v, FreqView::default());
        assert_eq!(v.visible(B), B);
        let v = FreqView {
            zoom: f32::NAN,
            pan: f64::NAN,
        }
        .clamped(B, 64.0);
        assert_eq!(v, FreqView::default());
        assert_eq!(
            FreqView {
                zoom: 500.0,
                pan: 0.0
            }
            .clamped(B, 64.0)
            .zoom,
            64.0
        );
    }

    #[test]
    fn pan_stays_in_band() {
        let v = FreqView {
            zoom: 4.0,
            pan: 0.0,
        };
        assert_eq!(
            v.visible(B),
            Band {
                center: 100e6,
                rate: 5e5
            }
        );
        let r = v.panned(B, 1e5, 64.0);
        assert_eq!(r.pan, 1e5);
        let r = v.panned(B, 9e9, 64.0);
        assert_eq!(r.visible(B).hi(), B.hi());
        let l = v.panned(B, -9e9, 64.0);
        assert_eq!(l.visible(B).lo(), B.lo());
    }

    #[test]
    fn zoom_keeps_the_anchor() {
        let v = FreqView {
            zoom: 2.0,
            pan: 0.0,
        };
        // the anchor is at 3/4 of the view (99.5 .. 100.5 MHz)
        let anchor = 100.25e6;
        let z = v.zoom_at(B, 2.0, anchor, 64.0);
        assert_eq!(z.zoom, 4.0);
        let vis = z.visible(B);
        assert!(((anchor - vis.lo()) / vis.rate - 0.75).abs() < 1e-9);
        // zoom out to the whole band
        let out = z.zoom_at(B, 0.01, anchor, 64.0);
        assert_eq!(out, FreqView::default());
        // a bad factor changes nothing
        assert_eq!(v.zoom_at(B, f32::NAN, anchor, 64.0), v);
        assert_eq!(v.zoom_at(B, 0.0, anchor, 64.0), v);
    }

    #[test]
    fn follow_only_when_out_of_view() {
        let v = FreqView {
            zoom: 4.0,
            pan: 0.0,
        };
        assert_eq!(v.following(B, 100.2e6, 64.0), v);
        let f = v.following(B, 100.6e6, 64.0);
        assert_eq!(f.visible(B).center, 100.6e6);
        // at the band edge the view stops at the edge
        let f = v.following(B, 100.99e6, 64.0);
        assert_eq!(f.visible(B).hi(), B.hi());
    }

    #[test]
    fn bins_of_a_view() {
        assert_eq!(bin_range(B, 2000, B), 0..2000);
        let v = Band {
            center: 100e6,
            rate: 2e5,
        };
        let r = bin_range(B, 2000, v);
        assert_eq!(r, 899..1101);
        let bb = bins_band(B, 2000, &r);
        assert!(bb.lo() <= v.lo() && bb.hi() >= v.hi());
        assert!((bb.lo() - 99.899e6).abs() < 1e-3);
        assert_eq!(bin_range(B, 0, v), 0..0);
        assert_eq!(max_zoom_for(1024, 64.0), 64.0);
        assert_eq!(max_zoom_for(256, 64.0), 16.0);
        assert_eq!(max_zoom_for(0, 64.0), 1.0);
    }

    #[test]
    fn wheel() {
        let mut acc = 0.0;
        assert_eq!(wheel_steps(&mut acc, 1.0, 0.0, 40.0), 1);
        assert_eq!(wheel_steps(&mut acc, -3.0, 0.0, 40.0), -3);
        // a touch pad: 100 points are 2 steps, 20 points stay for later
        assert_eq!(wheel_steps(&mut acc, 0.0, 100.0, 40.0), 2);
        assert_eq!(wheel_steps(&mut acc, 0.0, 20.0, 40.0), 1);
        // a turn the other way drops what was left
        assert_eq!(wheel_steps(&mut acc, 0.0, 15.0, 40.0), 0);
        assert_eq!(wheel_steps(&mut acc, 0.0, -30.0, 40.0), 0);
        assert_eq!(wheel_steps(&mut acc, 0.0, -30.0, 40.0), -1);
    }
}
