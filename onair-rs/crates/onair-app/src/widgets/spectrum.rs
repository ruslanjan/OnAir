// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The spectrum plot (egui_plot): power in dBFS against frequency in MHz,
//! optional peak hold, the channel marker, and click or drag to tune.

use super::waterfall::reduce_max;
use crate::format::{format_freq, mode_band, offset_from_pixel};
use egui::{Color32, Stroke, Ui};
use egui_plot::{HoverPosition, Line, Plot, PlotPoint, PlotPoints, Span, Text, VLine};
use onair_core::{Hz, ModeId};

/// Frequency span of the plot: the source's band.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Band {
    pub center: Hz,
    pub rate: f64,
}

impl Band {
    pub fn lo(&self) -> Hz {
        self.center - self.rate / 2.0
    }
    pub fn hi(&self) -> Hz {
        self.center + self.rate / 2.0
    }
    /// Frequency of bin `i` of `n` (DC in the middle, bin centres).
    pub fn bin_freq(&self, i: usize, n: usize) -> Hz {
        self.lo() + (i as f64 + 0.5) * self.rate / n.max(1) as f64
    }
}

/// Noise floor and peak of a spectrum: the 20th percentile and the maximum.
/// None for an empty or all-NaN spectrum.
pub fn floor_and_peak(spec: &[f32]) -> Option<(f32, f32)> {
    let mut v: Vec<f32> = spec.iter().copied().filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return None;
    }
    v.sort_by(f32::total_cmp);
    Some((v[v.len() / 5], v[v.len() - 1]))
}

/// Display ranges that follow the floor: the spectrum from 10 dB under the
/// floor to 10 dB over the peak (at least 40 dB), the waterfall from the
/// floor (plus 2 dB, so the noise stays dark) to 50 dB over it.
pub fn auto_ranges(floor: f32, peak: f32) -> ((f32, f32), (f32, f32)) {
    let lo = floor - 10.0;
    let hi = (peak + 10.0).max(lo + 40.0);
    ((lo, hi), (floor + 2.0, floor + 50.0))
}

/// Peak hold: keep the larger value of each bin. Resets when the size changes.
pub fn update_peak(peak: &mut Vec<f32>, spec: &[f32]) {
    if peak.len() != spec.len() {
        peak.clear();
        peak.extend_from_slice(spec);
        return;
    }
    for (p, &s) in peak.iter_mut().zip(spec) {
        if s.is_finite() && (s > *p || !p.is_finite()) {
            *p = s;
        }
    }
}

/// Exponential smoothing of the display range (so it does not flicker).
fn smooth(old: &mut Option<(f32, f32)>, new: (f32, f32), k: f32) -> (f32, f32) {
    let v = match *old {
        Some((a, b)) => (a + (new.0 - a) * k, b + (new.1 - b) * k),
        None => new,
    };
    *old = Some(v);
    v
}

/// Fewest bins a zoomed spectrum shows.
pub const MIN_ZOOM_BINS: usize = 64;

/// The part of the band that a zoom shows: the visible band and its bins.
/// `n` is the count of bins of `band`, `zoom` >= 1, `focus` the frequency to
/// keep in view (Hz, absolute). Zoom 1 is the whole band (panorama).
pub fn zoom_window(band: Band, n: usize, zoom: f32, focus: Hz) -> (Band, std::ops::Range<usize>) {
    if n == 0 || zoom.is_nan() || zoom <= 1.0 || !band.rate.is_finite() || band.rate <= 0.0 {
        return (band, 0..n);
    }
    let width = ((n as f64 / f64::from(zoom)).round() as usize).clamp(MIN_ZOOM_BINS.min(n), n);
    let bin = band.rate / n as f64;
    let focus = if focus.is_finite() { focus } else { band.center };
    let centre_bin = ((focus - band.lo()) / bin).round() as i64;
    let i0 = (centre_bin - width as i64 / 2).clamp(0, (n - width) as i64) as usize;
    let lo = band.lo() + i0 as f64 * bin;
    let rate = width as f64 * bin;
    (Band { center: lo + rate / 2.0, rate }, i0..i0 + width)
}

#[derive(Default)]
pub struct SpectrumView {
    pub peak: Vec<f32>,
    last_seq: Option<u64>,
    spec_range: Option<(f32, f32)>,
    wf_range: Option<(f32, f32)>,
}

/// What the spectrum reports back to the app.
pub struct SpectrumOut {
    /// The user clicked or dragged here (offset from centre, Hz).
    pub tune: Option<Hz>,
    /// Screen x of the low and high band edges (the waterfall lines up with them).
    pub x_range: (f32, f32),
    /// The waterfall range to use (auto or fixed).
    pub wf_range: (f32, f32),
}

pub struct SpectrumParams<'a> {
    pub spectrum: &'a [f32],
    pub seq: u64,
    pub band: Band,
    pub mode: ModeId,
    pub offset: Hz,
    pub peak_hold: bool,
    pub auto_range: bool,
    pub spec_range: (f32, f32),
    pub wf_range: (f32, f32),
    pub height: f32,
    /// Draw the channel label (mode and frequency) and the band edges.
    pub labels: bool,
}

impl SpectrumView {
    pub fn reset_peak(&mut self) {
        self.peak.clear();
    }

    pub fn ui(&mut self, ui: &mut Ui, p: &SpectrumParams<'_>) -> SpectrumOut {
        let new = self.last_seq != Some(p.seq);
        self.last_seq = Some(p.seq);
        if new && p.peak_hold {
            update_peak(&mut self.peak, p.spectrum);
        }
        if !p.peak_hold && !self.peak.is_empty() {
            self.peak.clear();
        }
        let (spec_range, wf_range) = if p.auto_range {
            match floor_and_peak(p.spectrum) {
                Some((f, pk)) if new => {
                    let (s, w) = auto_ranges(f, pk);
                    (smooth(&mut self.spec_range, s, 0.1), smooth(&mut self.wf_range, w, 0.1))
                }
                _ => (self.spec_range.unwrap_or(p.spec_range), self.wf_range.unwrap_or(p.wf_range)),
            }
        } else {
            self.spec_range = None;
            self.wf_range = None;
            (p.spec_range, p.wf_range)
        };

        let band = p.band;
        let (lo, hi) = (band.lo() / 1e6, band.hi() / 1e6);
        let cols = ((ui.available_width() * ui.ctx().pixels_per_point()) as usize).clamp(64, 4096);
        let to_points = |s: &[f32]| -> Vec<[f64; 2]> {
            let r = reduce_max(s, cols);
            let n = r.len();
            r.iter().enumerate().filter(|(_, v)| v.is_finite()).map(|(i, &v)| [band.bin_freq(i, n) / 1e6, f64::from(v)]).collect()
        };
        let trace = to_points(p.spectrum);
        let peak = (p.peak_hold && !self.peak.is_empty()).then(|| to_points(&self.peak));
        let dark = ui.visuals().dark_mode;
        let line_color = if dark { Color32::from_rgb(235, 235, 225) } else { Color32::from_rgb(30, 60, 120) };
        let peak_color = Color32::from_rgb(230, 150, 60);
        let marker = Color32::from_rgba_unmultiplied(120, 170, 255, 50);
        let (b_lo, b_hi) = mode_band(p.mode);
        let ch = (band.center + p.offset) / 1e6;
        let ch_lo = ch + b_lo / 1e6;
        let ch_hi = ch + b_hi / 1e6;
        let floor_y = spec_range.0;

        let resp = Plot::new(("spectrum-plot", 0u8))
            .height(p.height)
            .allow_zoom(false)
            .allow_drag(false)
            .allow_scroll(false)
            .allow_boxed_zoom(false)
            .allow_double_click_reset(false)
            .show_x(false)
            .show_y(false)
            .y_axis_min_width(34.0)
            .x_axis_formatter(|m, _| format!("{:.3}", m.value))
            .y_axis_formatter(|m, _| format!("{:.0}", m.value))
            .label_formatter(|hp| {
                let (HoverPosition::NearDataPoint { position, .. } | HoverPosition::Elsewhere { position }) = hp;
                Some(format!("{}\n{:.1} dB", format_freq(position.x * 1e6), position.y))
            })
            .show(ui, |pu| {
                pu.set_plot_bounds_x(lo..=hi);
                pu.set_plot_bounds_y(f64::from(spec_range.0)..=f64::from(spec_range.1));
                pu.span(Span::new("", ch_lo..=ch_hi).fill(marker).border(Stroke::new(1.0, marker.gamma_multiply(2.0))));
                pu.vline(VLine::new("", ch).color(Color32::from_rgb(255, 90, 80)).width(1.0));
                if p.labels {
                    let top = f64::from(spec_range.1) - f64::from(spec_range.1 - spec_range.0) * 0.06;
                    let text = format!("{}  {}", onair_modes::registry::name(p.mode), format_freq(ch * 1e6));
                    pu.text(
                        Text::new("", PlotPoint::new(ch, top), egui::RichText::new(text).small())
                            .color(Color32::from_rgb(255, 200, 120))
                            .anchor(egui::Align2::CENTER_BOTTOM),
                    );
                }
                if let Some(pk) = peak {
                    pu.line(Line::new("peak", PlotPoints::new(pk)).color(peak_color).width(1.0));
                }
                pu.line(Line::new("spectrum", PlotPoints::new(trace)).color(line_color).width(1.0).fill(floor_y).fill_alpha(0.12));
            });

        let t = &resp.transform;
        let x0 = t.position_from_point_x(lo);
        let x1 = t.position_from_point_x(hi);
        let r = &resp.response;
        let tune = if r.clicked() || r.dragged() {
            r.interact_pointer_pos().map(|pos| offset_from_pixel(pos.x, x0, x1 - x0, band.rate))
        } else {
            None
        };
        SpectrumOut { tune, x_range: (x0, x1), wf_range }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn band_bins() {
        let b = Band { center: 100e6, rate: 2e6 };
        assert_eq!(b.lo(), 99e6);
        assert_eq!(b.hi(), 101e6);
        assert_eq!(b.bin_freq(0, 4), 99.25e6);
        assert_eq!(b.bin_freq(3, 4), 100.75e6);
    }

    #[test]
    fn zoom_windows() {
        let b = Band { center: 100e6, rate: 2.048e6 };
        // zoom 1: the whole band
        let (v, r) = zoom_window(b, 2048, 1.0, 100.5e6);
        assert_eq!((v, r), (b, 0..2048));
        // zoom 4 around the centre
        let (v, r) = zoom_window(b, 2048, 4.0, 100e6);
        assert_eq!(r, 768..1280);
        assert_eq!(v.rate, 512e3);
        assert_eq!(v.center, 100e6);
        // the window stays inside the band
        let (v, r) = zoom_window(b, 2048, 4.0, 101e6);
        assert_eq!(r, 1536..2048);
        assert_eq!(v.hi(), b.hi());
        // at most MIN_ZOOM_BINS bins
        let (_, r) = zoom_window(b, 2048, 1000.0, 100e6);
        assert_eq!(r.len(), MIN_ZOOM_BINS);
        let (_, r) = zoom_window(b, 0, 4.0, 100e6);
        assert_eq!(r, 0..0);
    }

    #[test]
    fn floor() {
        let mut s = vec![-90.0f32; 100];
        s[50] = -20.0;
        s[3] = f32::NAN;
        assert_eq!(floor_and_peak(&s), Some((-90.0, -20.0)));
        assert_eq!(floor_and_peak(&[]), None);
        assert_eq!(floor_and_peak(&[f32::NAN]), None);
        let ((a, b), (c, d)) = auto_ranges(-90.0, -85.0);
        assert_eq!((a, b), (-100.0, -60.0));
        assert_eq!((c, d), (-88.0, -40.0));
    }

    #[test]
    fn peak_hold() {
        let mut p = Vec::new();
        update_peak(&mut p, &[1.0, 2.0]);
        update_peak(&mut p, &[3.0, f32::NAN]);
        assert_eq!(p, vec![3.0, 2.0]);
        update_peak(&mut p, &[0.0]);
        assert_eq!(p, vec![0.0]);
    }
}
