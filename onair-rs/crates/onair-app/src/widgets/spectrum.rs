// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The spectrum plot (egui_plot): power in dBFS against frequency in MHz,
//! optional peak hold and the channel marker. The plot reports the mouse
//! ([`ViewInput`]); the app tunes, zooms and pans with the functions here
//! (as the C++ spectrum: wheel zoom around the pointer, drag to pan, a pan
//! past the band retunes the radio, a click tunes).

use super::waterfall::reduce_max;
use crate::format::{format_freq, mode_band};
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

/// Part of the band on each side of the centre where a click only moves the
/// channel (as the C++ `tunedrag::clickPlan`). A click farther out retunes
/// the radio.
pub const INSIDE_FRAC: f64 = 0.45;

/// What a click or a typed frequency does.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TunePlan {
    /// Only the channel moves: the new offset from the radio's centre.
    Offset(Hz),
    /// The radio retunes: the new centre (the offset becomes 0).
    Center(Hz),
}

/// Where a click on `target` (Hz, absolute) tunes, as the C++
/// `spectrumTune`: inside [`INSIDE_FRAC`] of the band only the channel
/// moves; outside it, the radio centre goes to the target. A source that
/// cannot retune (a file) always moves the channel only.
pub fn tune_plan(target: Hz, center: Hz, rate: f64, can_retune: bool) -> TunePlan {
    let offset = target - center;
    if !can_retune || !rate.is_finite() || offset.abs() < rate * INSIDE_FRAC { TunePlan::Offset(offset) } else { TunePlan::Center(target) }
}

/// The zoom and the focus after a zoom by `factor` (> 1 zooms in) around the
/// frequency at `frac` (0 = left edge, 1 = right edge) of the visible part
/// `vis`. That frequency stays under the pointer. `band` is the whole band.
pub fn zoom_about(band: Band, vis: Band, zoom: f32, factor: f32, frac: f64, max_zoom: f32) -> (f32, Hz) {
    let new_zoom = (zoom * factor).clamp(1.0, max_zoom.max(1.0));
    if !new_zoom.is_finite() || !band.rate.is_finite() || band.rate <= 0.0 {
        return (1.0, band.center);
    }
    let frac = frac.clamp(0.0, 1.0);
    let anchor = vis.lo() + frac * vis.rate;
    let rate = band.rate / f64::from(new_zoom);
    let lo = anchor - frac * rate;
    (new_zoom, lo + rate / 2.0)
}

/// A pan of the visible part `vis` by `dhz` (positive: to higher
/// frequencies). Returns the new focus (the centre of the view) and the part
/// of `dhz` that goes past the edge of the band (0 inside the band). The
/// caller retunes the radio by that part.
pub fn pan(band: Band, vis: Band, dhz: Hz) -> (Hz, Hz) {
    if !dhz.is_finite() {
        return (vis.center, 0.0);
    }
    let want = vis.lo() + dhz;
    let hi = (band.hi() - vis.rate).max(band.lo());
    let lo = want.clamp(band.lo(), hi);
    (lo + vis.rate / 2.0, want - lo)
}

/// A drag that goes past the band: the radio centre moves by `delta`; the
/// channel stays at its frequency, but not nearer to the edge of the new
/// band than [`INSIDE_FRAC`] (as the C++ `tunedrag::dragWithMarker`).
/// Returns the new centre and the new offset.
pub fn drag_retune(center: Hz, channel: Hz, delta: Hz, rate: f64) -> (Hz, Hz) {
    let c = (center + delta).max(0.0);
    let e = rate * INSIDE_FRAC;
    (c, (channel - c).clamp(-e, e))
}

/// The display range after Shift+wheel: the span changes by `1 / factor`
/// around its middle (10 dB to 200 dB).
pub fn zoom_levels(range: (f32, f32), factor: f32) -> (f32, f32) {
    let mid = (range.0 + range.1) / 2.0;
    let span = ((range.1 - range.0) / factor.max(1e-3)).clamp(10.0, 200.0);
    (mid - span / 2.0, mid + span / 2.0)
}

/// Zoom factor of one notch of the mouse wheel.
pub const WHEEL_ZOOM: f32 = 1.25;

/// What the mouse and the keys did on the spectrum or the waterfall in this
/// frame. Positions are fractions of the plot width (0 = left edge).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ViewInput {
    /// The pointer is over the plot: its position.
    pub hover: Option<f64>,
    /// A click (press and release without a drag).
    pub click: Option<f64>,
    pub double_click: bool,
    /// A drag started at this position (where the button went down).
    pub drag_start: Option<f64>,
    /// Movement of the drag in this frame, as a fraction of the plot width.
    pub drag_dx: f64,
    pub dragging: bool,
    /// Wheel notches without a modifier (positive: up, away from the user).
    pub wheel: f32,
    /// Wheel notches with Ctrl (or Cmd).
    pub wheel_ctrl: f32,
    /// Wheel notches with Shift.
    pub wheel_shift: f32,
    /// The Home key while the pointer is over the plot.
    pub home: bool,
}

impl ViewInput {
    /// Reads the input of the plot `r`, whose frequency axis runs from
    /// screen x `x0` to `x1`.
    pub fn read(ui: &Ui, r: &egui::Response, x0: f32, x1: f32) -> ViewInput {
        let w = (x1 - x0).max(1.0);
        let frac = |p: egui::Pos2| f64::from(((p.x - x0) / w).clamp(0.0, 1.0));
        let mut v = ViewInput::default();
        let hovered = r.contains_pointer();
        v.hover = if hovered { r.hover_pos().map(frac) } else { None };
        if r.clicked() {
            v.click = r.interact_pointer_pos().map(frac);
        }
        v.double_click = r.double_clicked();
        if r.drag_started() {
            v.drag_start = ui.input(|i| i.pointer.press_origin()).or_else(|| r.interact_pointer_pos()).map(frac);
        }
        if r.dragged() {
            v.dragging = true;
            // the first frame of a drag counts the movement from the press
            // (egui starts a drag only after a few points)
            let origin = ui.input(|i| i.pointer.press_origin());
            let dx = match (r.drag_started(), origin, r.interact_pointer_pos()) {
                (true, Some(o), Some(p)) => p.x - o.x,
                _ => r.drag_delta().x,
            };
            v.drag_dx = f64::from(dx / w);
        }
        if hovered {
            ui.input(|i| {
                for e in &i.events {
                    match e {
                        egui::Event::MouseWheel { unit, delta, modifiers, .. } => {
                            let d = if delta.y != 0.0 { delta.y } else { delta.x };
                            let notches = match unit {
                                egui::MouseWheelUnit::Line => d,
                                egui::MouseWheelUnit::Point => d / 50.0,
                                egui::MouseWheelUnit::Page => d * 4.0,
                            };
                            if modifiers.shift {
                                v.wheel_shift += notches;
                            } else if modifiers.command || modifiers.ctrl {
                                v.wheel_ctrl += notches;
                            } else {
                                v.wheel += notches;
                            }
                        }
                        egui::Event::Key { key: egui::Key::Home, pressed: true, .. } => v.home = true,
                        _ => {}
                    }
                }
            });
        }
        v
    }

    /// True when something happened.
    pub fn any(&self) -> bool {
        self.click.is_some()
            || self.double_click
            || self.drag_start.is_some()
            || self.dragging
            || self.wheel != 0.0
            || self.wheel_ctrl != 0.0
            || self.wheel_shift != 0.0
            || self.home
    }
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
    /// The mouse and the keys on the plot.
    pub input: ViewInput,
    /// Screen x of the low and high band edges (the waterfall lines up with them).
    pub x_range: (f32, f32),
    /// The waterfall range to use (auto or fixed).
    pub wf_range: (f32, f32),
    /// The plot area: from the low to the high band edge, full height.
    pub plot_rect: egui::Rect,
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
        let input = ViewInput::read(ui, &resp.response, x0, x1);
        let plot_rect = egui::Rect::from_x_y_ranges(x0..=x1, resp.response.rect.y_range());
        SpectrumOut { input, x_range: (x0, x1), wf_range, plot_rect }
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
    fn click_plan() {
        // inside 45 % of the band: only the channel moves
        assert_eq!(tune_plan(100.5e6, 100e6, 2.4e6, true), TunePlan::Offset(0.5e6));
        assert_eq!(tune_plan(98.93e6, 100e6, 2.4e6, true), TunePlan::Offset(98.93e6 - 100e6));
        // near the edge or past it: the radio goes there
        assert_eq!(tune_plan(101.1e6, 100e6, 2.4e6, true), TunePlan::Center(101.1e6));
        assert_eq!(tune_plan(145e6, 100e6, 2.4e6, true), TunePlan::Center(145e6));
        // a recording never retunes
        assert_eq!(tune_plan(145e6, 100e6, 2.4e6, false), TunePlan::Offset(45e6));
    }

    #[test]
    fn wheel_zoom_keeps_the_pointer_frequency() {
        let b = Band { center: 100e6, rate: 2e6 };
        // zoom 1 to 2 with the pointer at 3/4 of the width (100.5 MHz)
        let (z, f) = zoom_about(b, b, 1.0, 2.0, 0.75, 64.0);
        assert_eq!(z, 2.0);
        // the new view is 1 MHz wide, 100.5 MHz at 3/4: 99.75 .. 100.75 MHz
        assert!((f - 100.25e6).abs() < 1e-3);
        let (vis, _) = zoom_window(b, 2000, z, f);
        assert!((vis.lo() + 0.75 * vis.rate - 100.5e6).abs() < 1e3);
        // and back out: the whole band again
        let (z, _) = zoom_about(b, vis, z, 0.5, 0.75, 64.0);
        assert_eq!(z, 1.0);
        // the limits
        assert_eq!(zoom_about(b, b, 60.0, 2.0, 0.5, 64.0).0, 64.0);
        assert_eq!(zoom_about(b, b, 1.0, 0.1, 0.5, 64.0).0, 1.0);
    }

    #[test]
    fn pan_and_overflow() {
        let b = Band { center: 100e6, rate: 2e6 };
        let vis = Band { center: 100e6, rate: 0.5e6 };
        // inside the band: the view moves, nothing overflows
        assert_eq!(pan(b, vis, 0.2e6), (100.2e6, 0.0));
        // past the upper edge: the view stops at the edge, the rest overflows
        let (f, over) = pan(b, vis, 1.0e6);
        assert_eq!(f, 100.75e6);
        assert!((over - 0.25e6).abs() < 1e-3);
        let (f, over) = pan(b, vis, -1.0e6);
        assert_eq!(f, 99.25e6);
        assert!((over + 0.25e6).abs() < 1e-3);
        // the whole band in view: every pan overflows
        assert_eq!(pan(b, b, -3e3), (100e6, -3e3));
        assert_eq!(pan(b, vis, f64::NAN), (100e6, 0.0));
    }

    #[test]
    fn drag_past_the_band_keeps_the_channel() {
        // the channel stays at its frequency while the centre moves
        assert_eq!(drag_retune(100e6, 100.2e6, 0.1e6, 2e6), (100.1e6, 0.1e6));
        // but not nearer the edge of the new band than 45 %
        let (c, o) = drag_retune(100e6, 99.2e6, 0.5e6, 2e6);
        assert_eq!(c, 100.5e6);
        assert!((o + 0.9e6).abs() < 1e-3);
        assert_eq!(drag_retune(1e3, 0.0, -5e3, 2e6).0, 0.0);
    }

    #[test]
    fn level_zoom() {
        assert_eq!(zoom_levels((-100.0, -20.0), 2.0), (-80.0, -40.0));
        assert_eq!(zoom_levels((-100.0, -20.0), 0.5), (-140.0, 20.0));
        assert_eq!(zoom_levels((-100.0, -20.0), 100.0), (-65.0, -55.0));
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
