// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The middle of the window: the state line, the spectrum, the divider, the
//! waterfall and the level sliders, and the mouse on them.
//!
//! The mouse on the spectrum and the waterfall:
//! * click or drag with the left button: the mode listens there (the offset);
//! * the wheel: the offset moves by the tuning step, a notch a step;
//! * Ctrl + wheel (or a pinch): zoom around the pointer;
//! * Shift + wheel, or a drag with the right or the middle button: pan;
//! * a drag of the frequency scale: the radio's centre frequency moves;
//! * a drag of the divider: more spectrum or more waterfall.

use super::RustyAirSdrApp;
use super::plot_mouse::read_wheel;
use crate::format::{format_rate, snap_offset};
use crate::settings::{MAX_ZOOM, SourceType};
use crate::widgets::spectrum::{Band, CENTER_COLOR, SpectrumOut, SpectrumParams, Trace, TunePlan, paint_center_arrow, tune_plan};
use crate::widgets::waterfall::DetailRow;
use super::no_signal::{no_signal_blank, shade_no_signal};
use crate::widgets::waterfall_scale::paint_scales;
use crate::widgets::view::{FreqView, bin_range, max_zoom_for};
use egui::{Align2, Color32, CursorIcon, Rect, Response, RichText, Sense, Stroke, Ui, pos2, vec2};
use rusty_air_sdr_core::Hz;
use rusty_air_sdr_engine::{Snapshot, Tap, TapCtx, TapEvent, TapMask};
use std::sync::Arc;

/// Share of the height that the spectrum takes when the user did not move the divider.
pub const DEFAULT_SPEC_FRAC: f32 = 0.42;
/// After a centre went to the radio, the screen shows that centre for this
/// long; then it shows the centre that the radio reports.
const RETUNE_TIME: std::time::Duration = std::time::Duration::from_millis(700);
/// Height of the divider between the spectrum and the waterfall.
const DIVIDER_H: f32 = 7.0;
/// Zoom of one wheel notch on the Zoom slider.
const ZOOM_PER_NOTCH: f32 = 1.25;
/// Touch pad movement (points) that makes one tuning step.
pub(super) const POINTS_PER_STEP: f32 = 40.0;
/// Level change of one wheel notch on the Max and Min sliders, dB.
const DB_PER_NOTCH: f32 = 2.0;

/// Wakes the window when the engine has a new spectrum frame, so the frame
/// is on the screen at once (the window does not poll for it).
pub(super) struct RepaintTap(pub egui::Context);

/// The wait of [`RepaintTap`]'s repaint. It is not zero because egui draws
/// two passes for each immediate request (`Context::request_repaint`) and
/// one for a request with a wait: with zero the window drew each spectrum
/// frame twice.
const REPAINT_WAIT: std::time::Duration = std::time::Duration::from_millis(1);

impl Tap for RepaintTap {
    fn name(&self) -> &str {
        "repaint"
    }
    fn wants(&self) -> TapMask {
        TapMask::SPECTRUM
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if matches!(ev, TapEvent::Spectrum { .. }) {
            self.0.request_repaint_after(REPAINT_WAIT);
        }
    }
}

/// Wheel notches on a slider under the pointer (the C++ app does the same).
fn slider_wheel(ui: &Ui, resp: &Response) -> f32 {
    if !resp.contains_pointer() {
        return 0.0;
    }
    let w = read_wheel(ui);
    w.lines + w.points / POINTS_PER_STEP
}

/// Resolution of the spectrum: (Hz per FFT bin, Hz per screen pixel).
pub fn resolution(rate: f64, fft: usize, shown: f64, px: f32) -> (f64, f64) {
    let rbw = if fft > 0 { rate / fft as f64 } else { 0.0 };
    let per_px = if px > 0.0 { shown / f64::from(px) } else { 0.0 };
    (rbw, per_px)
}

/// "281 Hz", "2.87 kHz", "1.8 MHz".
pub fn hz_text(hz: f64) -> String {
    if !hz.is_finite() {
        "--".to_owned()
    } else if hz >= 1e6 {
        format!("{:.3} MHz", hz / 1e6).replace(".000 ", " ")
    } else if hz >= 1e3 {
        format!("{:.2} kHz", hz / 1e3)
    } else {
        format!("{hz:.0} Hz")
    }
}

/// The frequency axis on the screen: the view and its pixels.
#[derive(Debug, Clone, Copy)]
pub(super) struct Axis {
    pub view: Band,
    pub x0: f32,
    pub x1: f32,
}

impl Axis {
    pub fn hz_per_px(&self) -> f64 {
        let w = f64::from(self.x1 - self.x0);
        if w > 0.0 { self.view.rate / w } else { 0.0 }
    }
    /// The frequency at screen x (inside the view).
    pub fn freq(&self, x: f32) -> Hz {
        self.view.lo() + f64::from(x.clamp(self.x0, self.x1) - self.x0) * self.hz_per_px()
    }
    pub fn x(&self, freq: Hz) -> f32 {
        let k = self.hz_per_px();
        if k > 0.0 { self.x0 + ((freq - self.view.lo()) / k) as f32 } else { self.x0 }
    }
}

/// Where the parts were drawn last frame (the mouse tests aim at them).
#[cfg(test)]
#[derive(Debug, Default, Clone, Copy)]
pub(super) struct Geom {
    pub view: Option<Band>,
    pub x: (f32, f32),
    pub spectrum: Option<Rect>,
    pub waterfall: Option<Rect>,
    pub divider: Option<Rect>,
    pub scale: Option<Rect>,
    pub max_slider: Option<Rect>,
}

impl RustyAirSdrApp {
    /// The view of the frequency axis (zoom of the settings, pan of this run).
    fn view(&self, band: Band, bins: usize) -> FreqView {
        FreqView { zoom: self.s.zoom, pan: self.view_pan }.clamped(band, max_zoom_for(bins, MAX_ZOOM))
    }

    pub(super) fn set_view(&mut self, v: FreqView) {
        self.s.zoom = v.zoom;
        self.view_pan = v.pan;
    }

    /// True when the source is a radio (its centre frequency can move).
    pub(super) fn can_retune(&self) -> bool {
        !matches!(self.s.source.kind, SourceType::File | SourceType::TestSignal)
    }

    /// Move the channel by `steps` tuning steps. At the edge of the band a
    /// radio moves its centre, so the wheel can tune on without an end.
    pub(super) fn tune_steps(&mut self, steps: i32) {
        if steps == 0 {
            return;
        }
        let step = self.s.step().max(1.0);
        let half = self.band().rate / 2.0;
        let want = snap_offset(self.s.offset + f64::from(steps) * step, step);
        let kept = want.clamp(-half, half);
        if want != kept && self.can_retune() {
            self.s.center = (self.s.center + want - kept).max(0.0).round();
        }
        self.s.offset = kept;
    }

    /// Tune to `target` (Hz, absolute), as the frequency readout of the C++
    /// app: inside the band only the channel moves, else the radio centre
    /// goes there. `snap`: round to the tuning step.
    pub(super) fn tune_to(&mut self, target: Hz, snap: bool) {
        if !target.is_finite() {
            return;
        }
        let band = self.band();
        let center = if self.can_retune() && self.s.center.is_finite() && self.s.center > 0.0 { self.s.center } else { band.center };
        let step = if snap { self.s.step() } else { 0.0 };
        match tune_plan(target, center, band.rate, self.can_retune()) {
            TunePlan::Offset(o) => {
                let half = band.rate / 2.0;
                self.s.offset = snap_offset(o, step).clamp(-half, half);
            }
            TunePlan::Center(c) => {
                self.s.center = snap_offset(c, step).max(1.0);
                self.s.offset = 0.0;
            }
        }
    }

    /// The centre that the screen shows: the centre the user asked for while
    /// the radio goes there, else the centre of the samples.
    fn display_center(&self, data: Band) -> Hz {
        let want = self.s.center;
        let going = self.sent.center != Some(want) || self.last_center_send.is_some_and(|t| t.elapsed() < RETUNE_TIME);
        if self.can_retune() && self.snap.running && going && want.is_finite() && want > 0.0 { want } else { data.center }
    }

    /// Keep the waterfall history at its frequencies when the radio's centre
    /// moves: shift it by whole columns.
    fn follow_waterfall(&mut self, band: Band) {
        let cols = self.waterfall.width();
        if let Some(old) = self.waterfall_center
            && cols > 1
            && band.rate > 0.0
        {
            let col_hz = band.rate / cols as f64;
            let k = ((band.center - old) / col_hz).round();
            if k != 0.0 && k.is_finite() {
                self.waterfall.shift(-(k.clamp(-1e9, 1e9) as isize));
                self.waterfall_center = Some(old + k * col_hz);
            }
        } else {
            self.waterfall_center = Some(band.center);
        }
    }

    /// The line above the spectrum: the state of the receiver.
    fn state_line(&self, ui: &mut Ui) {
        let snap = &self.snap;
        ui.horizontal(|ui| {
            ui.weak("State");
            let st = &snap.status;
            let text = if !st.text.is_empty() {
                st.text.clone()
            } else if snap.running {
                if st.locked { "locked".to_owned() } else { "looking for a signal".to_owned() }
            } else {
                "stopped".to_owned()
            };
            ui.label(text);
        });
    }

    /// The header of the spectrum: title, channel, centre, panorama and resolution.
    fn spectrum_header(&mut self, ui: &mut Ui, band: Band, vis: Band, bins: usize, plot_px: f32) {
        if self.mobile.on {
            return self.phone_spectrum_header(ui, band, vis);
        }
        ui.horizontal(|ui| {
            ui.label(RichText::new("SPECTRUM").strong());
            ui.monospace(format!("{:.4} MHz", (band.center + self.s.offset) / 1e6))
                .on_hover_text("Where the mode listens. Click the spectrum or turn the wheel on it to move it.");
            ui.label(RichText::new(format!("\u{25BC} {:.4} MHz", band.center / 1e6)).monospace().color(CENTER_COLOR))
                .on_hover_text("The radio's centre frequency (the arrow on the spectrum). Drag the frequency scale to move it.");
            ui.weak(if self.snap.running { "running" } else { "stopped" });
            ui.separator();
            ui.toggle_value(&mut self.s.show_labels, "Labels").on_hover_text("The channel label on the spectrum");
            self.plot_tool_buttons(ui);
            self.whole_span_buttons(ui);
            if ui
                .add_enabled(self.s.zoom > 1.0, egui::Button::new("Panorama"))
                .on_hover_text("Show the whole band (zoom 1)")
                .on_disabled_hover_text("The whole band is shown. Ctrl + wheel zooms.")
                .clicked()
            {
                self.s.zoom = 1.0;
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                // the trace of a zoomed view is from a larger FFT (`Snapshot::detail`)
                let fft = Trace::pick(&self.snap.spectrum, self.snap.detail.as_deref(), self.band(), vis).fft;
                let fft = if fft > 0 || self.s.prefs.fft_auto { fft } else { self.s.fft_size };
                let (rbw, per_px) = resolution(band.rate, fft, vis.rate, plot_px);
                // a narrow window has room for the bandwidth only
                let text = if ui.available_width() > 300.0 {
                    format!("RBW {}  {}/px  BW {}", hz_text(rbw), hz_text(per_px), hz_text(vis.rate))
                } else if ui.available_width() > 110.0 {
                    format!("BW {}", hz_text(vis.rate))
                } else {
                    String::new()
                };
                ui.weak(text).on_hover_text(format!(
                    "Resolution bandwidth: {} per FFT bin ({} bins of {}). The plot shows {} bins.",
                    hz_text(rbw),
                    fft,
                    format_rate(band.rate),
                    if band.rate > 0.0 { (vis.rate / band.rate * fft as f64).round() as usize } else { bins }
                ));
            });
        });
    }

    /// The vertical sliders beside the spectrum: zoom, max and min dB.
    fn level_sliders(&mut self, ui: &mut Ui, height: f32) {
        // the labels and the "auto" button are higher with the large controls of the phone layout
        let row = if self.mobile.on { 36.0 } else { 22.0 };
        let h = ((height - 4.0 * row) / 3.0).max(40.0);
        ui.spacing_mut().slider_width = h;
        ui.vertical_centered(|ui| {
            ui.weak("Zoom");
            // no spectrum yet (stopped): nothing to zoom into
            let max = max_zoom_for(self.snap.spectrum.len(), MAX_ZOOM);
            let rz = ui.add_enabled(max > 1.0, egui::Slider::new(&mut self.s.zoom, 1.0..=MAX_ZOOM).vertical().logarithmic(true).show_value(false));
            let rz = rz.on_disabled_hover_text("Start the receiver to zoom");
            let notches = slider_wheel(ui, &rz);
            if notches != 0.0 {
                self.s.zoom = (self.s.zoom * ZOOM_PER_NOTCH.powf(notches)).clamp(1.0, MAX_ZOOM);
            }
            rz.on_hover_text(format!("Zoom x{:.1}. Ctrl + wheel on the spectrum zooms around the pointer.", self.s.zoom));
            // with automatic levels the sliders start from the levels on the screen
            let shown = self.spectrum.shown_range().unwrap_or((self.s.spec_min_db, self.s.spec_max_db));
            let (mut lo, mut hi) = if self.s.auto_range { shown } else { (self.s.spec_min_db, self.s.spec_max_db) };
            ui.weak("Max");
            let r1 = ui
                .add(egui::Slider::new(&mut hi, -150.0..=20.0).vertical().show_value(false))
                .on_hover_text(format!("Top of the spectrum: {hi:.0} dB"));
            ui.weak("Min");
            let r2 = ui
                .add(egui::Slider::new(&mut lo, -200.0..=0.0).vertical().show_value(false))
                .on_hover_text(format!("Bottom of the spectrum: {lo:.0} dB"));
            #[cfg(test)]
            {
                self.geom.max_slider = Some(r1.rect);
            }
            let (w1, w2) = (slider_wheel(ui, &r1), slider_wheel(ui, &r2));
            hi = (hi + w1 * DB_PER_NOTCH).clamp(-150.0, 20.0);
            lo = (lo + w2 * DB_PER_NOTCH).clamp(-200.0, 0.0);
            if r1.changed() || r2.changed() || w1 != 0.0 || w2 != 0.0 {
                // a level slider turns the automatic levels off; the waterfall follows.
                // The slider that moves pushes the other one, so 5 dB always stay between them.
                if r1.changed() || w1 != 0.0 {
                    lo = lo.min(hi - 5.0);
                } else {
                    hi = hi.max(lo + 5.0);
                }
                self.s.auto_range = false;
                self.s.spec_max_db = hi;
                self.s.spec_min_db = lo;
                let pad = ((hi - lo) / 9.0).min(10.0);
                self.s.wf_max_db = hi - pad;
                self.s.wf_min_db = lo + pad;
            }
            if ui.selectable_label(self.s.auto_range, "auto").on_hover_text("The levels follow the noise floor").clicked() {
                self.s.auto_range = !self.s.auto_range;
            }
        });
    }

    pub(super) fn central(&mut self, ui: &mut Ui) {
        // `data` is the band of the samples; `band` is the band that the radio
        // is going to (the same, but for the time of a retune). The picture
        // is drawn at its true frequencies, so it moves with a drag at once.
        let data = self.band();
        let band = Band { center: self.display_center(data), rate: data.rate };
        let snap = Arc::clone(&self.snap);
        if !self.mobile.on {
            // the phone layout has the state in its top bar
            self.state_line(ui);
            ui.separator();
        }
        let n = snap.spectrum.len();
        let max_zoom = max_zoom_for(n, MAX_ZOOM);
        if n > 0 && let Some(z) = self.zoom_option.take() {
            self.s.zoom = z;
        }
        // a new channel that is not on the screen: bring the view to it
        let mut view = self.view(band, n);
        if self.followed_offset != Some(self.s.offset) {
            self.followed_offset = Some(self.s.offset);
            view = view.following(band, band.center + self.s.offset, max_zoom);
        }
        self.set_view(view);
        let vis = view.visible(band);
        // the engine makes a finer spectrum of the part on the screen
        self.spectrum_view = (data.rate > 0.0).then(|| ((vis.lo() - data.lo()) / data.rate, (vis.hi() - data.lo()) / data.rate));

        let slider_w = 48.0;
        let plot_w = (ui.available_width() - slider_w - 8.0).max(100.0);
        self.spectrum_header(ui, band, vis, bin_range(band, n, vis).len(), plot_w);
        let full_h = ui.available_height();
        let frac = self.s.spec_frac.clamp(0.15, 0.85);
        let spec_h = ((full_h - DIVIDER_H) * frac).max(80.0);
        ui.horizontal_top(|ui| {
            ui.allocate_ui_with_layout(vec2(plot_w, full_h), egui::Layout::top_down(egui::Align::Min), |ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                let out = self.spectrum.ui(
                    ui,
                    &SpectrumParams {
                        spectrum: &snap.spectrum,
                        seq: snap.spectrum_seq,
                        detail: snap.detail.as_deref(),
                        band: data,
                        tuned: band.center,
                        view: vis,
                        mode: self.s.mode,
                        channel_band: self.channel_band(),
                        offset: self.s.offset,
                        peak_hold: self.s.peak_hold,
                        auto_range: self.s.auto_range,
                        spec_range: (self.s.spec_min_db, self.s.spec_max_db),
                        wf_range: (self.s.wf_min_db, self.s.wf_max_db),
                        height: spec_h,
                        labels: self.s.show_labels,
                        grid: !self.s.prefs.hide_grid,
                        floor_line: self.s.prefs.floor_line,
                    },
                );
                let axis = Axis { view: vis, x0: out.x_range.0, x1: out.x_range.1 };
                #[cfg(test)]
                {
                    self.geom.view = Some(vis);
                    self.geom.x = out.x_range;
                    self.geom.spectrum = Some(out.response.rect);
                }
                shade_no_signal(ui.painter(), out.response.rect, axis, data, snap.dc_shift, true);
                self.scale_drag(ui, &out, axis);
                self.plot_mouse(ui, &out.response, band, axis, max_zoom);
                self.divider(ui, plot_w, full_h);
                self.waterfall_area(ui, &snap, data, band, axis, max_zoom, &out);
            });
            ui.allocate_ui_with_layout(vec2(slider_w, full_h), egui::Layout::top_down(egui::Align::Center), |ui| {
                self.level_sliders(ui, full_h)
            });
        });
    }

    /// The divider between the spectrum and the waterfall.
    fn divider(&mut self, ui: &mut Ui, width: f32, full_h: f32) {
        let (rect, resp) = ui.allocate_exact_size(vec2(width, DIVIDER_H), Sense::click_and_drag());
        #[cfg(test)]
        {
            self.geom.divider = Some(rect);
        }
        if resp.dragged() && full_h > 1.0 {
            self.s.spec_frac = (self.s.spec_frac + resp.drag_delta().y / full_h).clamp(0.15, 0.85);
        }
        if resp.double_clicked() {
            self.s.spec_frac = DEFAULT_SPEC_FRAC;
        }
        let active = resp.hovered() || resp.dragged();
        if active {
            ui.ctx().set_cursor_icon(CursorIcon::ResizeVertical);
        }
        let v = ui.visuals();
        let color = if active { v.widgets.hovered.fg_stroke.color } else { v.widgets.noninteractive.bg_stroke.color };
        let c = rect.center();
        ui.painter().line_segment([pos2(c.x - 24.0, c.y), pos2(c.x + 24.0, c.y)], Stroke::new(if active { 3.0 } else { 2.0 }, color));
        resp.on_hover_text("Drag to give the spectrum or the waterfall more room. Double-click for the default.");
    }

    /// The waterfall, lined up with the plot's frequency axis.
    #[allow(clippy::too_many_arguments)]
    fn waterfall_area(&mut self, ui: &mut Ui, snap: &Snapshot, data: Band, band: Band, axis: Axis, max_zoom: f32, out: &SpectrumOut) {
        let avail = ui.available_rect_before_wrap();
        let rect = Rect::from_min_max(pos2(axis.x0.max(avail.left()), avail.top()), pos2(axis.x1.min(avail.right()), avail.bottom()));
        ui.allocate_rect(avail, Sense::hover());
        self.follow_waterfall(data);
        // the edge without signal (tune beside) goes into the history as no
        // data: a row keeps it when the radio later goes to the other side
        let spectrum = no_signal_blank(&snap.spectrum, (0.0, 1.0), data.rate, snap.dc_shift);
        let detail_db = snap.detail.as_deref().map(|d| no_signal_blank(&d.spectrum, d.span, data.rate, snap.dc_shift));
        let detail = snap.detail.as_deref().zip(detail_db.as_deref()).map(|(d, db)| DetailRow { db, span: d.span, fft: d.fft_size, fresh: d.seq == snap.spectrum_seq });
        self.waterfall.feed(&spectrum, snap.spectrum_seq, detail);
        let part = |f: Hz| if data.rate > 0.0 { (f - data.lo()) / data.rate } else { 0.0 };
        let view = (part(axis.view.lo()), part(axis.view.hi()));
        self.waterfall.paint(ui, rect, view, self.s.colormap, out.wf_range.0, out.wf_range.1);

        let resp = ui.interact(rect, ui.make_persistent_id("waterfall"), Sense::click_and_drag());
        #[cfg(test)]
        {
            self.geom.waterfall = Some(rect);
        }
        self.plot_mouse(ui, &resp, band, axis, max_zoom);

        // the channel and the radio's centre on the waterfall
        let painter = ui.painter_at(rect);
        let (lo, hi) = self.channel_band();
        let channel = band.center + self.s.offset;
        let marker = Color32::from_rgba_unmultiplied(255, 255, 255, 90);
        for f in [channel + lo, channel + hi] {
            let x = axis.x(f);
            painter.line_segment([pos2(x, rect.top()), pos2(x, rect.bottom())], Stroke::new(1.0, marker));
        }
        paint_center_arrow(&painter, rect, axis.x(band.center));
        paint_scales(&painter, rect, self.s.colormap, out.wf_range, super::SPECTRUM_FPS, ui.ctx().pixels_per_point());
        if !snap.running {
            let msg = match (self.engine.is_ok(), self.engine.error()) {
                (false, Some(_)) => "No engine. Press Start to try again.",
                _ => "Stopped. Press Start.",
            };
            painter.text(rect.center(), Align2::CENTER_CENTER, msg, egui::FontId::proportional(16.0), Color32::from_gray(170));
        }
    }
}

#[cfg(test)]
#[derive(Clone, Copy)]
pub(super) struct TestAxis(Axis);

#[cfg(test)]
pub(super) fn test_axis(view: Band, x: (f32, f32)) -> TestAxis {
    TestAxis(Axis { view, x0: x.0, x1: x.1 })
}

#[cfg(test)]
impl RustyAirSdrApp {
    pub(super) fn identify_region_for_test(&self, axis: TestAxis, freq: Hz) -> (Hz, Hz) {
        self.identify_region(self.band(), axis.0, freq)
    }
}

