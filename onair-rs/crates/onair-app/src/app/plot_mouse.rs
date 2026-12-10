// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The mouse on the spectrum and the waterfall (see `central` for the list
//! of what it does): tune, zoom, pan, the frequency scale and the menu.

use super::OnAirApp;
use super::central::{Axis, POINTS_PER_STEP};
use crate::format::format_freq;
use crate::widgets::region::signal_bins;
use crate::widgets::spectrum::{Band, SpectrumOut, floor_and_peak};
use crate::widgets::view::{FreqView, wheel_steps};
use egui::{CursorIcon, PointerButton, Rect, Response, Sense, Ui, pos2};
use onair_core::Hz;

/// The id of the panel that identifies signals (`panels::wide`).
pub(super) const IDENTIFY_PANEL: &str = "wide_identify";
/// The id of the panel that identifies and decodes all the signals of the span (`panels::wide`).
const SEARCH_PANEL: &str = "wide_search";
/// Ctrl + wheel zooms this much faster than egui's own zoom.
const ZOOM_GAIN: f32 = 2.0;
/// Share of the view that Shift + wheel moves per notch.
const PAN_PER_NOTCH: f64 = 0.1;

/// What the wheel asks for this frame.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct Wheel {
    /// Notches of a wheel with steps (positive = up or right).
    pub lines: f32,
    /// Movement of a touch pad, in points.
    pub points: f32,
    /// Zoom factor of Ctrl + wheel or a pinch (1 = none).
    pub zoom: f32,
    pub shift: bool,
}

pub(super) fn read_wheel(ui: &Ui) -> Wheel {
    ui.input(|i| {
        let mut w = Wheel {
            zoom: i.zoom_delta(),
            shift: i.modifiers.shift,
            ..Wheel::default()
        };
        let ctrl = i.modifiers.command || i.modifiers.ctrl;
        for e in &i.events {
            if let egui::Event::MouseWheel { unit, delta, .. } = e {
                // Shift turns the wheel sideways on some systems
                let d = if delta.y != 0.0 { delta.y } else { delta.x };
                match unit {
                    egui::MouseWheelUnit::Point => w.points += d,
                    egui::MouseWheelUnit::Line => w.lines += d,
                    egui::MouseWheelUnit::Page => w.lines += d * 10.0,
                }
            }
        }
        if ctrl {
            // egui turns Ctrl + wheel into a smooth zoom; it is slow for a spectrum
            w.zoom = w.zoom.powf(ZOOM_GAIN);
            w.lines = 0.0;
            w.points = 0.0;
        }
        w
    })
}

impl OnAirApp {
    /// The frequency scale under the plot: a drag moves the radio's centre.
    pub(super) fn scale_drag(&mut self, ui: &mut Ui, out: &SpectrumOut, axis: Axis) {
        let plot = out.response.rect;
        let bottom = ui.cursor().top();
        if bottom - plot.bottom() < 4.0 {
            return;
        }
        let rect = Rect::from_min_max(pos2(axis.x0, plot.bottom()), pos2(axis.x1, bottom));
        let resp = ui.interact(rect, ui.make_persistent_id("spectrum-scale"), Sense::drag());
        #[cfg(test)]
        {
            self.geom.scale = Some(rect);
        }
        if !self.can_retune() {
            resp.on_hover_text(
                "The frequency scale. A radio's centre frequency moves when you drag it.",
            );
            return;
        }
        if resp.dragged() {
            let d = -f64::from(resp.drag_delta().x) * axis.hz_per_px();
            self.s.center = (self.s.center + d).max(0.0).round();
        }
        if resp.hovered() || resp.dragged() {
            ui.ctx().set_cursor_icon(CursorIcon::ResizeHorizontal);
        }
        resp.on_hover_text(format!(
            "Drag to move the radio's centre frequency ({})",
            format_freq(self.s.center)
        ));
    }

    /// The mouse on the spectrum or the waterfall: tune, zoom and pan.
    pub(super) fn plot_mouse(
        &mut self,
        ui: &Ui,
        resp: &Response,
        band: Band,
        axis: Axis,
        max_zoom: f32,
    ) {
        let k = axis.hz_per_px();
        if k <= 0.0 {
            return;
        }
        if self.identify_tool {
            // the Identify tool takes the click: it does not tune
            if resp.clicked_by(PointerButton::Primary)
                && let Some(p) = resp.interact_pointer_pos()
            {
                self.identify_click(self.band(), axis, p.x);
            }
            if resp.hovered() {
                ui.ctx().set_cursor_icon(CursorIcon::Help);
            }
        } else if (if self.s.prefs.double_click_tunes {
            resp.double_clicked_by(PointerButton::Primary)
        } else {
            resp.clicked_by(PointerButton::Primary)
        } || resp.dragged_by(PointerButton::Primary))
            && let Some(p) = resp.interact_pointer_pos()
        {
            self.set_offset(axis.freq(p.x) - band.center);
            // the channel stays under the pointer: the view must not jump
            self.followed_offset = Some(self.s.offset);
        }
        if resp.secondary_clicked()
            && let Some(p) = resp.interact_pointer_pos()
        {
            self.menu_freq = Some(axis.freq(p.x));
        }
        resp.context_menu(|ui| self.plot_menu(ui, band, axis));
        let mut view = FreqView {
            zoom: self.s.zoom,
            pan: self.view_pan,
        };
        if resp.dragged_by(PointerButton::Secondary) || resp.dragged_by(PointerButton::Middle) {
            view = view.panned(band, -f64::from(resp.drag_delta().x) * k, max_zoom);
            ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
        }
        if resp.contains_pointer() {
            let w = read_wheel(ui);
            let at = ui
                .input(|i| i.pointer.hover_pos())
                .map_or(axis.view.center, |p| axis.freq(p.x));
            if w.zoom != 1.0 {
                view = view.zoom_at(band, w.zoom, at, max_zoom);
            } else if w.shift {
                let steps = wheel_steps(&mut self.wheel_acc, w.lines, w.points, POINTS_PER_STEP);
                view = view.panned(
                    band,
                    -f64::from(steps) * PAN_PER_NOTCH * axis.view.rate,
                    max_zoom,
                );
            } else {
                let steps = wheel_steps(&mut self.wheel_acc, w.lines, w.points, POINTS_PER_STEP);
                if self.s.prefs.wheel_zooms {
                    // Settings > Spectrum and waterfall: the wheel zooms
                    view = view.zoom_at(band, 1.25f32.powi(steps), at, max_zoom);
                } else {
                    self.tune_steps(steps);
                }
            }
        }
        self.set_view(view);
    }

    /// The right-click menu of the spectrum and the waterfall.
    pub(super) fn plot_menu(&mut self, ui: &mut Ui, band: Band, axis: Axis) {
        let Some(freq) = self.menu_freq else {
            ui.close();
            return;
        };
        ui.weak(format_freq(freq));
        if ui
            .button("Identify signal")
            .on_hover_text(
                "Find out what the signal at this frequency is (the Signal identifier window)",
            )
            .clicked()
        {
            self.identify = Some(self.identify_region(self.band(), axis, freq));
            self.open_panel(IDENTIFY_PANEL);
            ui.close();
        }
        if ui
            .button("Identify all signals")
            .on_hover_text("Find the carriers of the span, identify each one and decode it (the Wide search window)")
            .clicked()
        {
            self.identify_all = true;
            self.open_panel(SEARCH_PANEL);
            ui.close();
        }
        if ui.button("Listen here").clicked() {
            self.set_offset(freq - band.center);
            ui.close();
        }
        if ui
            .add_enabled(
                self.can_retune(),
                egui::Button::new("Centre the radio here"),
            )
            .clicked()
        {
            // the channel stays on the same frequency when it is still in the band
            let keep = band.center + self.s.offset - freq;
            self.s.center = freq.max(0.0).round();
            self.s.offset = if keep.abs() <= band.rate / 2.0 {
                keep
            } else {
                0.0
            };
            ui.close();
        }
        if ui
            .add_enabled(self.s.zoom > 1.0, egui::Button::new("Show the whole band"))
            .clicked()
        {
            self.s.zoom = 1.0;
            ui.close();
        }
    }

    /// The region to identify for a right-click at `freq` (Hz from the
    /// centre): the signal there, or a small part of the view around it.
    pub(super) fn identify_region(&self, band: Band, axis: Axis, freq: Hz) -> (Hz, Hz) {
        let spec = &self.snap.spectrum;
        let n = spec.len();
        let bin = if n > 0 { band.rate / n as f64 } else { 0.0 };
        let at = freq - band.center;
        let found = (bin > 0.0)
            .then(|| {
                let i = (((freq - band.lo()) / bin).floor().max(0.0) as usize).min(n - 1);
                // the pointer may be 6 pixels beside the signal
                let reach = (6.0 * axis.hz_per_px() / bin).ceil() as usize;
                let floor = floor_and_peak(spec)?.0;
                signal_bins(spec, i, floor, reach)
            })
            .flatten();
        match found {
            Some(r) => {
                // some room on each side for the skirts of the signal
                let pad = (r.len() as f64 * 0.15 + 2.0) * bin;
                let lo = r.start as f64 * bin - band.rate / 2.0 - pad;
                let hi = r.end as f64 * bin - band.rate / 2.0 + pad;
                (lo.max(-band.rate / 2.0), hi.min(band.rate / 2.0))
            }
            None => {
                let half = (axis.view.rate * 0.02).max(bin * 8.0);
                (at - half, at + half)
            }
        }
    }
}
