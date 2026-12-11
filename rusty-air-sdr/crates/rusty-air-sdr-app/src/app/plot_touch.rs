// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Fingers on the spectrum and the waterfall (a touch screen):
//! * a tap: the mode listens there (the same as a click);
//! * a drag with one finger: the view moves; at the edge of the band a
//!   radio moves its centre frequency, so a drag goes through the bands;
//! * two fingers: a pinch zooms around the point between the fingers, and
//!   a move of the two fingers moves the view;
//! * a double tap: the whole band;
//! * a long press: the menu (egui makes it a right-click).
//!
//! A mouse does not come here: `plot_mouse` keeps its own rules.

use super::RustyAirSdrApp;
use super::central::Axis;
use crate::widgets::spectrum::Band;
use crate::widgets::view::FreqView;
use egui::{PointerButton, Response, Ui};

/// A double tap counts as a touch this long after the last finger went up, seconds.
const TOUCH_MEMORY: f64 = 0.6;

/// The view after a drag of `dx_hz` (the picture moves with the finger),
/// and the part of the drag that the view could not make (Hz): the centre
/// of a radio moves by that part.
pub(super) fn drag_view(view: FreqView, band: Band, dx_hz: f64, max_zoom: f32) -> (FreqView, f64) {
    let moved = view.panned(band, dx_hz, max_zoom);
    let done = moved.pan - view.clamped(band, max_zoom).pan;
    (moved, dx_hz - done)
}

impl RustyAirSdrApp {
    /// The fingers on a plot. True when a touch gesture used the input of
    /// this frame: the mouse rules of `plot_mouse` must not run then.
    pub(super) fn plot_touch(&mut self, ui: &Ui, resp: &Response, band: Band, axis: Axis, max_zoom: f32) -> bool {
        let (now, touching, multi) = ui.input(|i| (i.time, i.any_touches(), i.multi_touch()));
        if touching {
            self.mobile.last_touch = now;
        }
        let k = axis.hz_per_px();
        if k <= 0.0 {
            return touching;
        }
        let view = FreqView { zoom: self.s.zoom, pan: self.view_pan };
        if let Some(mt) = multi {
            // two fingers: only the plot under the middle of them takes the gesture
            if resp.rect.contains(mt.center_pos) {
                let mut v = view;
                if mt.zoom_delta != 1.0 && mt.zoom_delta.is_finite() {
                    v = v.zoom_at(band, mt.zoom_delta, axis.freq(mt.center_pos.x), max_zoom);
                }
                v = v.panned(band, -f64::from(mt.translation_delta.x) * k, max_zoom);
                self.set_view(v);
            }
            return true;
        }
        if touching && resp.dragged_by(PointerButton::Primary) && !self.identify_tool {
            let (v, rest) = drag_view(view, band, -f64::from(resp.drag_delta().x) * k, max_zoom);
            self.set_view(v);
            if rest != 0.0 && self.can_retune() {
                self.s.center = (self.s.center + rest).max(0.0).round();
            }
            return true;
        }
        let touch_now = touching || now - self.mobile.last_touch < TOUCH_MEMORY;
        if touch_now && !self.s.prefs.double_click_tunes && resp.double_clicked_by(PointerButton::Primary) {
            self.s.zoom = 1.0;
            return true;
        }
        // a tap goes on to the click rule of `plot_mouse`
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_drag_moves_the_view_then_the_radio() {
        let band = Band { center: 100e6, rate: 2.0e6 };
        // zoom 4: the view is 500 kHz wide and can move 750 kHz to each side
        let v = FreqView { zoom: 4.0, pan: 0.0 };
        let (moved, rest) = drag_view(v, band, 100e3, 64.0);
        assert!((moved.pan - 100e3).abs() < 1.0 && rest.abs() < 1.0);
        // a long drag: the view stops at the edge, the rest is for the radio
        let (moved, rest) = drag_view(v, band, 1.0e6, 64.0);
        assert!((moved.pan - 750e3).abs() < 1.0, "{}", moved.pan);
        assert!((rest - 250e3).abs() < 1.0, "{rest}");
        // the whole band on the screen: all of the drag is for the radio
        let (moved, rest) = drag_view(FreqView { zoom: 1.0, pan: 0.0 }, band, -300e3, 64.0);
        assert!(moved.pan.abs() < 1.0 && (rest + 300e3).abs() < 1.0);
    }
}
