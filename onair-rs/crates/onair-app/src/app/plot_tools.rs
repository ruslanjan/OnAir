// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Identify tool and the Spectrum button of the plot, as in the C++
//! app. Identify: while it is on, a click on a signal asks the Signal
//! identifier what it is (the click does not tune). Spectrum: the settings
//! of the picture.

use super::OnAirApp;
use super::central::Axis;
use crate::colormap::ColorMap;
use crate::settings::FFT_SIZES;
use crate::widgets::spectrum::Band;
use egui::Ui;

impl OnAirApp {
    /// The Identify switch and the Spectrum button, in the header of the
    /// spectrum.
    pub(super) fn plot_tool_buttons(&mut self, ui: &mut Ui) {
        let text = if self.identify_tool {
            "Identify: on"
        } else {
            "Identify"
        };
        ui.toggle_value(&mut self.identify_tool, text)
            .on_hover_text("What is this? Turn it on, then click a signal: OnAir says what it is and how sure it is. Esc leaves the tool. The right-click menu does it without the tool.");
        if self.identify_tool && ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.identify_tool = false;
        }
        let button = ui
            .button("Spectrum")
            .on_hover_text("The settings of the spectrum and the waterfall");
        egui::Popup::from_toggle_button_response(&button).close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside).show(|ui| {
            ui.set_min_width(190.0);
            ui.checkbox(&mut self.s.peak_hold, "Peak hold").on_hover_text("Keep the highest level of each frequency as a second line");
            if ui.add_enabled(self.s.peak_hold, egui::Button::new("Reset peak hold")).clicked() {
                self.spectrum.reset_peak();
            }
            ui.checkbox(&mut self.s.auto_range, "Automatic levels").on_hover_text("The levels follow the noise floor (also the auto button under the Min slider)");
            ui.checkbox(&mut self.s.show_labels, "Labels");
            ui.separator();
            // Lists in the pop-up, not combo boxes: egui keeps one pop-up
            // open, so a combo box here closed this pop-up.
            ui.set_max_width(260.0);
            ui.label("FFT size").on_hover_text("More bins: a finer picture and more processor time");
            ui.horizontal_wrapped(|ui| {
                let p = &mut self.s.prefs;
                if ui.selectable_label(p.fft_auto, "Automatic").on_hover_text("The engine selects the size from the sample rate").clicked() {
                    p.fft_auto = true;
                }
                for n in FFT_SIZES {
                    if ui.selectable_label(!p.fft_auto && self.s.fft_size == n, n.to_string()).clicked() {
                        (self.s.fft_size, p.fft_auto) = (n, false);
                    }
                }
            });
            ui.label("Colours");
            ui.horizontal_wrapped(|ui| {
                for m in ColorMap::ALL {
                    ui.selectable_value(&mut self.s.colormap, m, m.name());
                }
            });
        });
    }

    /// A click on the plot while the Identify tool is on: identify the
    /// signal there. True when the tool took the click.
    pub(super) fn identify_click(&mut self, band: Band, axis: Axis, x: f32) -> bool {
        if !self.identify_tool {
            return false;
        }
        self.identify = Some(self.identify_region(band, axis, axis.freq(x)));
        self.open_panel(super::plot_mouse::IDENTIFY_PANEL);
        true
    }
}
