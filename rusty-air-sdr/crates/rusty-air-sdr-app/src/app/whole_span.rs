// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "Whole span" and "Follow calls" switches above the spectrum (the C++
//! `wideDecode` and `wideFollow`). The switches are settings; the "Wide
//! search" panel (`panels::wide`) reads them each frame and does the
//! work.

use super::RustyAirSdrApp;
use crate::panels::wide::mode_supports_whole_span;
use egui::Ui;

impl RustyAirSdrApp {
    /// The two switches, in the header of the spectrum.
    pub(super) fn whole_span_buttons(&mut self, ui: &mut Ui) {
        let ok = mode_supports_whole_span(self.s.mode);
        let off_text =
            "This mode has one wide channel. Whole span is for modes with narrow channels.";
        ui.add_enabled_ui(ok, |ui| {
            let text = if self.s.whole_span { "Whole span: on" } else { "Whole span" };
            if ui
                .toggle_value(&mut self.s.whole_span, text)
                .on_hover_text("Decode every signal in the span, not only the tuned one (the Wide search window shows the list)")
                .on_disabled_hover_text(off_text)
                .clicked()
                && !self.s.whole_span
            {
                // Follow calls needs the receivers of Whole span
                self.s.follow_calls = false;
            }
            if self.mode_reports_calls() {
                let text = if self.s.follow_calls { "Follow calls: on" } else { "Follow calls" };
                if ui
                    .toggle_value(&mut self.s.follow_calls, text)
                    .on_hover_text(
                        "Go to the carrier that has a voice call, and stay until the call stops. \
                         For trunked systems (DMR Capacity Plus) that put each call on another carrier. \
                         On a control channel that grants the calls (DMR Tier III) the receiver stays on it and \
                         each call is followed from its grant, with a retune for a call outside the capture \
                         (a radio, not a recording). Channel frequencies are learnt while listening.",
                    )
                    .on_disabled_hover_text(off_text)
                    .clicked()
                    && self.s.follow_calls
                {
                    self.s.whole_span = true;
                }
            }
        });
        // the search of the Wide search window runs in the background, whatever the mode is
        if self.search_on {
            let mut on = true;
            if ui
                .toggle_value(&mut on, "Identify all: on")
                .on_hover_text(
                    "Every carrier of the span is found, identified and decoded in the background, \
                     whatever the mode is (its decodes are in the list). Click to stop. \
                     The Wide search window shows the carriers.",
                )
                .clicked()
            {
                self.identify_all = Some(false);
            }
        }
    }

    /// The receivers of the mode say when they decode a voice call (`Receiver::voice_active`): DMR at this time.
    fn mode_reports_calls(&self) -> bool {
        self.s.mode.0 == "dmr"
    }
}
