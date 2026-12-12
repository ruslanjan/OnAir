// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Rec IQ" on the Catch card of the Hunt tab: the recorder records the IQ
//! samples while the hunt stays on this signal. The hunt asks through
//! `Requests::record_iq`; the recording stops when the hit closes or when
//! the user presses the button again.

use super::*;

impl ScannerPanel {
    /// The "Rec IQ" button of the Catch card.
    pub(super) fn rec_button(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let on = self.run.rec_iq;
        let tip = "Record the IQ samples of the radio while the hunt stays on this signal (the Recorder's format and folder). It stops when the hit closes.";
        if ui.selectable_label(on, "Rec IQ").on_hover_text(tip).clicked() {
            self.run.rec_iq = !on;
            cx.requests.record_iq = Some(!on);
        }
    }

    /// The hit closed: stop the recording that the hunt started.
    pub(super) fn rec_hit_closed(&mut self, cx: &mut PanelCtx<'_>) {
        if std::mem::take(&mut self.run.rec_iq) {
            cx.requests.record_iq = Some(false);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::panels::scan::shared::Sh;

    #[test]
    fn the_hunt_stops_its_recording_when_the_hit_closes() {
        let mut p = ScannerPanel::new(Sh::default());
        let snap = rusty_air_sdr_engine::Snapshot::default();
        let mut req = crate::panels::Requests::default();
        let st = rusty_air_sdr_core::Station::default();
        let mut cx = PanelCtx {
            snapshot: &snap,
            new_decodes: &[],
            new_text: &[],
            mode: rusty_air_sdr_core::ModeId("nfm"),
            center: 446e6,
            offset: 0.0,
            station: &st,
            identify: None,
            identify_all: false,
            whole_span: false,
            follow_calls: false,
            muted: false,
            source: None,
            new_memories: &[],
            requests: &mut req,
        };
        p.rec_hit_closed(&mut cx);
        assert_eq!(cx.requests.record_iq, None);
        p.run.rec_iq = true;
        p.rec_hit_closed(&mut cx);
        assert_eq!(cx.requests.record_iq, Some(false));
        assert!(!p.run.rec_iq);
    }
}
