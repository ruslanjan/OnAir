// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The recorder does the IQ requests of other panels
//! (`Requests::record_iq`, see `panels::iq_request`).

use super::*;

impl RecorderPanel {
    /// Start or stop the IQ recording when a panel asked for it.
    pub(super) fn take_record_iq(&mut self, cx: &PanelCtx<'_>) {
        match crate::panels::iq_request::take() {
            Some(true) if !self.iq.active() => self.start_iq(cx),
            Some(false) if self.iq.active() => self.iq.stop(),
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_core::{ModeId, Station};

    #[test]
    fn a_request_of_a_panel_starts_and_stops_the_iq_recording() {
        let dir = std::env::temp_dir().join(format!("iq-request-test-{}", std::process::id()));
        let mut p = RecorderPanel::default();
        p.s.dir = dir.to_string_lossy().into_owned();
        p.s.sigmf = false;
        let snap = rusty_air_sdr_engine::Snapshot { sample_rate: 2.4e6, ..Default::default() };
        let st = Station::default();
        let mut req = crate::panels::Requests::default();
        let cx = PanelCtx {
            snapshot: &snap,
            new_decodes: &[],
            new_text: &[],
            mode: ModeId("nfm"),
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
        crate::panels::iq_request::post(Some(true));
        p.take_record_iq(&cx);
        assert!(p.iq.active(), "{}", p.error);
        p.take_record_iq(&cx);
        assert!(p.iq.active());
        crate::panels::iq_request::post(Some(false));
        p.take_record_iq(&cx);
        assert!(!p.iq.active());
        let _ = std::fs::remove_dir_all(dir);
    }
}
