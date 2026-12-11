// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The counts of the status bar (decodes, dropped) and the status of the
//! whole-span bank. The C++ status bar counts every decode and shows the
//! lock of the carrier that decodes; the snapshot does the same.

use super::*;
use crate::SPAN_STATUS_AGE;

impl Worker {
    /// A new start, source or mode: the decode and drop counts start at 0.
    pub(super) fn reset_counts(&mut self) {
        self.decodes = 0;
        self.injected = 0;
        self.shared.dropped.store(0, Ordering::Relaxed);
        *self.shared.span.lock().unwrap_or_else(|e| e.into_inner()) = None;
    }

    /// A new spectrum frame goes to the channel meter (`Snapshot::margin`).
    pub(super) fn meter_frame(&mut self) {
        match self.mode_info() {
            Some(i) => {
                let tuned = self.tuned_center();
                self.meter.frame(&self.spec_out, SPECTRUM_AVERAGING, self.rate, self.offset + i.band_center, i.bandwidth, tuned);
            }
            None => self.meter.reset(),
        }
    }

    /// The decode counts, the margin and the span status into the snapshot
    /// (see `Snapshot::status`).
    pub(super) fn decode_snapshot(&self, snap: &mut Snapshot) {
        if self.running {
            let th = rusty_air_sdr_modes::margin::threshold(self.mode);
            snap.margin = crate::margin::margin(th, self.meter.snr_db(), &snap.receiver_status);
        }
        snap.decodes = self.decodes;
        snap.injected_decodes = self.injected;
        snap.status.decodes = snap.status.decodes.max(self.decodes);
        let span = self
            .shared
            .span
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone();
        snap.span = span
            .filter(|(t, _)| t.elapsed() <= SPAN_STATUS_AGE && self.running)
            .map(|(_, s)| s);
        if let Some(sp) = &snap.span
            && sp.status.locked
            && !snap.status.locked
        {
            let st = &mut snap.status;
            st.locked = true;
            st.snr_db = sp.status.snr_db;
            st.text = format!(
                "whole span, {:.4} MHz: {}",
                sp.freq_hz / 1e6,
                sp.status.text
            );
        }
    }
}
