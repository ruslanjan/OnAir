// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! How well DMR decodes: the counts behind the Receiver tab of the app.

use super::*;
use onair_core::TableOut;
use onair_core::quality::{quality_table, verdict};

impl DmrReceiver {
    pub(super) fn quality_table(&self) -> TableOut {
        let st = self.status();
        let bursts = self.bursts_ok + self.bursts_bad;
        let bad = self.bursts_bad as f64 / bursts.max(1) as f64;
        let mut rows = vec![(
            "state",
            if st.locked {
                format!(
                    "colour code {}, {} calls heard",
                    self.cc.map_or("?".into(), |c| c.to_string()),
                    self.calls_ended
                )
            } else if bursts == 0 {
                "searching: no DMR sync on this channel".into()
            } else {
                "searching: the signal was lost".into()
            },
        )];
        if bursts > 0 {
            rows.push((
                "signal",
                format!(
                    "4FSK, symbol SNR {}, offset {:+.0} Hz",
                    self.snr_db.map_or("?".into(), |v| format!("{v:.1} dB")),
                    self.front.offset()
                ),
            ));
            rows.push((
                "bursts",
                format!(
                    "{} good, {} failed ({:.1} %)",
                    self.bursts_ok,
                    self.bursts_bad,
                    100.0 * bad
                ),
            ));
            rows.push((
                "error correction",
                format!("{} bursts repaired", self.fec_fixed),
            ));
        }
        rows.push(("level", format!("{:.1} dBFS", self.level_db)));
        rows.push((
            "voice codec",
            if onair_core::codec::available(self.voice[0].id()) {
                "AMBE+2 plug-in ready".into()
            } else {
                "AMBE+2 plug-in not installed: no sound".into()
            },
        ));
        for (i, s) in self.slots.iter().enumerate() {
            if let Some(c) = &s.call {
                let what = if c.ids {
                    Self::call_text(c)
                } else {
                    "voice (IDs not received yet)".into()
                };
                let enc = if c.svc & 0x40 != 0 {
                    ": encrypted, not decoded"
                } else {
                    ""
                };
                rows.push((
                    if i == 0 { "slot 1" } else { "slot 2" },
                    format!("{what}{enc}"),
                ));
            }
        }
        quality_table(verdict(st.locked, bad), rows)
    }
}
