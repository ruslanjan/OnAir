// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! How well P25 decodes: the counts behind the Receiver tab ("Why: decoding well" in the C++ app).

use super::*;
use onair_core::quality::{quality_table, verdict};

/// Counts since the receiver started (or since the last retune).
#[derive(Clone, Default)]
pub(super) struct Stats {
    /// Data units by kind: HDU, LDU1, LDU2, TDU, TDULC, PDU, TSBK.
    pub units: [u64; 7],
    pub tsbk_ok: u64,
    pub tsbk_bad: u64,
    pub nid_ok: u64,
    pub nid_bad: u64,
    /// Bit errors that the NID code found in the accepted NIDs (64 bits each).
    pub nid_errs: u64,
    /// Calls that ended.
    pub calls: u64,
    /// The outer deviation (the +3 level) and the carrier offset from the last sync, Hz.
    pub dev_hz: f32,
    pub offset_hz: f32,
}

const UNIT_NAMES: [(&str, i32); 6] = [
    ("HDU", HDU),
    ("LDU1", LDU1),
    ("LDU2", LDU2),
    ("TDU", TDU),
    ("TDULC", TDULC),
    ("PDU", PDU),
];

impl Stats {
    pub fn nid(&mut self, duid: i32, errs: i32) {
        self.nid_ok += 1;
        self.nid_errs += errs.max(0) as u64;
        let i = [HDU, LDU1, LDU2, TDU, TDULC, PDU, TSBK]
            .iter()
            .position(|&d| d == duid);
        if let Some(i) = i {
            self.units[i] += 1;
        }
    }

    /// The levels of a frame sync: `cal` in Hz per level, `nco_hz` the offset already taken out.
    pub fn signal(&mut self, cal: &Cal, nco_hz: f64) {
        let (dev, off) = (3.0 * cal.a.abs(), cal.b + nco_hz as f32);
        if dev.is_finite() && off.is_finite() {
            let k = if self.dev_hz == 0.0 { 1.0 } else { 0.1 };
            self.dev_hz += k * (dev - self.dev_hz);
            self.offset_hz += k * (off - self.offset_hz);
        }
    }

    /// Share of the NID bits that were wrong (0 ..= 1).
    pub fn bit_error_rate(&self) -> f64 {
        self.nid_errs as f64 / (64 * self.nid_ok).max(1) as f64
    }
}

impl P25Receiver {
    pub(super) fn quality_table(&self) -> TableOut {
        let st = self.status();
        let s = &self.stats;
        let frames = s.nid_ok + s.nid_bad;
        // a damaged NID or a failed TSBK is a lost frame; the bit errors are those the code repaired
        let lost =
            (s.nid_bad + s.tsbk_bad) as f64 / (frames + s.tsbk_ok + s.tsbk_bad).max(1) as f64;
        let ber = s.bit_error_rate();
        let mut rows = vec![(
            "state",
            if st.locked {
                format!(
                    "NAC {}, {} calls heard",
                    self.nac.map_or("?".into(), |n| format!("{n:03X}")),
                    s.calls
                )
            } else if frames == 0 {
                "searching: no P25 frame sync on this channel".into()
            } else {
                "searching: the signal was lost".into()
            },
        )];
        if frames > 0 {
            rows.push((
                "signal",
                format!(
                    "C4FM, symbol SNR {}, deviation {:.0} Hz, offset {:+.0} Hz",
                    self.snr_db.map_or("?".into(), |v| format!("{v:.1} dB")),
                    s.dev_hz,
                    s.offset_hz
                ),
            ));
            rows.push(("NAC", self.nac.map_or("?".into(), |n| format!("{n:03X}"))));
            rows.push((
                "bit errors",
                format!("{:.2} % (NID, before the BCH)", 100.0 * ber),
            ));
            rows.push((
                "frames",
                format!("{frames}, {} with a damaged NID", s.nid_bad),
            ));
            let units: Vec<String> = UNIT_NAMES
                .iter()
                .enumerate()
                .map(|(i, u)| format!("{} {}", u.0, s.units[i]))
                .collect();
            rows.push(("data units", units.join(", ")));
            rows.push((
                "TSBK",
                format!("{} good, {} failed CRC", s.tsbk_ok, s.tsbk_bad),
            ));
        }
        rows.push(("level", format!("{:.1} dBFS", self.level_db)));
        rows.push((
            "voice codec",
            if onair_core::codec::available(self.voice.id()) {
                "IMBE plug-in ready".into()
            } else {
                "IMBE plug-in not installed: no sound".into()
            },
        ));
        if let Some(c) = &self.call {
            rows.push((
                "call",
                if c.announced {
                    Self::call_text(c)
                } else {
                    "voice (link control not received yet)".into()
                },
            ));
            if c.alg != 0x80 {
                let alg = if c.alg >= 0 {
                    format!(
                        "{} (0x{:02X}), key 0x{:04X}",
                        cstr(alg_name(c.alg)),
                        c.alg,
                        c.key
                    )
                } else {
                    "algorithm not known yet".into()
                };
                rows.push(("encryption", format!("encrypted, {alg}: not decoded")));
            }
        }
        quality_table(verdict(st.locked, lost.max(ber * 5.0)), rows)
    }
}
