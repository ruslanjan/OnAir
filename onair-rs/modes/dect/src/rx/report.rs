// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The report, the summary and the tables.

use super::*;

impl DectReceiver {
    pub(super) fn report(&mut self) {
        self.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
        self.tables_due = true;
    }

    pub(super) fn summary(&self) -> String {
        let s = &self.stats;
        let mut t = if s.blocks_ok == 0 && s.base_bursts + s.handset_bursts == 0 {
            "listening for DECT on the carrier".to_string()
        } else {
            format!(
                "{} base stations, {} base / {} handset bursts",
                self.bases.len(),
                s.base_bursts,
                s.handset_bursts
            )
        };
        if let Some((b, n)) = self.band {
            t.push_str(&format!(
                ", carrier {n} ({:.3} MHz, {})",
                self.channel_mhz, BANDS[b].id
            ));
        }
        t
    }

    pub(super) fn tables(&self, out: &mut RxOutput) {
        let now = self.sig_sec();
        let rows = self
            .bases()
            .into_iter()
            .map(|b| {
                let slots: Vec<String> = (0..SLOTS)
                    .filter(|s| b.slots_mask >> s & 1 != 0)
                    .map(|s| s.to_string())
                    .collect();
                vec![
                    hex40(b.rfpi.value),
                    arc_name(b.rfpi.arc).to_string(),
                    b.rfpi.emc.map_or(String::new(), |v| v.to_string()),
                    b.rfpi.fpn.map_or(String::new(), |v| v.to_string()),
                    format!("{:.0}", b.rssi),
                    slots.join(", "),
                    b.frames.to_string(),
                    b.nt_seen.to_string(),
                    b.qt_seen.to_string(),
                    b.qt_last.map_or(String::new(), hex40),
                    format!("{:.1} s ago", (now - b.last_sec).max(0.0)),
                ]
            })
            .collect();
        let cols = |c: &[&str]| c.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "bases".into(),
            title: "Base stations".into(),
            columns: cols(&[
                "RFPI",
                "Class",
                "EMC",
                "FPN",
                "dBFS",
                "Slots",
                "Bursts",
                "Nt",
                "Qt",
                "System info",
                "Heard",
            ]),
            rows,
        });
        out.tables.push(TableOut {
            key: "log".into(),
            title: "Burst log".into(),
            columns: cols(&["Time s", "From", "dBFS", "Tail", "Content"]),
            rows: self
                .log
                .iter()
                .map(|l| {
                    vec![
                        format!("{:.6}", l.sec),
                        if l.from_base { "base" } else { "handset" }.to_string(),
                        format!("{:.0}", l.rssi),
                        tail_name(l.ta).to_string(),
                        hex40(l.tail),
                    ]
                })
                .collect(),
        });
        let s = &self.stats;
        let kv = |k: &str, v: String| vec![k.to_string(), v];
        out.tables.push(TableOut {
            key: "channel".into(),
            title: "Channel".into(),
            columns: cols(&["Item", "Value"]),
            rows: vec![
                kv(
                    "carrier",
                    self.band.map_or("-".into(), |(b, n)| {
                        format!("{n} ({:.3} MHz, {})", self.channel_mhz, BANDS[b].name)
                    }),
                ),
                kv("A-fields good", s.blocks_ok.to_string()),
                kv("A-fields bad CRC", s.blocks_bad.to_string()),
                kv("base bursts", s.base_bursts.to_string()),
                kv("handset bursts", s.handset_bursts.to_string()),
                kv(
                    "CRC plain / complemented",
                    format!("{} / {}", s.crc_plain, s.crc_inverted),
                ),
                kv("carrier offset", format!("{:.1} kHz", s.cfo_hz / 1e3)),
                kv("SNR", format!("{:.1} dB", s.snr_db)),
            ],
        });
    }
}
