// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tables of telegrams, bursts and balises.

use super::*;

impl EbicabReceiver {
    pub(super) fn tables(&self, out: &mut RxOutput) {
        out.tables.push(TableOut {
            key: "balises".into(),
            title: "Balises".into(),
            columns: [
                "NID_C",
                "NID_BG",
                "N_PIG",
                "N_TOTAL",
                "M_VERSION",
                "Telegrams",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .balises
                .iter()
                .rev()
                .map(|b| {
                    vec![
                        b.nid_c.to_string(),
                        b.nid_bg.to_string(),
                        b.n_pig.to_string(),
                        b.n_total.to_string(),
                        b.m_version.to_string(),
                        b.count.to_string(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "telegrams".into(),
            title: "Telegrams".into(),
            columns: [
                "Time s",
                "Format",
                "NID_C",
                "NID_BG",
                "N_PIG",
                "Repeats",
                "SNR dB",
                "Packets",
                "User bits",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .telegrams
                .iter()
                .rev()
                .map(|r| {
                    vec![
                        format!("{:.3}", r.time),
                        if r.t.long_fmt { "long" } else { "short" }.into(),
                        r.t.header.nid_c.to_string(),
                        r.t.header.nid_bg.to_string(),
                        r.t.header.n_pig.to_string(),
                        r.repeats.to_string(),
                        format!("{:.1}", r.snr),
                        r.t.packets
                            .iter()
                            .map(|p| p.text.as_str())
                            .collect::<Vec<_>>()
                            .join("; "),
                        r.t.hex.clone(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "bursts".into(),
            title: "Bursts without a telegram".into(),
            columns: ["Time s", "Length us", "Bits", "Hint", "First bits"]
                .map(String::from)
                .to_vec(),
            rows: self
                .bursts
                .iter()
                .rev()
                .map(|b| {
                    vec![
                        format!("{:.3}", b.time),
                        format!("{:.0}", b.dur_us),
                        b.bits.to_string(),
                        b.hint.to_string(),
                        b.head.clone(),
                    ]
                })
                .collect(),
        });
    }
}
