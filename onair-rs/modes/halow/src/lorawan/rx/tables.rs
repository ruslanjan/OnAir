// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LoRaWAN wide-capture monitor: every channel of a regional plan that fits the input band gets a channel filter and one LoRa
// demodulator per spreading factor (normal IQ for uplinks, conjugated samples for the gateways' inverted-IQ downlinks), plus the
// plan's FSK channel; every frame is parsed down to the MAC layer. Keyless: nothing is decrypted, no MIC is checked.
// Port of core/src/lorawan/lorawan_rx.cpp and lora_bank.cpp (the LoRa PHY is the mesh crate's).

use super::*;

impl LorawanReceiver {
    pub(super) fn tables(&self, out: &mut RxOutput) {
        out.tables.push(TableOut {
            key: "lorawan_channels".into(),
            title: format!("LoRaWAN {} channels", PLAN_NAMES[self.plan]),
            columns: ["MHz", "Width", "SF", "Use", "Decoded", "Frames", "CRC bad"]
                .map(String::from)
                .to_vec(),
            rows: self
                .infos
                .iter()
                .map(|c| {
                    vec![
                        format!("{:.3}", c.freq_hz / 1e6),
                        if c.fsk {
                            "FSK 50k".into()
                        } else {
                            format!("{:.0} kHz", c.bw_hz / 1e3)
                        },
                        if c.fsk {
                            "-".into()
                        } else {
                            format!("{}-{}", c.sf_min, c.sf_max)
                        },
                        if c.downlink_only { "down" } else { "up/down" }.into(),
                        if c.in_band { "yes" } else { "no" }.into(),
                        c.frames.to_string(),
                        c.crc_bad.to_string(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "lorawan_devices".into(),
            title: "LoRaWAN devices".into(),
            columns: [
                "Device",
                "Last s",
                "MHz",
                "SF",
                "SNR",
                "Packets",
                "Up",
                "Down",
                "Joins",
                "FCnt",
                "Missed",
                "Last type",
                "MAC",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .devices
                .iter()
                .map(|d| {
                    vec![
                        d.id.clone(),
                        format!("{:.1}", d.last),
                        format!("{:.3}", d.freq_hz / 1e6),
                        if d.sf == 0 {
                            "FSK".into()
                        } else {
                            d.sf.to_string()
                        },
                        format!("{:.1}", d.snr),
                        d.packets.to_string(),
                        d.uplinks.to_string(),
                        d.downlinks.to_string(),
                        d.joins.to_string(),
                        d.fcnt.map(|v| v.to_string()).unwrap_or_default(),
                        d.missed.to_string(),
                        d.last_type.clone(),
                        d.last_mac.clone(),
                    ]
                })
                .collect(),
        });
    }
}
