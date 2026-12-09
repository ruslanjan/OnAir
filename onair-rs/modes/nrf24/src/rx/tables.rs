// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// nRF24L01(+) Enhanced ShockBurst sniffer (port of core/src/nrf24/nrf24_rx.cpp). The channel is received by three
// demodulators at once, one per data rate (250 kbit/s, 1 and 2 Mbit/s): each is a short box filter, an FM
// discriminator and, when a burst found from the signal power has ended, a slicer with a clock loop over the stored
// samples of the burst (pre-roll included, so the preamble is complete). The bits go to the sniffer
// (`proto::sniff`): candidate address lengths and positions, a frame is accepted when its CRC is right. CRC-8 frames
// wait for a third sight of the same frame (or an address already known).

use super::*;

impl Nrf24Receiver {
    pub(super) fn tables(&self) -> Vec<TableOut> {
        let frames = TableOut {
            key: "nrf24-frames".into(),
            title: "nRF24 frames (newest first)".into(),
            columns: [
                "time s", "address", "rate", "len", "PID", "no ACK", "CRC", "payload", "text",
                "SNR dB", "repeats",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .frames
                .iter()
                .take(50)
                .map(|e| {
                    vec![
                        format!("{:.3}", e.time_sec),
                        e.address.clone(),
                        format!("{} k", e.rate_kbps),
                        e.payload_len.to_string(),
                        e.pid.to_string(),
                        if e.no_ack { "yes" } else { "" }.into(),
                        format!("CRC-{}", e.crc_bits),
                        e.payload_hex.clone(),
                        e.text.clone(),
                        format!("{:.0}", e.snr_db),
                        e.repeats.to_string(),
                    ]
                })
                .collect(),
        };
        let devices = TableOut {
            key: "nrf24-devices".into(),
            title: "nRF24 addresses".into(),
            columns: [
                "address", "bytes", "rate", "CRC", "frames", "last len", "first s", "last s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .devices
                .iter()
                .map(|d| {
                    vec![
                        d.address.clone(),
                        d.addr_len.to_string(),
                        format!("{} k", d.rate_kbps),
                        format!("CRC-{}", d.crc_bits),
                        d.count.to_string(),
                        d.last_payload_len.to_string(),
                        format!("{:.1}", d.first_sec),
                        format!("{:.1}", d.last_sec),
                    ]
                })
                .collect(),
        };
        vec![frames, devices]
    }
}
