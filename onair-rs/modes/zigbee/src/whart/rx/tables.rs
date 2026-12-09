// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The WirelessHART monitor: the wide capture is split into every 802.15.4 channel (11 - 26) it holds whole, each with its own
// O-QPSK demodulator, so the network's channel hopping does not matter. Networks by network ID (advertisements: ASN, join
// control, channel map), devices by nickname or EUI-64, frames per type and channel, one decode per DLPDU. Payloads are
// encrypted: headers only. Port of core/src/whart/whart_rx.cpp without the results file.

use super::*;

impl WhartReceiver {
    pub(super) fn tables(&self, out: &mut RxOutput) {
        let mut nets: Vec<&Network> = self.nets.iter().collect();
        nets.sort_by(|a, b| b.last.total_cmp(&a.last));
        let chans = |m: u32| -> String {
            (0..16)
                .filter(|k| m >> k & 1 != 0)
                .map(|k| (k + 11).to_string())
                .collect::<Vec<_>>()
                .join(" ")
        };
        out.tables.push(TableOut {
            key: "networks".into(),
            title: "Networks".into(),
            columns: [
                "Network ID",
                "Devices",
                "Frames",
                "Adverts",
                "Last ASN",
                "Join control",
                "Channel map",
                "Channels seen",
                "Level dBFS",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: nets
                .iter()
                .map(|n| {
                    vec![
                        format!("0x{:04X}", n.id),
                        self.devs
                            .iter()
                            .filter(|d| d.net == n.id)
                            .count()
                            .to_string(),
                        n.packets.to_string(),
                        n.adverts.to_string(),
                        if n.adverts > 0 {
                            n.last_asn.to_string()
                        } else {
                            String::new()
                        },
                        if n.adverts > 0 {
                            format!("0x{:02X}", n.join_control)
                        } else {
                            String::new()
                        },
                        if n.adverts > 0 {
                            format!("0x{:04X}", n.channel_map)
                        } else {
                            String::new()
                        },
                        chans(n.channels_seen),
                        format!("{:.1}", n.rssi),
                    ]
                })
                .collect(),
        });
        let mut devs: Vec<&Device> = self.devs.iter().collect();
        devs.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        out.tables.push(TableOut {
            key: "devices".into(),
            title: "Devices".into(),
            columns: [
                "Nickname",
                "EUI-64",
                "Network",
                "Role",
                "Joined",
                "Frames",
                "Channel",
                "Level dBFS",
                "Last frame",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: devs
                .iter()
                .map(|d| {
                    vec![
                        d.nick.map(mac::short_text).unwrap_or_default(),
                        if d.eui != 0 {
                            mac::addr_text(d.eui)
                        } else {
                            String::new()
                        },
                        format!("0x{:04X}", d.net),
                        d.role.clone(),
                        if d.joined { "yes" } else { "" }.into(),
                        d.packets.to_string(),
                        if d.channel != 0 {
                            d.channel.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.1}", d.rssi),
                        d.last.clone(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "channels".into(),
            title: "Frames per channel".into(),
            columns: vec![
                "Channel".into(),
                "WirelessHART".into(),
                "Other 802.15.4".into(),
            ],
            rows: self
                .chans
                .iter()
                .filter(|c| c.ch != 0)
                .map(|c| {
                    let i = (c.ch - FIRST_CHANNEL) as usize;
                    vec![
                        c.ch.to_string(),
                        self.per_channel[i].to_string(),
                        self.other_per_channel[i].to_string(),
                    ]
                })
                .collect(),
        });
        let names = [
            "ACK",
            "Advertise",
            "Keep-Alive",
            "Disconnect",
            "",
            "",
            "",
            "Data",
        ];
        out.tables.push(TableOut {
            key: "types".into(),
            title: "Packet types".into(),
            columns: vec!["Type".into(), "Frames".into()],
            rows: names
                .iter()
                .zip(self.per_type.iter())
                .filter(|(n, c)| !n.is_empty() && **c > 0)
                .map(|(n, c)| vec![n.to_string(), c.to_string()])
                .chain(std::iter::once(vec![
                    "join key".into(),
                    self.join_key.to_string(),
                ]))
                .collect(),
        });
    }
}
