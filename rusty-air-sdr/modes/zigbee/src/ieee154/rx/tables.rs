// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Zigbee / Thread monitor: the frames devices send openly on one 802.15.4 channel (2.4 GHz O-QPSK, or the sub-GHz BPSK
// channels at 868.3 / 906 - 924 MHz), as a sniffer shows them. Networks (PAN ID, extended PAN ID or Thread network name,
// coordinator, join state), devices (short and extended address, vendor, role) and one decode per good frame. Receive only:
// encrypted payloads stay encrypted. Port of core/src/zigbee/zigbee_rx.cpp without the key store decryption, the PCAP writer,
// the wire tap, the topology map and the results file.

use super::*;

impl Ieee154Receiver {
    pub(super) fn tables(&self, out: &mut RxOutput) {
        let mut pans: Vec<&Pan> = self.pans.iter().collect();
        pans.sort_by(|a, b| b.last.total_cmp(&a.last));
        let rows = pans
            .iter()
            .map(|p| {
                let n = self
                    .devs
                    .iter()
                    .filter(|d| {
                        d.pan == p.pan
                            && (d.channel == p.channel || d.channel == 0 || p.channel == 0)
                    })
                    .count();
                let mut r = vec![
                    format!("0x{:04X}", p.pan),
                    mac::channel_code_name(p.channel),
                    if self.thread {
                        p.network_name.clone()
                    } else {
                        p.ext_pan.clone()
                    },
                ];
                if self.thread {
                    r.push(p.ext_pan.clone());
                    r.push(if p.thread_version >= 0 {
                        p.thread_version.to_string()
                    } else {
                        String::new()
                    });
                } else {
                    r.push(if p.stack_profile >= 0 {
                        p.stack_profile.to_string()
                    } else {
                        String::new()
                    });
                    r.push(if p.upper { "yes" } else { "" }.into());
                }
                r.extend([
                    p.coordinator.clone(),
                    if p.join_open { "open" } else { "closed" }.into(),
                    n.to_string(),
                    p.packets.to_string(),
                    format!("{:.1}", p.rssi),
                ]);
                r
            })
            .collect();
        let cols: &[&str] = if self.thread {
            &[
                "PAN",
                "Channel",
                "Network name",
                "Ext PAN",
                "Version",
                "Coordinator",
                "Join",
                "Devices",
                "Frames",
                "Level dBFS",
            ]
        } else {
            &[
                "PAN",
                "Channel",
                "Ext PAN",
                "Stack profile",
                "Zigbee",
                "Coordinator",
                "Join",
                "Devices",
                "Frames",
                "Level dBFS",
            ]
        };
        out.tables.push(TableOut {
            key: "networks".into(),
            title: "Networks".into(),
            columns: cols.iter().map(|s| s.to_string()).collect(),
            rows,
        });
        let mut devs: Vec<&Device> = self.devs.iter().collect();
        devs.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        let rows = devs
            .iter()
            .map(|d| {
                vec![
                    d.short.map(mac::short_text).unwrap_or_default(),
                    if d.ext != 0 {
                        mac::addr_text(d.ext)
                    } else {
                        String::new()
                    },
                    d.vendor.to_string(),
                    format!("0x{:04X}", d.pan),
                    d.role.clone(),
                    d.packets.to_string(),
                    format!("{:.1}", d.rssi),
                    d.last.clone(),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "devices".into(),
            title: "Devices".into(),
            columns: [
                "Short",
                "Extended",
                "Vendor",
                "PAN",
                "Role",
                "Frames",
                "Level dBFS",
                "Last frame",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let names = [
            "Beacon",
            "Data",
            "Ack",
            "MAC cmd",
            "Reserved",
            "Multipurpose",
            "Fragment",
            "Extended",
        ];
        out.tables.push(TableOut {
            key: "stats".into(),
            title: "Frame types".into(),
            columns: vec!["Type".into(), "Frames".into()],
            rows: names
                .iter()
                .zip(self.per_type.iter())
                .filter(|(_, n)| **n > 0)
                .map(|(a, n)| vec![a.to_string(), n.to_string()])
                .chain(std::iter::once(vec![
                    "encrypted".into(),
                    self.encrypted.to_string(),
                ]))
                .collect(),
        });
    }
}
