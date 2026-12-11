// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Drone Remote ID receiver (port of `core/src/rid/rid_rx.cpp`): the Open Drone ID messages drones broadcast about themselves
// and their operator, heard on both carriers at once from one 20 Msps capture of the 2.4 GHz band. Receive only: Remote ID is
// a public broadcast by law, meant to be read by anyone.
//
// Frequency plan: with the radio at 2432 MHz (the default) BLE advertising channel 38 (2426 MHz) lies 6 MHz below the centre
// and Wi-Fi channel 6 (2437 MHz) 5 MHz above it, so both are heard. Tuned elsewhere, the nearest Wi-Fi channel (1, 6 or 11
// when one is within 6 MHz) is used and BLE only when an advertising channel is within 8 MHz.

use super::*;

impl RidReceiver {
    pub(super) fn table(&mut self, out: &mut RxOutput) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        let tn = self.now();
        let mut v: Vec<&Drone> = self.drones.values().collect();
        v.sort_by(|a, b| b.last_seen.total_cmp(&a.last_seen).then(a.mac.cmp(&b.mac)));
        let f = |x: f64, d: usize| {
            if x > -1000.0 {
                format!("{x:.d$}")
            } else {
                String::new()
            }
        };
        let rows = v
            .iter()
            .map(|d| {
                let (la, lo) = d
                    .pos
                    .map(|p| (format!("{:.6}", p.0), format!("{:.6}", p.1)))
                    .unwrap_or_default();
                let (ola, olo) = d
                    .operator
                    .map(|p| (format!("{:.6}", p.0), format!("{:.6}", p.1)))
                    .unwrap_or_default();
                vec![
                    d.mac.clone(),
                    match (d.via_ble, d.via_wifi) {
                        (true, true) => "BLE + Wi-Fi",
                        (true, false) => "BLE",
                        _ => "Wi-Fi",
                    }
                    .into(),
                    d.serial.clone(),
                    d.session.clone(),
                    if d.caa.is_empty() {
                        d.utm.clone()
                    } else {
                        d.caa.clone()
                    },
                    proto::ua_type_name(d.ua_type).into(),
                    proto::status_name(d.status).into(),
                    la,
                    lo,
                    f(d.alt_geo, 1),
                    f(d.height, 1),
                    if d.speed >= 0.0 {
                        format!("{:.1}", d.speed)
                    } else {
                        String::new()
                    },
                    if d.direction >= 0.0 {
                        format!("{:.0}", d.direction)
                    } else {
                        String::new()
                    },
                    ola,
                    olo,
                    d.operator_id.clone(),
                    d.self_id.clone(),
                    format!(
                        "{} {}",
                        proto::category_name(d.category),
                        proto::class_name(d.ua_class)
                    ),
                    d.messages.to_string(),
                    format!("{:.1}", d.snr_db),
                    format!("{:.0}", tn - d.last_seen),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "rid_drones".into(),
            title: "Remote ID drones".into(),
            columns: [
                "Address",
                "Carrier",
                "Serial",
                "Session ID",
                "Registration",
                "UA type",
                "Status",
                "Lat",
                "Lon",
                "Alt m",
                "Height m",
                "m/s",
                "Track",
                "Operator lat",
                "Operator lon",
                "Operator ID",
                "Self-ID",
                "Category",
                "Msgs",
                "SNR dB",
                "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}
