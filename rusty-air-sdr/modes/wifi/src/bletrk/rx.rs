// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! BLE tracker detector receiver: the Bluetooth LE demodulator's good advertisements, the tracker ones into the book. A decode when a
//! tracker is first heard and one per alert; the trackers and alerts as tables. Port of core/src/bletrk/bletrk_live.cpp.

use super::book::Book;
use super::proto::{Kind, detect};
use crate::ble::proto::*;
use crate::ble::rx::{AdvEvent, BleCore};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};

pub struct TrackerReceiver {
    core: BleCore,
    ev: Vec<AdvEvent>,
    pub book: Book,
    tracker_packets: u64,
    next_tick: f64,
    /// Signal time of the earlier runs (the book's clock never restarts).
    t0: f64,
}

impl Default for TrackerReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl TrackerReceiver {
    pub fn new() -> Self {
        TrackerReceiver {
            core: BleCore::new(),
            ev: Vec::new(),
            book: Book::new(),
            tracker_packets: 0,
            next_tick: 0.25,
            t0: 0.0,
        }
    }

    fn sec(&self) -> f64 {
        self.t0 + self.core.sec()
    }

    fn on_adv(&mut self, e: &AdvEvent, out: &mut RxOutput) {
        let a = &e.adv;
        if !a.has_adv || a.data.is_empty() {
            return;
        }
        if ![ADV_IND, ADV_NONCONN_IND, ADV_SCAN_IND, SCAN_RSP].contains(&a.typ) {
            return;
        }
        let Some(d) = detect(&a.data) else {
            return;
        };
        self.tracker_packets += 1;
        let addr = addr_text(&a.adv);
        if self.book.hear(&addr, &d, e.rssi, self.t0 + e.sec) {
            let mut dc = Decode::new(
                super::ID,
                format!("{} tracker ..{}", d.kind.name(), &addr[addr.len() - 5..]),
            )
            .field("kind", d.kind.name())
            .field("address_tail", &addr[addr.len() - 5..])
            .field("rssi_dbfs", format!("{:.1}", e.rssi))
            .field("channel", e.channel);
            if d.separated {
                dc = dc.field("separated_from_owner", true);
            }
            if d.status >= 0 {
                dc = dc.field("status", format!("0x{:02X}", d.status));
            }
            if d.unwanted_protection {
                dc = dc.field("unwanted_tracking_protection", true);
            }
            out.decodes.push(dc);
        }
    }

    fn tick(&mut self, out: &mut RxOutput) {
        let t = self.sec();
        for a in self.book.tick(t) {
            out.decodes.push(
                Decode::new(super::ID, a.text.clone())
                    .field("alert", "unwanted tracking")
                    .field("kind", a.kind.name())
                    .field("minutes", format!("{:.1}", a.minutes))
                    .field("rssi_dbfs", format!("{:.1}", a.rssi_avg)),
            );
        }
        let (v, now, win, following) = self.book.list(t);
        const PROX: [&str; 3] = ["far", "medium", "near"];
        const TREND: [&str; 3] = ["moving away", "steady", "approaching"];
        out.tables.push(TableOut {
            key: "ble_trackers".into(),
            title: "Item trackers".into(),
            columns: [
                "Tracker",
                "Kind",
                "Following",
                "Separated",
                "Proximity",
                "Trend",
                "Level",
                "Average",
                "Peak",
                "Minutes",
                "Presence %",
                "Near %",
                "Packets",
                "Addresses",
            ]
            .map(String::from)
            .to_vec(),
            rows: v
                .iter()
                .map(|t| {
                    vec![
                        t.label.clone(),
                        t.kind.name().into(),
                        if t.following {
                            "yes".into()
                        } else {
                            String::new()
                        },
                        if t.separated {
                            "yes".into()
                        } else {
                            String::new()
                        },
                        PROX[t.proximity.clamp(0, 2) as usize].into(),
                        TREND[(t.trend + 1).clamp(0, 2) as usize].into(),
                        format!("{:.1}", t.rssi),
                        format!("{:.1}", t.rssi_avg),
                        format!("{:.1}", t.rssi_peak),
                        format!("{:.1}", (t.last - t.first) / 60.0),
                        format!("{:.0}", t.presence * 100.0),
                        format!("{:.0}", t.near_frac * 100.0),
                        t.packets.to_string(),
                        t.addresses.to_string(),
                    ]
                })
                .collect(),
        });
        let kinds = [
            Kind::FindMy,
            Kind::Tile,
            Kind::Chipolo,
            Kind::SmartTag,
            Kind::GoogleFmd,
        ];
        let mut rows: Vec<Vec<String>> = kinds
            .iter()
            .map(|k| {
                vec![
                    k.name().to_string(),
                    now[*k as usize].to_string(),
                    win[*k as usize].to_string(),
                ]
            })
            .collect();
        rows.push(vec![
            "following you".into(),
            following.to_string(),
            String::new(),
        ]);
        out.tables.push(TableOut {
            key: "ble_tracker_counts".into(),
            title: "Trackers heard".into(),
            columns: ["Kind", "Last minute", "In memory"]
                .map(String::from)
                .to_vec(),
            rows,
        });
        if !self.book.alerts.is_empty() {
            out.tables.push(TableOut {
                key: "ble_tracker_alerts".into(),
                title: "Unwanted tracking alerts".into(),
                columns: ["Signal s", "Alert"].map(String::from).to_vec(),
                rows: self
                    .book
                    .alerts
                    .iter()
                    .map(|a| vec![format!("{:.1}", a.sec), a.text.clone()])
                    .collect(),
            });
        }
    }
}

impl Receiver for TrackerReceiver {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        // in pieces cut at the quarter seconds, so the book's clock does not depend on the block size
        let mut i = 0;
        while i < iq.len() {
            let to_tick = ((self.next_tick - self.core.sec()) * crate::ble::RATE)
                .ceil()
                .max(1.0) as usize;
            let k = (iq.len() - i).min(to_tick);
            let mut ev = std::mem::take(&mut self.ev);
            self.core.process(&iq[i..i + k], &mut ev);
            for e in ev.drain(..) {
                self.on_adv(&e, out);
            }
            self.ev = ev;
            i += k;
            if self.core.sec() >= self.next_tick - 1e-9 {
                self.next_tick += 0.25;
                self.tick(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let t = self.sec();
        let (_, now, _, following) = self.book.list(t);
        let n: u32 = now.iter().sum();
        RxStatus {
            locked: self.core.sec() - self.core.last_good < 5.0,
            level_db: self.core.level,
            snr_db: (self.core.ok > 0).then_some(self.core.snr_avg),
            text: if self.core.ok == 0 {
                "listening for advertising".into()
            } else if following > 0 {
                format!(
                    "{following} tracker{} following you",
                    if following == 1 { "" } else { "s" }
                )
            } else if n == 0 {
                "no trackers nearby".into()
            } else {
                format!("{n} tracker{} nearby", if n == 1 { "" } else { "s" })
            },
            decodes: self.tracker_packets,
        }
    }
    fn reset(&mut self) {
        // the demodulator only: the book stays, its clock goes on
        let hint = self.core.hint;
        self.t0 += self.core.sec();
        self.core = BleCore::new();
        self.core.hint = hint;
        self.next_tick = 0.25;
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "alert_minutes",
                "Alert after (minutes)",
                self.book.cfg.alert_sec / 60.0,
                0.01,
                240.0,
            ),
            Param::float(
                "near_dbfs",
                "Near when the level is above (dBFS)",
                f64::from(self.book.cfg.near_dbfs),
                -120.0,
                0.0,
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let v: f64 = value.trim().parse().unwrap_or(0.0);
        if key == "alert_minutes" {
            self.book.cfg.alert_sec = v * 60.0;
        } else {
            self.book.cfg.near_dbfs = v as f32;
        }
        Ok(())
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.core.set_tuning(center, offset);
    }
}
