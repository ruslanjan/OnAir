// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth LE advertising monitor: the packets devices broadcast openly on the advertising channels 37, 38 and 39, as a scanner
//! app shows them. Receive only: it never connects, pairs or transmits, and a CONNECT_IND is shown as a request only. Port of the
//! receiver side of core/src/ble/ble_rx.cpp. The input is one 2 MHz advertising channel at 4 Msps; the whitening tells which
//! channel a packet came from (the tuned one is tried first).

use super::demod::{Demod, Packet, adv_validate};
use super::proto::*;
use rusty_air_sdr_core::{Complex32, Decode, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut};

const DEV_MAX: usize = 400;
const RSSI_HIST: usize = 24;

/// One good advertising packet, as the BLE modes see it.
pub struct AdvEvent {
    pub adv: Adv,
    pub channel: i32,
    pub rssi: f32,
    pub snr_db: f32,
    pub cfo_hz: f64,
    /// Signal time, seconds.
    pub sec: f64,
}

/// The demodulator and the channel hint, shared by the BLE modes.
pub struct BleCore {
    demod: Demod,
    pkts: Vec<Packet>,
    pub hint: i32,
    pub ok: u64,
    pub level: f32,
    pub snr_avg: f32,
    pub cfo_hz: f64,
    pub last_good: f64,
}

impl Default for BleCore {
    fn default() -> Self {
        Self::new()
    }
}

impl BleCore {
    pub fn new() -> Self {
        BleCore {
            demod: Demod::new(&[ADV_ACCESS]),
            pkts: Vec::new(),
            hint: 0,
            ok: 0,
            level: -200.0,
            snr_avg: 0.0,
            cfo_hz: 0.0,
            last_good: -1e9,
        }
    }

    pub fn sec(&self) -> f64 {
        self.demod.samples() as f64 / super::RATE
    }

    pub fn bad(&self) -> u64 {
        self.demod.bad
    }

    pub fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = (center + offset) / 1e6;
        self.hint = if center > 0.0 && f.is_finite() {
            adv_channel_of(f)
        } else {
            0
        };
    }

    pub fn process(&mut self, iq: &[Complex32], ev: &mut Vec<AdvEvent>) {
        if !iq.is_empty() {
            self.level = crate::util::power_db(&iq[..iq.len().min(4096)]);
        }
        let mut order = vec![37, 38, 39];
        if self.hint != 0 {
            order.retain(|&c| c != self.hint);
            order.insert(0, self.hint);
        }
        let mut pkts = std::mem::take(&mut self.pkts);
        pkts.clear();
        self.demod
            .process(iq, &mut |b| adv_validate(b, &order), &mut pkts);
        for p in pkts.drain(..) {
            let Some(adv) = parse_pdu(&p.pdu) else {
                continue;
            };
            self.ok += 1;
            self.snr_avg = if self.ok == 1 {
                p.snr_db
            } else {
                0.8 * self.snr_avg + 0.2 * p.snr_db
            };
            self.cfo_hz = p.cfo_hz;
            let sec = p.at as f64 / super::RATE;
            self.last_good = sec;
            ev.push(AdvEvent {
                adv,
                channel: p.channel,
                rssi: p.rssi,
                snr_db: p.snr_db,
                cfo_hz: p.cfo_hz,
                sec,
            });
        }
        self.pkts = pkts;
    }
}

#[derive(Clone, Default)]
struct Device {
    addr: String,
    random: bool,
    kind: i32,
    name: String,
    vendor: String,
    beacon: String,
    beacon_decoded: bool,
    services: String,
    tx_power: i32,
    connectable: bool,
    scannable: bool,
    extended: bool,
    scanned: bool,
    rssi: f32,
    rssi_hist: Vec<f32>,
    first: f64,
    last: f64,
    packets: u64,
    pdu_mask: u32,
    chan_mask: u8,
}

pub struct BleReceiver {
    core: BleCore,
    ev: Vec<AdvEvent>,
    devs: Vec<Device>,
    per_type: [u64; 8],
    per_channel: [u64; 3],
    next_table: f64,
    dirty: bool,
}

impl Default for BleReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl BleReceiver {
    pub fn new() -> Self {
        BleReceiver {
            core: BleCore::new(),
            ev: Vec::new(),
            devs: Vec::new(),
            per_type: [0; 8],
            per_channel: [0; 3],
            next_table: 0.25,
            dirty: false,
        }
    }

    fn device(&mut self, addr: &[u8; 6], random: bool, sec: f64) -> usize {
        let text = addr_text(addr);
        if let Some(i) = self
            .devs
            .iter()
            .position(|d| d.addr == text && d.random == random)
        {
            return i;
        }
        if self.devs.len() >= DEV_MAX {
            let old = (0..self.devs.len())
                .min_by(|&a, &b| self.devs[a].last.total_cmp(&self.devs[b].last))
                .unwrap_or(0);
            self.devs.remove(old);
        }
        self.devs.push(Device {
            addr: text,
            random,
            kind: addr_kind(random, addr),
            tx_power: 127,
            first: sec,
            ..Device::default()
        });
        self.devs.len() - 1
    }

    fn seen(d: &mut Device, a: &Adv, ch: i32, rssi: f32, sec: f64) {
        d.packets += 1;
        d.rssi = rssi;
        d.rssi_hist.push(rssi);
        if d.rssi_hist.len() > RSSI_HIST {
            d.rssi_hist.remove(0);
        }
        d.last = sec;
        if (0..32).contains(&a.typ) {
            d.pdu_mask |= 1 << a.typ;
        }
        if (37..=39).contains(&ch) {
            d.chan_mask |= 1 << (ch - 37);
        }
    }

    fn accept(&mut self, e: &AdvEvent, out: &mut RxOutput) {
        let a = &e.adv;
        if (0..8).contains(&a.typ) {
            self.per_type[a.typ as usize] += 1;
        }
        if (37..=39).contains(&e.channel) {
            self.per_channel[(e.channel - 37) as usize] += 1;
        }
        let by_peer = a.typ == SCAN_REQ || a.typ == CONNECT_IND;
        let addr = if by_peer {
            addr_text(&a.peer)
        } else if a.has_adv {
            addr_text(&a.adv)
        } else {
            String::new()
        };
        let mut d = Decode::new(
            super::ID,
            format!(
                "ch {} {} {}{}{}",
                e.channel,
                pdu_type_name(a.typ),
                if addr.is_empty() { "-" } else { &addr },
                if a.summary.is_empty() { "" } else { ": " },
                a.summary
            ),
        )
        .field("type", pdu_type_name(a.typ))
        .field("channel", e.channel)
        .field("address", &addr)
        .field(
            "address_kind",
            addr_kind_name(if by_peer {
                addr_kind(a.tx_random, &a.peer)
            } else {
                addr_kind(a.tx_random, &a.adv)
            }),
        )
        .field("rssi_dbfs", format!("{:.1}", e.rssi))
        .field("snr_db", format!("{:.1}", e.snr_db))
        .field("cfo_hz", format!("{:.0}", e.cfo_hz))
        .field("length", a.len);
        if !a.name.is_empty() {
            d = d.field("name", &a.name);
        }
        if !a.vendor.is_empty() {
            d = d.field("vendor", &a.vendor);
        }
        if !a.beacon.is_empty() {
            d = d.field("data", &a.beacon);
        }
        if !a.services.is_empty() {
            d = d.field("services", a.services.join(", "));
        }
        if a.tx_power != 127 {
            d = d.field("tx_power_dbm", a.tx_power);
        }
        if a.has_peer {
            d = d.field("peer", addr_text(&a.peer));
        }
        if !a.data.is_empty() {
            d = d.field("adv_data", crate::util::hex(&a.data));
        }
        out.decodes.push(d);
        // the device that sent it
        if by_peer {
            let i = self.device(&a.peer, a.tx_random, e.sec);
            Self::seen(&mut self.devs[i], a, e.channel, e.rssi, e.sec);
            if a.typ == SCAN_REQ {
                let t = self.device(&a.adv, a.rx_random, e.sec);
                self.devs[t].scanned = true;
            }
        } else if a.has_adv {
            let i = self.device(&a.adv, a.tx_random, e.sec);
            let dv = &mut self.devs[i];
            Self::seen(dv, a, e.channel, e.rssi, e.sec);
            if !a.name.is_empty()
                && (a.name_complete || dv.name.is_empty() || dv.name.len() <= a.name.len())
            {
                dv.name = a.name.clone();
            }
            if !a.vendor.is_empty() {
                dv.vendor = a.vendor.clone();
            }
            if !a.beacon.is_empty() && (a.beacon_decoded || !dv.beacon_decoded) {
                dv.beacon = a.beacon.clone();
                dv.beacon_decoded = a.beacon_decoded;
            }
            if !a.services.is_empty() {
                dv.services = a.services.join(", ");
            }
            if a.tx_power != 127 {
                dv.tx_power = a.tx_power;
            }
            let ext = a.typ == ADV_EXT_IND;
            if a.typ == ADV_IND || a.typ == ADV_DIRECT_IND || (ext && a.adv_mode & 1 != 0) {
                dv.connectable = true;
            }
            if a.typ == ADV_IND || a.typ == ADV_SCAN_IND || (ext && a.adv_mode & 2 != 0) {
                dv.scannable = true;
            }
            if ext {
                dv.extended = true;
            }
        }
        self.dirty = true;
    }

    fn tables(&self, out: &mut RxOutput) {
        let mut devs: Vec<&Device> = self.devs.iter().collect();
        devs.sort_by(|a, b| b.last.total_cmp(&a.last));
        out.tables.push(TableOut {
            key: "ble_devices".into(),
            title: "Bluetooth LE devices".into(),
            columns: [
                "Address", "Kind", "Name", "Vendor", "Data", "Services", "Tx dBm", "Level",
                "Packets", "Channels", "Flags", "First s", "Last s",
            ]
            .map(String::from)
            .to_vec(),
            rows: devs
                .iter()
                .map(|d| {
                    let mut ch = String::new();
                    for k in 0..3 {
                        if d.chan_mask >> k & 1 != 0 {
                            if !ch.is_empty() {
                                ch.push(' ');
                            }
                            ch += &(37 + k).to_string();
                        }
                    }
                    let mut fl = Vec::new();
                    if d.connectable {
                        fl.push("connectable");
                    }
                    if d.scannable {
                        fl.push("scannable");
                    }
                    if d.extended {
                        fl.push("extended");
                    }
                    if d.scanned {
                        fl.push("scanned");
                    }
                    vec![
                        d.addr.clone(),
                        addr_kind_name(d.kind).into(),
                        d.name.clone(),
                        d.vendor.clone(),
                        d.beacon.clone(),
                        d.services.clone(),
                        if d.tx_power != 127 {
                            d.tx_power.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.1}", d.rssi),
                        d.packets.to_string(),
                        ch,
                        fl.join(", "),
                        format!("{:.1}", d.first),
                        format!("{:.1}", d.last),
                    ]
                })
                .collect(),
        });
        let mut rows: Vec<Vec<String>> = (0..8)
            .map(|t| {
                vec![
                    pdu_type_name(t).to_string(),
                    self.per_type[t as usize].to_string(),
                ]
            })
            .collect();
        for k in 0..3 {
            rows.push(vec![
                format!("channel {}", 37 + k),
                self.per_channel[k].to_string(),
            ]);
        }
        rows.push(vec!["CRC failed".into(), self.core.bad().to_string()]);
        out.tables.push(TableOut {
            key: "ble_stats".into(),
            title: "Bluetooth LE packets".into(),
            columns: ["Counter", "Value"].map(String::from).to_vec(),
            rows,
        });
    }
}

impl Receiver for BleReceiver {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut ev = std::mem::take(&mut self.ev);
        self.core.process(iq, &mut ev);
        for e in ev.drain(..) {
            self.accept(&e, out);
        }
        self.ev = ev;
        let t = self.core.sec();
        if t >= self.next_table {
            self.next_table = t + 0.25;
            if self.dirty {
                self.dirty = false;
                self.tables(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let c = &self.core;
        RxStatus {
            locked: c.sec() - c.last_good < 5.0,
            level_db: c.level,
            snr_db: (c.ok > 0).then_some(c.snr_avg),
            text: if c.ok == 0 {
                if c.hint != 0 {
                    format!("listening on channel {}", c.hint)
                } else {
                    "listening for advertising".into()
                }
            } else {
                format!("{} devices, {} packets", self.devs.len(), c.ok)
            },
            decodes: c.ok,
        }
    }
    fn reset(&mut self) {
        let hint = self.core.hint;
        self.core = BleCore::new();
        self.core.hint = hint;
        self.next_table = 0.25;
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.core.set_tuning(center, offset);
    }
}
