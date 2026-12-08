// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Drone Remote ID receiver (port of `core/src/rid/rid_rx.cpp`): the Open Drone ID messages drones broadcast about themselves
//! and their operator, heard on both carriers at once from one 20 Msps capture of the 2.4 GHz band. Receive only: Remote ID is
//! a public broadcast by law, meant to be read by anyone.
//!
//! Frequency plan: with the radio at 2432 MHz (the default) BLE advertising channel 38 (2426 MHz) lies 6 MHz below the centre
//! and Wi-Fi channel 6 (2437 MHz) 5 MHz above it, so both are heard. Tuned elsewhere, the nearest Wi-Fi channel (1, 6 or 11
//! when one is within 6 MHz) is used and BLE only when an advertising channel is within 8 MHz.

use super::ble::{self, BleDemod};
use super::dsss::DsssDemod;
use super::proto::{self, Message};
use super::{ID, RATE};
use onair_core::{Complex32, Decode, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::HashMap;

pub const DEFAULT_CENTRE: f64 = 2432e6;
const MAX_DRONES: usize = 200;
const BLOCK: usize = 8192;

pub fn wifi_channel_mhz(ch: u32) -> f64 {
    if ch == 14 {
        2484.0
    } else {
        2407.0 + 5.0 * f64::from(ch)
    }
}

/// Where the carriers lie for a radio centre: (BLE channel or 0, its offset Hz, Wi-Fi channel, its offset Hz).
pub fn plan(centre_hz: f64) -> (u32, f64, u32, f64) {
    let c = centre_hz / 1e6;
    let mut best = 0;
    let mut bd = 1e9;
    for ch in [1, 6, 11] {
        let d = (wifi_channel_mhz(ch) - c).abs();
        if d <= 6.0 && d < bd {
            bd = d;
            best = ch;
        }
    }
    if best == 0 {
        for ch in 1..=13 {
            let d = (wifi_channel_mhz(ch) - c).abs();
            if d < bd {
                bd = d;
                best = ch;
            }
        }
    }
    let wifi_off = (wifi_channel_mhz(best) - c) * 1e6;
    let (mut bch, mut boff, mut bd) = (0, 0.0, 1e9);
    for ch in 37..=39 {
        let d = ble::channel_mhz(ch) - c;
        if d.abs() <= 8.0 && d.abs() < bd {
            bd = d.abs();
            bch = ch;
            boff = d * 1e6;
        }
    }
    (bch, boff, best, wifi_off)
}

#[derive(Clone, Debug, Default)]
struct Drone {
    mac: String,
    via_ble: bool,
    via_wifi: bool,
    serial: String,
    session: String,
    caa: String,
    utm: String,
    ua_type: u8,
    status: u8,
    pos: Option<(f64, f64)>,
    alt_geo: f64,
    height: f64,
    speed: f64,
    direction: f64,
    operator: Option<(f64, f64)>,
    operator_id: String,
    self_id: String,
    category: u8,
    ua_class: u8,
    messages: u64,
    snr_db: f32,
    last_seen: f64,
}

pub struct RidReceiver {
    centre: f64,
    ble: Option<BleDemod>,
    wifi: DsssDemod,
    plan: (u32, f64, u32, f64),
    pend: Vec<Complex32>,
    n: i64,
    drones: HashMap<String, Drone>,
    ok: u64,
    ble_rid: u64,
    wifi_rid: u64,
    last_good: f64,
    next_table: f64,
    dirty: bool,
    snr: Option<f32>,
}

impl Default for RidReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl RidReceiver {
    pub fn new() -> Self {
        let mut r = RidReceiver {
            centre: DEFAULT_CENTRE,
            ble: None,
            wifi: DsssDemod::new(RATE, 0.0),
            plan: (0, 0.0, 0, 0.0),
            pend: Vec::new(),
            n: 0,
            drones: HashMap::new(),
            ok: 0,
            ble_rid: 0,
            wifi_rid: 0,
            last_good: -100.0,
            next_table: 0.02,
            dirty: false,
            snr: None,
        };
        r.apply_plan();
        r
    }

    fn apply_plan(&mut self) {
        self.plan = plan(self.centre);
        let (bch, boff, _, woff) = self.plan;
        self.ble = (bch != 0).then(|| BleDemod::new(RATE, boff, bch));
        self.wifi = DsssDemod::new(RATE, woff);
    }

    fn now(&self) -> f64 {
        self.n as f64 / RATE
    }

    fn heard(
        &mut self,
        mac: String,
        wifi: bool,
        channel: u32,
        counter: u8,
        snr: f32,
        msgs: &[Message],
        out: &mut RxOutput,
    ) {
        let tn = self.now();
        self.last_good = tn;
        self.snr = Some(snr);
        if self.drones.len() >= MAX_DRONES
            && !self.drones.contains_key(&mac)
            && let Some(old) = self
                .drones
                .iter()
                .min_by(|a, b| a.1.last_seen.total_cmp(&b.1.last_seen))
                .map(|x| x.0.clone())
        {
            self.drones.remove(&old);
        }
        let d = self.drones.entry(mac.clone()).or_insert_with(|| Drone {
            mac: mac.clone(),
            alt_geo: -1000.0,
            height: -1000.0,
            speed: -1.0,
            direction: -1.0,
            ..Drone::default()
        });
        if wifi {
            d.via_wifi = true;
        } else {
            d.via_ble = true;
        }
        d.snr_db = snr;
        d.last_seen = tn;
        self.dirty = true;
        for m in msgs {
            d.messages += 1;
            self.ok += 1;
            match m.typ {
                proto::BASIC_ID => {
                    d.ua_type = m.ua_type;
                    match m.id_type {
                        1 => d.serial = m.id.clone(),
                        2 => d.caa = m.id.clone(),
                        3 => d.utm = m.id.clone(),
                        4 => d.session = m.id.clone(),
                        _ => {}
                    }
                }
                proto::LOCATION => {
                    d.status = m.status;
                    d.alt_geo = m.alt_geo;
                    d.height = m.height;
                    d.speed = m.speed;
                    d.direction = m.direction;
                    if m.pos_valid {
                        d.pos = Some((m.lat, m.lon));
                    }
                }
                proto::SELF_ID => d.self_id = m.text.clone(),
                proto::SYSTEM => {
                    if m.op_valid {
                        d.operator = Some((m.op_lat, m.op_lon));
                    }
                    d.category = m.category;
                    d.ua_class = m.ua_class;
                }
                proto::OPERATOR_ID => d.operator_id = m.text.clone(),
                _ => {}
            }
            let name = [&d.serial, &d.session, &d.caa, &d.utm]
                .into_iter()
                .find(|s| !s.is_empty())
                .cloned()
                .unwrap_or_else(|| mac.clone());
            let mut x = Decode::new(ID, format!("{name}: {}", proto::summary(m)))
                .field("mac", &mac)
                .field("id", &name)
                .field(
                    "carrier",
                    if wifi {
                        format!("Wi-Fi ch {channel}")
                    } else {
                        format!("BLE ch {channel}")
                    },
                )
                .field("message", proto::msg_type_name(m.typ))
                .field("counter", counter)
                .field("snr_db", format!("{snr:.1}"));
            match m.typ {
                proto::BASIC_ID => {
                    x = x
                        .field("id_type", proto::id_type_name(m.id_type))
                        .field("ua_type", proto::ua_type_name(m.ua_type))
                        .field("uas_id", &m.id);
                }
                proto::LOCATION => {
                    x = x.field("status", proto::status_name(m.status));
                    if m.pos_valid {
                        x = x
                            .field("lat", format!("{:.6}", m.lat))
                            .field("lon", format!("{:.6}", m.lon))
                            .at(m.lat, m.lon);
                    }
                    if m.alt_geo > -1000.0 {
                        x = x.field("altitude_geo_m", format!("{:.1}", m.alt_geo));
                    }
                    if m.alt_baro > -1000.0 {
                        x = x.field("altitude_baro_m", format!("{:.1}", m.alt_baro));
                    }
                    if m.height > -1000.0 {
                        x = x.field(
                            if m.height_type == 1 {
                                "height_agl_m"
                            } else {
                                "height_takeoff_m"
                            },
                            format!("{:.1}", m.height),
                        );
                    }
                    if m.speed >= 0.0 {
                        x = x.field("speed_ms", format!("{:.2}", m.speed));
                    }
                    if m.direction >= 0.0 {
                        x = x.field("track_deg", format!("{:.0}", m.direction));
                    }
                    if let Some(v) = m.vspeed {
                        x = x.field("vspeed_ms", format!("{v:.1}"));
                    }
                }
                proto::SYSTEM => {
                    x = x
                        .field("operator_location", proto::op_loc_type_name(m.op_loc_type))
                        .field("category", proto::category_name(m.category))
                        .field("class", proto::class_name(m.ua_class));
                    if m.op_valid {
                        x = x
                            .field("operator_lat", format!("{:.6}", m.op_lat))
                            .field("operator_lon", format!("{:.6}", m.op_lon))
                            .at(m.op_lat, m.op_lon);
                    }
                }
                proto::OPERATOR_ID => x = x.field("operator_id", &m.text),
                proto::SELF_ID => x = x.field("description", &m.text),
                proto::AUTH => {
                    x = x
                        .field("auth_type", proto::auth_type_name(m.auth_type))
                        .field("page", m.page)
                }
                _ => {}
            }
            out.decodes.push(x);
        }
    }

    fn block(&mut self, x: &[Complex32], out: &mut RxOutput) {
        let mut advs = Vec::new();
        if let Some(b) = self.ble.as_mut() {
            b.feed(x, &mut advs);
        }
        let mut frames = Vec::new();
        self.wifi.feed(x, &mut frames);
        self.n += x.len() as i64;
        for a in advs {
            let mut msgs = Vec::new();
            if let Some(c) = proto::from_ble_adv_data(&a.data, &mut msgs) {
                self.ble_rid += 1;
                self.heard(
                    ble::addr_text(&a.addr),
                    false,
                    a.channel,
                    c,
                    a.snr_db,
                    &msgs,
                    out,
                );
            }
        }
        for f in frames {
            let mut msgs = Vec::new();
            if let Some(c) = proto::from_beacon(&f.mpdu, &mut msgs) {
                self.wifi_rid += 1;
                let mac = f.mpdu[10..16]
                    .iter()
                    .map(|b| format!("{b:02X}"))
                    .collect::<Vec<_>>()
                    .join(":");
                self.heard(mac, true, self.plan.2, c, f.snr_db, &msgs, out);
            }
        }
        if self.now() >= self.next_table {
            self.next_table += 0.5;
            self.table(out);
        }
    }

    fn table(&mut self, out: &mut RxOutput) {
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

impl Receiver for RidReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        // fixed blocks, so the output does not depend on how the input was cut
        let mut i = 0;
        while i < iq.len() {
            let k = (BLOCK - self.pend.len()).min(iq.len() - i);
            self.pend.extend_from_slice(&iq[i..i + k]);
            i += k;
            if self.pend.len() == BLOCK {
                let b = std::mem::take(&mut self.pend);
                self.block(&b, out);
                self.pend = b;
                self.pend.clear();
            }
        }
    }

    fn status(&self) -> RxStatus {
        let (bch, _, wch, _) = self.plan;
        let carriers = if bch != 0 {
            format!("BLE ch {bch} + Wi-Fi ch {wch}")
        } else {
            format!("Wi-Fi ch {wch}")
        };
        RxStatus {
            locked: self.now() - self.last_good < 5.0,
            level_db: 0.0,
            snr_db: self.snr,
            text: format!(
                "{} drones, {} messages ({} BLE, {} Wi-Fi packets); {carriers}",
                self.drones.len(),
                self.ok,
                self.ble_rid,
                self.wifi_rid
            ),
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.apply_plan();
        self.pend.clear();
        let t = self.now();
        for d in self.drones.values_mut() {
            d.last_seen -= t;
        }
        self.n = 0;
        self.next_table = 0.02;
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        if c.is_finite() && c > 0.0 && (c - self.centre).abs() > 1.0 {
            self.centre = c;
            self.apply_plan();
        }
    }
}
