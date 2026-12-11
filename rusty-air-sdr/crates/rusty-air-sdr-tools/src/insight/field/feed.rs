// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decodes of the receivers, given to the field analysers. A decode is
//! known by its mode; the values come from its fields.

use super::{AdsbManState, Field, LwHealthFrame, MeshCensusFrame, TrafficFix, litres_from};
use crate::insight::Insight;
use rusty_air_sdr_core::Decode;

fn field<'a>(d: &'a Decode, key: &str) -> Option<&'a str> {
    d.fields.iter().find(|(k, _)| k == key).map(|(_, v)| v.as_str())
}

fn num(d: &Decode, key: &str) -> Option<f64> {
    field(d, key)?.trim().parse::<f64>().ok().filter(|x| x.is_finite())
}

fn lat_lon(d: &Decode) -> Option<(f64, f64)> {
    d.position.or_else(|| Some((num(d, "lat")?, num(d, "lon")?)))
}

/// The class of an AIS sender from the message type.
fn ais_class(msg_type: u32) -> &'static str {
    match msg_type {
        4 | 11 => "base",
        9 => "SAR",
        21 => "aid",
        18 | 19 | 24 => "B",
        _ => "A",
    }
}

/// The LoRaWAN message type (0 - 6) from its name ("Unconfirmed up").
fn lorawan_mtype(name: &str) -> Option<u8> {
    let n = name.to_ascii_lowercase();
    let up = n.contains("up");
    let down = n.contains("down");
    Some(match () {
        () if n.contains("rejoin") => 6,
        () if n.contains("join") && n.contains("req") => 0,
        () if n.contains("join") && n.contains("acc") => 1,
        () if n.contains("unconfirmed") && up => 2,
        () if n.contains("unconfirmed") && down => 3,
        () if n.contains("confirmed") && up => 4,
        () if n.contains("confirmed") && down => 5,
        () => return None,
    })
}

impl Field {
    /// One decode at `t` (Unix seconds), received on `rf_hz`. True when
    /// the mode of the decode belongs to a field analyser.
    pub fn feed(&mut self, d: &Decode, t: f64, rf_hz: f64, out: &mut Vec<Insight>) -> bool {
        match d.mode.0 {
            "adsb" => self.feed_adsb(d, t, out),
            "ais" => {
                if let (Some(mmsi), Some((lat, lon))) = (num(d, "mmsi"), lat_lon(d)) {
                    let ty = num(d, "type").map_or(1, |x| x as u32);
                    // message 27 is the long-range report: channels 75 / 76, for satellites
                    let hz = if ty == 27 { 156.775e6 } else { rf_hz };
                    self.ais(t, mmsi as u32, lat, lon, ais_class(ty), hz, out);
                }
            }
            "sitor" => {
                // not a field decode for the hub: the schedule analyser takes it too
                if let (Some(h), Some(text)) = (field(d, "header"), field(d, "text")) {
                    let mut c = h.chars();
                    if let (Some(station), Some(subject), 4) = (c.next(), c.next(), h.len()) {
                        self.navtex_msg(station, subject, h, text, t as i64, out);
                    }
                }
                return false;
            }
            "flarm" | "ogn_tracker" | "fanet" => {
                let id = field(d, "id").and_then(|x| u32::from_str_radix(x.trim(), 16).ok());
                if let (Some(id), Some((lat, lon)), Some(alt_m)) = (id, lat_lon(d), num(d, "altitude_m")) {
                    let fix = TrafficFix {
                        id,
                        t,
                        lat,
                        lon,
                        alt_m,
                        speed_ms: num(d, "speed_kmh").unwrap_or(0.0) / 3.6,
                        climb_ms: num(d, "climb_ms").unwrap_or(0.0),
                        reports_ground: field(d, "airborne") == Some("false"),
                    };
                    self.flarm_fix(&fix, out);
                }
            }
            "hfdl" => {
                if let (Some(gs), Some(khz)) = (num(d, "gs_id"), num(d, "freq_khz"))
                    && field(d, "direction") == Some("uplink")
                {
                    let squitter = d.summary.starts_with("Squitter") || field(d, "kind").is_some_and(|k| k.contains("quitter"));
                    let snr = num(d, "snr_db").unwrap_or(0.0) as f32;
                    let name = field(d, "ground_station").unwrap_or("");
                    let pos = num(d, "gs_lat").zip(num(d, "gs_lon"));
                    self.hfdl_heard(t, gs as u32, khz as u32, snr, squitter, name, pos, out);
                }
                // not a field decode for the hub: the schedule analyser takes it too
                return false;
            }
            "meshtastic" | "meshcore" | "lora_aprs" | "meshcom" => self.feed_mesh(d, t, out),
            "lorawan" | "lorawan_all_channels" => self.feed_lorawan(d, t, out),
            "wireless_m_bus_meters" => {
                let water = field(d, "type").is_some_and(|x| x.to_ascii_lowercase().contains("water"));
                let volume = d.fields.iter().find(|(k, _)| k.split_once(". ").is_some_and(|x| x.1 == "Volume"));
                if let (true, Some(id), Some((_, v))) = (water, field(d, "id"), volume)
                    && let Some((n, unit)) = v.rsplit_once(' ')
                    && let Some(litres) = n.trim().parse::<f64>().ok().and_then(|x| litres_from(x, unit))
                {
                    let key = format!("{} {id}", field(d, "manufacturer").unwrap_or("")).trim().to_string();
                    self.meter(&key, t, litres, out);
                }
            }
            _ => return false,
        }
        true
    }

    /// ADS-B messages carry parts of the state: join them per aircraft.
    fn feed_adsb(&mut self, d: &Decode, t: f64, out: &mut Vec<Insight>) {
        let Some(hex) = field(d, "icao") else { return };
        if !self.aircraft.contains_key(hex) && self.aircraft.len() >= 5000 {
            return;
        }
        let s = self.aircraft.entry(hex.to_string()).or_insert_with(|| AdsbManState { hex: hex.to_string(), ..Default::default() });
        // values older than 30 s say nothing about now
        if t - s.t > 30.0 {
            *s = AdsbManState { hex: hex.to_string(), callsign: std::mem::take(&mut s.callsign), squawk: s.squawk, ..Default::default() };
        }
        s.t = t;
        if let Some(c) = field(d, "callsign").map(str::trim).filter(|c| !c.is_empty()) {
            s.callsign = c.to_string();
        }
        let mut change = false;
        for (key, slot) in [
            ("altitude_ft", &mut s.alt_ft),
            ("vrate_fpm", &mut s.vrate_fpm),
            ("track_deg", &mut s.heading_deg),
            ("speed_kt", &mut s.speed_kt),
        ] {
            if let Some(v) = num(d, key) {
                *slot = Some(v);
                change = true;
            }
        }
        if let Some(p) = lat_lon(d) {
            s.position = Some(p);
            change = true;
        }
        if let Some(q) = num(d, "squawk") {
            s.squawk = Some(q as u32);
            change = true;
        }
        if change {
            let s = s.clone();
            self.adsb(&s, out);
        }
    }

    fn feed_mesh(&mut self, d: &Decode, t: f64, out: &mut Vec<Insight>) {
        let Some(bytes) = num(d, "bytes") else { return };
        let kind = field(d, "type").unwrap_or("");
        let role = field(d, "role").unwrap_or("");
        let f = MeshCensusFrame {
            t,
            from: field(d, "from").unwrap_or("").to_string(),
            kind: kind.to_string(),
            role: role.to_string(),
            packet_id: field(d, "id").and_then(|x| u32::from_str_radix(x, 16).ok()).unwrap_or(0),
            hops: num(d, "hops").filter(|h| *h >= 0.0).map(|h| h as u32),
            sf: num(d, "SF").map_or(11, |x| x as u32),
            bw_hz: num(d, "bandwidth kHz").map_or(250e3, |x| x * 1e3),
            cr: field(d, "CR").and_then(|x| x.strip_prefix("4/")).and_then(|x| x.parse().ok()).unwrap_or(5),
            payload_bytes: bytes as usize,
            preamble: 16,
            crc_ok: field(d, "CRC") != Some("none"),
        };
        self.mesh_frame(&f, out);
    }

    fn feed_lorawan(&mut self, d: &Decode, t: f64, out: &mut Vec<Insight>) {
        // the two LoRaWAN receivers name the fields in different ways
        let Some(mtype) = field(d, "type").and_then(lorawan_mtype) else { return };
        let either = |a: &str, b: &str| field(d, a).or(field(d, b)).unwrap_or("").to_string();
        let f = LwHealthFrame {
            t,
            mtype,
            dev_addr: either("devaddr", "DevAddr"),
            dev_eui: either("dev_eui", "DevEUI"),
            fcnt: num(d, "fcnt").or(num(d, "FCnt")).map(|x| x as u32),
            sf: num(d, "sf").or(num(d, "SF")).map_or(0, |x| x as u8),
        };
        self.lorawan_frame(&f, out);
    }
}
