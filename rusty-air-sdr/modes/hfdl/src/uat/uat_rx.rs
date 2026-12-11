// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// UAT, the 978 MHz Universal Access Transceiver (RTCA DO-282B): ADS-B and TIS-B downlink messages of aircraft and
// the FIS-B uplink of ground stations (weather text, NEXRAD blocks, NOTAM / AIRMET / SIGMET overlays).
// Port of the C++ `core/src/uat`: the demodulator with soft-decision erasures, the message layer of `rust/rusty_air_sdr_uat`,
// the display text of dump978's `uat_decode.c`, the aircraft tracker and the FIS-B product views.

use super::*;

pub(super) fn aircraft_of(m: &Adsb) -> Aircraft {
    let mut ac = Aircraft {
        icao: m.address & 0xFF_FFFF,
        ..Default::default()
    };
    let cs = display::callsign(m);
    if m.callsign_type == downlink::CS_CALLSIGN && !cs.is_empty() {
        ac.callsign = cs;
    } else if m.callsign_type == downlink::CS_SQUAWK {
        ac.squawk = cs.trim().parse().ok();
    }
    if m.position_valid != 0 {
        ac.pos = Some((m.lat, m.lon));
    }
    match m.altitude_type {
        downlink::ALT_BARO => ac.alt_ft = Some(m.altitude),
        downlink::ALT_GEO => ac.geo_alt_ft = Some(m.altitude),
        _ => {}
    }
    if m.speed_valid != 0 {
        ac.speed_kt = Some(m.speed);
    }
    if m.track_type != downlink::TT_INVALID {
        ac.heading_deg = Some(m.track as f32);
    }
    if m.vert_rate != 0 {
        ac.vrate_fpm = Some(m.vert_rate as i32);
    }
    ac.ground = m.airground_state == downlink::AG_GROUND;
    ac.nic = m.nic;
    ac.tisb = m.address_qualifier == 2 || m.address_qualifier == 3;
    if m.has_ms != 0 {
        ac.category = display::emitter_category_name(m.emitter_category).to_owned();
    }
    ac
}

/// Decodes a frame that passed its Reed-Solomon check (C++ `uatDecodeFrame`).
pub fn decode_frame(raw: &RawFrame) -> Decoded {
    let mut out = Decoded {
        kind: Kind::Other,
        summary: String::new(),
        text: String::new(),
        hex: hex(&raw.data),
        ac: None,
        products: Vec::new(),
        nexrad: Vec::new(),
        overlays: Vec::new(),
        station: None,
    };
    let f = &raw.data;
    if raw.uplink {
        let m = uplink::decode_uplink(f);
        let app = display::slice(f, 8, uplink::APP_DATA);
        out.text = display::display_uplink(&m, app);
        out.station = Some((m.lat, m.lon, m.slot_id, m.tisb_site_id));
        if m.app_data_valid == 0 {
            out.summary = "UAT uplink (no application data)".into();
            return out;
        }
        for fr in &m.info[..m.num_info_frames as usize] {
            if fr.is_fisb == 0 {
                continue;
            }
            let id = fr.fisb.product_id;
            let data = display::slice(app, fr.fisb.data_off as usize, fr.fisb.length as usize);
            if id == 63 || id == 64 {
                fisb::nexrad_decode(id, data, &mut out.nexrad);
            }
            let mut text = fisb::payload_text(id, data);
            if (8..=16).contains(&id)
                && let Some(t) = fisb::twgo_decode(id, data, &mut out.overlays)
            {
                text = t;
            }
            out.products.push((id, fisb::product_name(id), text));
        }
        if let Some((_, name, text)) = out.products.first() {
            out.kind = Kind::Fisb;
            out.summary = name.clone();
            if !text.is_empty() {
                out.summary.push_str(": ");
                out.summary.extend(text.chars().take(120));
            }
        } else {
            out.summary = "UAT uplink application data".into();
        }
        return out;
    }
    let Some(&f0) = f.first() else {
        out.summary = "UAT empty frame".into();
        return out;
    };
    let mdb_type = (f0 >> 3) & 0x1f;
    if mdb_type <= 10 {
        let m = downlink::decode_adsb(f, &MATH);
        out.text = display::display_adsb(&m);
        let ac = aircraft_of(&m);
        let who = if ac.tisb { "TIS-B" } else { "UAT ADS-B" };
        out.kind = if ac.tisb { Kind::Tisb } else { Kind::Adsb };
        out.summary = match (ac.pos, ac.alt_ft) {
            (Some((la, lo)), Some(a)) => format!("{who} {:06X} {la:.4} {lo:.4} {a} ft", ac.icao),
            _ if !ac.callsign.is_empty() => format!("{who} {:06X} {}", ac.icao, ac.callsign),
            _ => format!("{who} {:06X} type {mdb_type}", ac.icao),
        };
        out.ac = Some(ac);
        return out;
    }
    out.summary = format!(
        "UAT MDB type {mdb_type} ({} frame)",
        if f.len() <= demod::SHORT_DATA {
            "short"
        } else {
            "long"
        }
    );
    out
}

impl Default for UatRx {
    fn default() -> Self {
        UatRx::new(demod::WORK_RATE)
    }
}

impl UatRx {
    pub fn new(fs: f64) -> UatRx {
        UatRx {
            demod: Demod::new(fs),
            frames: Vec::new(),
            buf: Vec::new(),
            aircraft: BTreeMap::new(),
            log: VecDeque::new(),
            fisb: VecDeque::new(),
            nexrad: BTreeMap::new(),
            overlays: VecDeque::new(),
            stations: Vec::new(),
            expiry: 60.0,
            good: 0,
            last_good: -1e9,
            snr: None,
            level: -120.0,
            next_report: 0.0,
            decodes: 0,
        }
    }
    pub fn aircraft(&self) -> &BTreeMap<u32, Aircraft> {
        &self.aircraft
    }
    pub fn good(&self) -> u64 {
        self.good
    }
    pub fn demod_mut(&mut self) -> &mut Demod {
        &mut self.demod
    }
    pub fn nexrad_blocks(&self) -> usize {
        self.nexrad.len()
    }
    pub fn products(&self) -> Vec<(String, String)> {
        self.fisb
            .iter()
            .map(|f| (f.1.clone(), f.2.clone()))
            .collect()
    }

    pub(super) fn apply(&mut self, raw: &RawFrame, out: &mut RxOutput) {
        let d = decode_frame(raw);
        let t = raw.time_sec;
        self.good += 1;
        self.last_good = t;
        let s = raw.level_db - self.demod.noise_db;
        self.snr = Some(match self.snr {
            None => s,
            Some(o) => 0.9 * o + 0.1 * s,
        });
        let kind = match d.kind {
            Kind::Adsb => "ADS-B",
            Kind::Tisb => "TIS-B",
            Kind::Fisb => "FIS-B",
            Kind::Other => "UAT",
        };
        let mut dec = Decode::new(crate::UAT, d.summary.clone())
            .field("kind", kind)
            .field("frame", if raw.uplink { "uplink" } else { "downlink" })
            .field("hex", d.hex.clone())
            .field("rs_errors", raw.rs_errors.to_string())
            .field("level_db", format!("{:.1}", raw.level_db));
        let mut address = String::new();
        if let Some(ac) = &d.ac {
            address = format!("{:06X}", ac.icao);
            dec = dec.field("address", address.clone());
            if !ac.callsign.is_empty() {
                dec = dec.field("callsign", ac.callsign.clone());
            }
            if let Some(q) = ac.squawk {
                dec = dec.field("squawk", format!("{q:04}"));
            }
            if let Some(a) = ac.alt_ft {
                dec = dec.field("altitude_ft", a.to_string());
            }
            if let Some(a) = ac.geo_alt_ft {
                dec = dec.field("geo_altitude_ft", a.to_string());
            }
            if let Some(v) = ac.speed_kt {
                dec = dec.field("speed_kt", v.to_string());
            }
            if let Some(h) = ac.heading_deg {
                dec = dec.field("track_deg", format!("{h:.0}"));
            }
            if let Some(v) = ac.vrate_fpm {
                dec = dec.field("vertical_rate_fpm", v.to_string());
            }
            if let Some((la, lo)) = ac.pos {
                dec = dec.at(la, lo);
            }
            self.track(ac, raw.level_db, t);
        }
        if let Some((la, lo, slot, site)) = d.station {
            dec = dec
                .field("slot", slot.to_string())
                .field("tisb_site", site.to_string());
            if d.kind == Kind::Fisb || la != 0.0 || lo != 0.0 {
                dec = dec.at(la, lo);
            }
            self.station(la, lo, slot, site, t);
        }
        for (id, name, text) in &d.products {
            dec = dec.field(format!("product_{id}"), text.clone());
            self.fisb.push_back((t, name.clone(), text.clone()));
            if self.fisb.len() > MAX_FISB {
                self.fisb.pop_front();
            }
        }
        for b in d.nexrad {
            self.nexrad.insert((b.product, b.block), (t, b));
        }
        while self.nexrad.len() > MAX_NEXRAD {
            let oldest = self
                .nexrad
                .iter()
                .min_by(|a, b| a.1.0.total_cmp(&b.1.0))
                .map(|(k, _)| *k);
            match oldest {
                Some(k) => {
                    self.nexrad.remove(&k);
                }
                None => break,
            }
        }
        for o in d.overlays {
            self.overlays.push_back(o);
            if self.overlays.len() > MAX_FISB {
                self.overlays.pop_front();
            }
        }
        dec = dec.field("text", d.text);
        self.log.push_front(LogRow {
            time: t,
            kind,
            address,
            summary: d.summary,
            level: raw.level_db,
        });
        self.log.truncate(MAX_LOG);
        self.decodes += 1;
        out.decodes.push(dec);
    }

    pub(super) fn track(&mut self, d: &Aircraft, level: f32, t: f64) {
        if !self.aircraft.contains_key(&d.icao) && self.aircraft.len() >= MAX_AIRCRAFT {
            return;
        }
        let ac = self.aircraft.entry(d.icao).or_insert_with(|| Aircraft {
            icao: d.icao,
            ..Default::default()
        });
        if !d.callsign.is_empty() {
            ac.callsign = d.callsign.clone();
        }
        if !d.category.is_empty() {
            ac.category = d.category.clone();
        }
        ac.squawk = d.squawk.or(ac.squawk);
        ac.alt_ft = d.alt_ft.or(ac.alt_ft);
        ac.geo_alt_ft = d.geo_alt_ft.or(ac.geo_alt_ft);
        ac.pos = d.pos.or(ac.pos);
        ac.speed_kt = d.speed_kt.or(ac.speed_kt);
        ac.heading_deg = d.heading_deg.or(ac.heading_deg);
        ac.vrate_fpm = d.vrate_fpm.or(ac.vrate_fpm);
        ac.ground = d.ground;
        ac.tisb = d.tisb;
        ac.nic = d.nic;
        ac.messages += 1;
        ac.level_db = level;
        ac.last = t;
    }

    pub(super) fn station(&mut self, lat: f64, lon: f64, slot: u8, site: u8, t: f64) {
        if let Some(s) = self
            .stations
            .iter_mut()
            .find(|s| (s.lat - lat).abs() < 1e-3 && (s.lon - lon).abs() < 1e-3 && s.slot == slot)
        {
            s.frames += 1;
            s.last = t;
            s.site = site;
            return;
        }
        if self.stations.len() >= MAX_STATIONS {
            self.stations.remove(0);
        }
        self.stations.push(Station {
            lat,
            lon,
            slot,
            site,
            frames: 1,
            last: t,
        });
    }

    pub(super) fn tick(&mut self, now: f64) {
        let e = self.expiry;
        self.aircraft.retain(|_, a| now - a.last <= e);
        self.nexrad.retain(|_, b| now - b.0 <= NEXRAD_KEEP_SEC);
    }

    pub(super) fn report(&self, now: f64, out: &mut RxOutput) {
        let opt = |v: Option<String>| v.unwrap_or_default();
        let mut rows: Vec<&Aircraft> = self.aircraft.values().collect();
        rows.sort_by(|a, b| b.last.total_cmp(&a.last));
        out.tables.push(TableOut {
            key: "aircraft".into(),
            title: "Aircraft".into(),
            columns: [
                "address",
                "callsign",
                "squawk",
                "altitude ft",
                "position",
                "speed kt",
                "track",
                "v/s fpm",
                "kind",
                "category",
                "messages",
                "level dB",
                "age s",
            ]
            .iter()
            .map(|s| (*s).to_owned())
            .collect(),
            rows: rows
                .iter()
                .map(|a| {
                    vec![
                        format!("{:06X}", a.icao),
                        a.callsign.clone(),
                        opt(a.squawk.map(|q| format!("{q:04}"))),
                        opt(a.alt_ft.or(a.geo_alt_ft).map(|v| v.to_string())),
                        opt(a.pos.map(|(la, lo)| format!("{la:.4} {lo:.4}"))),
                        opt(a.speed_kt.map(|v| v.to_string())),
                        opt(a.heading_deg.map(|v| format!("{v:.0}"))),
                        opt(a.vrate_fpm.map(|v| v.to_string())),
                        if a.tisb {
                            "TIS-B".into()
                        } else if a.ground {
                            "ADS-B ground".into()
                        } else {
                            "ADS-B".into()
                        },
                        a.category.clone(),
                        a.messages.to_string(),
                        format!("{:.1}", a.level_db),
                        format!("{:.0}", now - a.last),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "stations".into(),
            title: "Ground stations".into(),
            columns: ["position", "slot", "TIS-B site", "frames", "age s"]
                .iter()
                .map(|s| (*s).to_owned())
                .collect(),
            rows: self
                .stations
                .iter()
                .map(|s| {
                    vec![
                        format!("{:.4} {:.4}", s.lat, s.lon),
                        s.slot.to_string(),
                        s.site.to_string(),
                        s.frames.to_string(),
                        format!("{:.0}", now - s.last),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "fisb".into(),
            title: "FIS-B products".into(),
            columns: vec!["time s".into(), "product".into(), "text".into()],
            rows: self
                .fisb
                .iter()
                .rev()
                .map(|(t, n, x)| vec![format!("{t:.1}"), n.clone(), x.clone()])
                .collect(),
        });
        out.tables.push(TableOut {
            key: "nexrad".into(),
            title: "NEXRAD blocks".into(),
            columns: [
                "product",
                "block",
                "north west corner",
                "size",
                "highest level",
            ]
            .iter()
            .map(|s| (*s).to_owned())
            .collect(),
            rows: self
                .nexrad
                .values()
                .take(500)
                .map(|(_, b)| {
                    let lon = if b.lon_west > 180.0 {
                        b.lon_west - 360.0
                    } else {
                        b.lon_west
                    };
                    vec![
                        b.product.to_string(),
                        b.block.to_string(),
                        format!("{:.4} {:.4}", b.lat_north, lon),
                        format!("{:.3} x {:.3} deg", b.lat_size, b.lon_size),
                        b.bins.iter().max().copied().unwrap_or(0).to_string(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "frames".into(),
            title: "Frames".into(),
            columns: ["time s", "kind", "address", "summary", "level dB"]
                .iter()
                .map(|s| (*s).to_owned())
                .collect(),
            rows: self
                .log
                .iter()
                .map(|r| {
                    vec![
                        format!("{:.3}", r.time),
                        r.kind.to_owned(),
                        r.address.clone(),
                        r.summary.clone(),
                        format!("{:.1}", r.level),
                    ]
                })
                .collect(),
        });
    }
}
