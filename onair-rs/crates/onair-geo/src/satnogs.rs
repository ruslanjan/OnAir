// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SatNOGS DB lists, read only (port of `core/src/net/satnogs.cpp`): the
//! public lists of satellites and transmitters, parsed from the JSON of
//! the SatNOGS DB API (`/api/satellites/`, `/api/transmitters/`), the
//! receiver mode that fits a SatNOGS mode name, and the list filters.
//! Nothing here touches the network: the lists are text (see
//! `satnogs_fetch` for the refresh on the user's click).

use serde_json::Value;
use std::collections::BTreeMap;

/// The largest list file read.
pub const MAX_FILE: usize = 64 << 20;
/// The most entries read from one list.
const MAX_ENTRIES: usize = 100_000;

/// One transmitter.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SatnogsTx {
    pub uuid: String,
    pub sat_name: String,
    pub description: String,
    pub mode: String,
    pub status: String,
    pub service: String,
    pub norad: u64,
    /// Hz; 0 = not listed.
    pub down_hz: f64,
    pub up_hz: f64,
    pub baud: f64,
    /// Alive, and the status is "active" (or not given).
    pub alive: bool,
}

fn array(json: &str) -> Option<Vec<Value>> {
    if json.len() > MAX_FILE {
        return None;
    }
    match serde_json::from_str(json).ok()? {
        Value::Array(a) => Some(a),
        _ => None,
    }
}

fn text(o: &Value, k: &str) -> String {
    o.get(k)
        .and_then(Value::as_str)
        .unwrap_or("")
        .chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .take(500)
        .collect()
}

fn num(o: &Value, k: &str) -> f64 {
    o.get(k)
        .and_then(Value::as_f64)
        .filter(|x| x.is_finite() && *x >= 0.0)
        .unwrap_or(0.0)
}

/// `/api/satellites/`: NORAD number -> name. Empty for text that is not a
/// JSON array.
pub fn parse_satellites(json: &str) -> BTreeMap<u64, String> {
    let mut m = BTreeMap::new();
    for e in array(json).unwrap_or_default().iter().take(MAX_ENTRIES) {
        let (no, name) = (num(e, "norad_cat_id") as u64, text(e, "name"));
        if no > 0 && !name.is_empty() {
            m.insert(no, name);
        }
    }
    m
}

/// `/api/transmitters/`, named from `names` where the NORAD number is
/// known. Entries without a frequency are kept (`down_hz` 0). `None` for
/// text that is not a JSON array.
pub fn parse_transmitters(json: &str, names: &BTreeMap<u64, String>) -> Option<Vec<SatnogsTx>> {
    let a = array(json)?;
    let mut out: Vec<SatnogsTx> = a
        .iter()
        .filter(|e| e.is_object())
        .take(MAX_ENTRIES)
        .map(|e| {
            let norad = num(e, "norad_cat_id") as u64;
            let status = text(e, "status");
            let alive = e.get("alive").and_then(Value::as_bool).unwrap_or(false)
                && (status.is_empty() || status == "active");
            SatnogsTx {
                uuid: text(e, "uuid"),
                sat_name: names
                    .get(&norad)
                    .cloned()
                    .unwrap_or_else(|| format!("NORAD {norad}")),
                description: text(e, "description"),
                mode: text(e, "mode"),
                service: text(e, "service"),
                norad,
                down_hz: num(e, "downlink_low"),
                up_hz: num(e, "uplink_low"),
                baud: num(e, "baud"),
                alive,
                status,
            }
        })
        .collect();
    out.sort_by(|a, b| a.sat_name.cmp(&b.sat_name));
    Some(out)
}

/// The receiver mode (its id) for a SatNOGS mode name; `None` when there
/// is none (then the window only tunes). First match wins.
pub fn mode_for(mode: &str) -> Option<&'static str> {
    const MAP: [(&str, &str); 10] = [
        ("lrpt", "meteor_m_lrpt"),
        ("apt", "noaa_apt"),
        ("afsk", "aprs"),
        ("gmsk", "cubesat_telemetry"),
        ("bpsk", "cubesat_telemetry"),
        ("msk", "cubesat_telemetry"),
        ("gfsk", "cubesat_telemetry"),
        ("fsk", "cubesat_telemetry"),
        ("cw", "cw"),
        ("fm", "nfm"),
    ];
    let m = mode.to_ascii_lowercase();
    MAP.iter().find(|(p, _)| m.contains(p)).map(|e| e.1)
}

/// The filters of the list.
#[derive(Debug, Clone, PartialEq)]
pub struct SatnogsFilter {
    pub alive_only: bool,
    /// MHz; 0 = no limit on that side.
    pub min_mhz: f64,
    pub max_mhz: f64,
    /// Case-insensitive parts of the mode, and of the name or description.
    pub mode_text: String,
    pub text: String,
}

impl Default for SatnogsFilter {
    fn default() -> Self {
        SatnogsFilter {
            alive_only: true,
            min_mhz: 0.0,
            max_mhz: 0.0,
            mode_text: String::new(),
            text: String::new(),
        }
    }
}

impl SatnogsFilter {
    pub fn matches(&self, t: &SatnogsTx) -> bool {
        let mhz = t.down_hz / 1e6;
        let low = |s: &str| s.to_lowercase();
        if (self.alive_only && !t.alive)
            || (self.min_mhz > 0.0 && mhz < self.min_mhz)
            || (self.max_mhz > 0.0 && mhz > self.max_mhz)
        {
            return false;
        }
        if !self.mode_text.is_empty() && !low(&t.mode).contains(&low(&self.mode_text)) {
            return false;
        }
        let q = low(&self.text);
        self.text.is_empty() || low(&t.sat_name).contains(&q) || low(&t.description).contains(&q)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SATS: &str =
        r#"[{"norad_cat_id": 25544, "name": "ISS"}, {"norad_cat_id": 0, "name": "x"}, 5]"#;
    const TXS: &str = r#"[
        {"uuid":"a","description":"Mode V/U FM","alive":true,"status":"active","mode":"FM","norad_cat_id":25544,"downlink_low":437800000,"uplink_low":145990000,"baud":null},
        {"uuid":"b","description":"APRS digi","alive":true,"status":"active","mode":"AFSK1k2","norad_cat_id":25544,"downlink_low":145825000,"baud":1200},
        {"uuid":"c","description":"dead beacon","alive":false,"status":"active","mode":"CW","norad_cat_id":99999,"downlink_low":435100000},
        {"uuid":"d","description":"no frequency","alive":true,"status":"inactive","mode":"BPSK1k2","norad_cat_id":99999,"downlink_low":null},
        "junk"
    ]"#;

    #[test]
    fn lists_parse_and_filter() {
        let names = parse_satellites(SATS);
        assert_eq!(names.len(), 1);
        let tx = parse_transmitters(TXS, &names).unwrap();
        assert_eq!(tx.len(), 4);
        assert_eq!(tx[0].sat_name, "ISS");
        let iss_fm = tx.iter().find(|t| t.uuid == "a").unwrap();
        assert_eq!(
            (iss_fm.down_hz, iss_fm.up_hz, iss_fm.baud, iss_fm.alive),
            (437.8e6, 145.99e6, 0.0, true)
        );
        let d = tx.iter().find(|t| t.uuid == "d").unwrap();
        assert!(!d.alive && d.down_hz == 0.0 && d.sat_name == "NORAD 99999");
        let count = |f: &SatnogsFilter| tx.iter().filter(|t| f.matches(t)).count();
        assert_eq!(count(&SatnogsFilter::default()), 2);
        assert_eq!(
            count(&SatnogsFilter {
                alive_only: false,
                ..Default::default()
            }),
            4
        );
        assert_eq!(
            count(&SatnogsFilter {
                min_mhz: 400.0,
                ..Default::default()
            }),
            1
        );
        assert_eq!(
            count(&SatnogsFilter {
                max_mhz: 146.0,
                ..Default::default()
            }),
            1
        );
        assert_eq!(
            count(&SatnogsFilter {
                mode_text: "afsk".into(),
                ..Default::default()
            }),
            1
        );
        assert_eq!(
            count(&SatnogsFilter {
                text: "iss".into(),
                ..Default::default()
            }),
            2
        );
        assert_eq!(
            count(&SatnogsFilter {
                text: "aprs".into(),
                ..Default::default()
            }),
            1
        );
        assert!(parse_transmitters("{}", &names).is_none());
        assert!(parse_transmitters("not json", &names).is_none());
        assert!(parse_satellites("[").is_empty());
    }

    #[test]
    fn modes_map() {
        assert_eq!(mode_for("AFSK1k2"), Some("aprs"));
        assert_eq!(mode_for("GFSK9k6"), Some("cubesat_telemetry"));
        assert_eq!(mode_for("FSK1k2"), Some("cubesat_telemetry"));
        assert_eq!(mode_for("LRPT"), Some("meteor_m_lrpt"));
        assert_eq!(mode_for("APT"), Some("noaa_apt"));
        assert_eq!(mode_for("FM"), Some("nfm"));
        assert_eq!(mode_for("CW"), Some("cw"));
        for none in ["SSTV", "LoRa", "USB", ""] {
            assert_eq!(mode_for(none), None, "{none}");
        }
    }
}
