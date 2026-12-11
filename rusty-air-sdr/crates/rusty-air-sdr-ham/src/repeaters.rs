// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Repeater lists: a CSV file the user has (any column order: frequency,
//! latitude / longitude or locator, call, place, mode, DMR colour code) or
//! an Open Repeater JSON answer, and the nearest repeaters of a mode. Port
//! of `core/src/ease/repeaters.cpp`.

use crate::band::{from_maidenhead, great_circle};
use crate::util::{atof, atoi};

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Repeater {
    /// The output frequency, MHz.
    pub mhz: f64,
    pub lat: f64,
    pub lon: f64,
    pub call: String,
    pub place: String,
    pub mode: String,
    pub colour_code: Option<u8>,
}

fn split_csv(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut q = false;
    let mut it = line.chars().peekable();
    while let Some(c) = it.next() {
        if q {
            if c == '"' {
                if it.peek() == Some(&'"') {
                    cur.push('"');
                    it.next();
                } else {
                    q = false;
                }
            } else {
                cur.push(c);
            }
        } else if c == '"' {
            q = true;
        } else if c == ',' || c == ';' || c == '\t' {
            out.push(std::mem::take(&mut cur));
        } else {
            cur.push(c);
        }
    }
    out.push(cur);
    out
}

/// Repeaters from a CSV text; also the count of rows skipped.
pub fn parse_csv(text: &str) -> Result<(Vec<Repeater>, usize), String> {
    let mut out = Vec::new();
    let mut skipped = 0;
    let mut cols: Option<[Option<usize>; 8]> = None;
    for line in text.lines() {
        let line = line.strip_suffix('\r').unwrap_or(line);
        if line.trim().is_empty() {
            continue;
        }
        let Some(c) = cols else {
            let line = line.strip_prefix('\u{feff}').unwrap_or(line);
            let h: Vec<String> = split_csv(line)
                .iter()
                .map(|s| s.trim().to_lowercase())
                .collect();
            let find = |names: &[&str]| names.iter().find_map(|n| h.iter().position(|x| x == n));
            let cf = find(&[
                "output freq",
                "output frequency",
                "output",
                "frequency",
                "freq",
                "rx",
                "rx freq",
                "tx freq",
            ]);
            let cla = find(&["latitude", "lat"]);
            let clo = find(&["longitude", "long", "lon", "lng"]);
            let cloc = find(&["locator", "maidenhead", "grid", "qth locator"]);
            if cf.is_none() || ((cla.is_none() || clo.is_none()) && cloc.is_none()) {
                return Err("the file needs a frequency column and latitude and longitude (or a locator) columns".into());
            }
            cols = Some([
                cf,
                cla,
                clo,
                cloc,
                find(&["callsign", "call", "call sign"]),
                find(&["nearest city", "city", "location", "name", "site"]),
                find(&["mode", "modes", "digital mode", "type"]),
                find(&["color code", "colour code", "colorcode", "cc", "color_code"]),
            ]);
            continue;
        };
        let cells = split_csv(line);
        let cell = |i: Option<usize>| {
            i.and_then(|i| cells.get(i))
                .map(|s| s.trim().to_owned())
                .unwrap_or_default()
        };
        let [cf, cla, clo, cloc, ccall, cwhere, cmode, ccc] = c;
        let mut r = Repeater {
            mhz: atof(&cell(cf)),
            ..Repeater::default()
        };
        if r.mhz > 1e5 {
            r.mhz /= 1e6;
        } else if r.mhz > 3000.0 {
            r.mhz /= 1e3;
        }
        let mut pos_ok = false;
        if cla.is_some() && clo.is_some() && !cell(cla).is_empty() && !cell(clo).is_empty() {
            r.lat = atof(&cell(cla));
            r.lon = atof(&cell(clo));
            pos_ok = r.lat.abs() <= 90.0 && r.lon.abs() <= 180.0 && (r.lat != 0.0 || r.lon != 0.0);
        }
        if !pos_ok && let Some((la, lo)) = from_maidenhead(&cell(cloc)) {
            r.lat = la;
            r.lon = lo;
            pos_ok = true;
        }
        if !(1.0..=6000.0).contains(&r.mhz) || !pos_ok {
            skipped += 1;
            continue;
        }
        r.call = cell(ccall);
        r.place = cell(cwhere);
        r.mode = cell(cmode);
        let cc = cell(ccc);
        if !cc.is_empty() {
            let v = atoi(&cc);
            if (0..=15).contains(&v) {
                r.colour_code = Some(v as u8);
            }
        }
        out.push(r);
    }
    if cols.is_none() {
        return Err("the file is empty".into());
    }
    Ok((out, skipped))
}

/// An empty mode column matches every mode. Modes: "FM" (analogue), "DMR", "D-STAR", "Fusion", "M17".
pub fn matches_mode(r: &Repeater, mode: &str) -> bool {
    if r.mode.is_empty() || mode.is_empty() {
        return true;
    }
    let m: String = r
        .mode
        .to_lowercase()
        .chars()
        .filter(|c| c.is_alphanumeric())
        .collect();
    match mode {
        "DMR" => m.contains("dmr") || m.contains("mototrbo"),
        "D-STAR" => m.contains("dstar"),
        "Fusion" => m.contains("fusion") || m.contains("ysf") || m.contains("c4fm"),
        "M17" => m.contains("m17"),
        "FM" => m.contains("fm") || m.contains("analog"),
        _ => false,
    }
}

/// The nearest repeaters of a mode, nearest first: (repeater, km, bearing).
pub fn nearest<'a>(
    list: &'a [Repeater],
    mode: &str,
    lat: f64,
    lon: f64,
    max: usize,
    max_km: f64,
) -> Vec<(&'a Repeater, f64, f64)> {
    let mut out: Vec<(&Repeater, f64, f64)> = list
        .iter()
        .filter(|r| matches_mode(r, mode))
        .map(|r| {
            let (km, br) = great_circle(lat, lon, r.lat, r.lon);
            (r, km, br)
        })
        .filter(|x| x.1 <= max_km)
        .collect();
    out.sort_by(|a, b| a.1.total_cmp(&b.1));
    out.truncate(max);
    out
}

/// The Open Repeater search address (the panel fetches it only when the user allows it).
pub fn open_repeater_url(lat: f64, lon: f64, radius_km: f64, page: u32, limit: u32) -> String {
    format!(
        "https://www.openrepeater.org/api/v1/search?lat={lat:.4}&lng={lon:.4}&radius={radius_km:.0}&page={}&limit={}",
        page.max(1),
        limit.max(1)
    )
}

/// Repeaters from an Open Repeater answer (an array, or an object with
/// "data", "repeaters", "results" or "items").
pub fn parse_open_repeater_json(text: &str) -> Result<(Vec<Repeater>, usize), String> {
    use serde_json::Value;
    let root: Value =
        serde_json::from_str(text).map_err(|_| "the answer is not JSON".to_owned())?;
    let arr = match &root {
        Value::Array(a) => a,
        Value::Object(o) => match ["data", "repeaters", "results", "items"]
            .iter()
            .find_map(|k| o.get(*k).and_then(Value::as_array))
        {
            Some(a) => a,
            None => {
                let m = o
                    .get("error")
                    .or_else(|| o.get("message"))
                    .and_then(Value::as_str);
                return Err(m
                    .unwrap_or("the answer has no list of repeaters")
                    .to_owned());
            }
        },
        _ => return Err("the answer has no list of repeaters".into()),
    };
    let num = |e: &Value, a: &str, b: &str| -> Option<f64> {
        let v = e.get(a).or_else(|| e.get(b))?;
        match v {
            Value::Number(n) => n.as_f64(),
            Value::String(s) => s.trim().parse().ok(),
            _ => None,
        }
        .filter(|x: &f64| x.is_finite())
    };
    let text = |e: &Value, a: &str, b: &str| -> String {
        e.get(a)
            .or_else(|| e.get(b))
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_owned()
    };
    let mut out = Vec::new();
    let mut skipped = 0;
    for e in arr {
        let (Some(mut f), Some(la), Some(lo)) = (
            num(e, "frequency", "freq"),
            num(e, "lat", "latitude"),
            num(e, "lng", "lon"),
        ) else {
            skipped += 1;
            continue;
        };
        if f > 1e6 {
            f /= 1e6;
        } else if f > 1e4 {
            f /= 1e3;
        }
        if !(0.1..=100_000.0).contains(&f)
            || la.abs() > 90.0
            || lo.abs() > 180.0
            || (la == 0.0 && lo == 0.0)
        {
            skipped += 1;
            continue;
        }
        out.push(Repeater {
            mhz: f,
            lat: la,
            lon: lo,
            call: text(e, "callsign", "call"),
            place: text(e, "city", "location"),
            mode: text(e, "mode", "mode"),
            colour_code: None,
        });
    }
    Ok((out, skipped))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csv() {
        let t = "\u{feff}Callsign;Output Freq;Latitude;Longitude;Mode;Nearest City;Color Code\r\n\
                 LY0VI;145.6625;54.68;25.28;DMR;Vilnius;1\n\
                 LY0KA;439012500;54.90;23.90;\"FM, DMR\";\"Kaunas, \"\"centre\"\"\";16\n\
                 bad;0.5;54;25;;;\n\
                 LY0XX;145.6;;;;;\n";
        let (v, skipped) = parse_csv(t).unwrap();
        assert_eq!(v.len(), 2);
        assert_eq!(skipped, 2);
        assert!(
            (v[1].mhz - 439.0125).abs() < 1e-9
                && v[1].place == "Kaunas, \"centre\""
                && v[1].colour_code.is_none()
        );
        assert_eq!(v[0].colour_code, Some(1));
        let n = nearest(&v, "DMR", 54.7, 25.3, 5, 500.0);
        assert_eq!(n[0].0.call, "LY0VI");
        assert!(n[0].1 < 5.0);
        assert_eq!(nearest(&v, "D-STAR", 54.7, 25.3, 5, 500.0).len(), 0);
        assert_eq!(nearest(&v, "DMR", 54.7, 25.3, 1, 500.0).len(), 1);
        let (g, _) = parse_csv("freq,grid,call\n145.5,KO24,X\n").unwrap();
        assert!((g[0].lat - 54.5).abs() < 1e-9);
        assert!(parse_csv("").is_err());
        assert!(parse_csv("a,b\n1,2\n").is_err());
    }

    #[test]
    fn open_repeater() {
        let j = r#"{"data":[{"callsign":"W1AW","frequency":"146940000","lat":41.7,"lng":-72.7,"city":"Newington","mode":"FM"},
                             {"frequency":145.0,"lat":0,"lng":0},{"x":1}]}"#;
        let (v, sk) = parse_open_repeater_json(j).unwrap();
        assert_eq!((v.len(), sk), (1, 2));
        assert!((v[0].mhz - 146.94).abs() < 1e-9 && v[0].place == "Newington");
        assert_eq!(
            parse_open_repeater_json(r#"{"error":"rate limit"}"#).unwrap_err(),
            "rate limit"
        );
        assert!(parse_open_repeater_json("nope").is_err());
        assert!(open_repeater_url(54.0, 25.0, 50.0, 0, 0).contains("page=1&limit=1"));
    }
}
