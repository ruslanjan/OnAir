// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Inmarsat-C TDM packets (port of inmc_pkt.cpp and inmc_egc.cpp): a decoded 640-byte frame -> bulletin board, signalling
// channel and EGC (SafetyNET / FleetNET) messages assembled across packets and frames, with the NAVAREA / METAREA, subject and
// warning number read from the text; and the builders of the test signal. The EGC address bytes are shown as hex, not decoded
// (their layout is not in a public specification).

use super::*;

pub fn sat_name(sat: i32) -> &'static str {
    match sat {
        0 => "Atlantic Ocean Region West (AOR-W)",
        1 => "Atlantic Ocean Region East (AOR-E)",
        2 => "Pacific Ocean Region (POR)",
        3 => "Indian Ocean Region (IOR)",
        9 => "All ocean regions of the station",
        _ => "Unknown",
    }
}

pub fn les_name(sat: i32, les: i32) -> &'static str {
    match les + sat * 100 {
        1 | 101 | 201 | 301 => "Vizada-Telenor, USA",
        2 | 102 | 302 => "Stratos Global (Burum-2), Netherlands",
        202 => "Stratos Global (Auckland), New Zealand",
        3 | 103 | 203 | 303 => "KDDI, Japan",
        4 | 104 | 204 | 304 => "Vizada-Telenor, Norway",
        44 | 144 | 244 | 344 => "NCS",
        105 | 335 => "Telecom Italia",
        305 | 120 => "OTESTAT, Greece",
        306 => "VSNL, India",
        110 | 310 => "Turk Telecom, Turkey",
        211 | 311 => "Beijing MCN, China",
        12 | 112 | 212 | 312 => "Stratos Global (Burum), Netherlands",
        114 => "Embratel, Brazil",
        116 | 316 => "Telekomunikacja Polska, Poland",
        117 | 217 | 317 => "Morsviazsputnik, Russia",
        21 | 121 | 221 | 321 => "Vizada (FT), France",
        127 | 327 => "Bezeq, Israel",
        210 | 328 => "Singapore Telecom, Singapore",
        330 => "VISHIPEL, Vietnam",
        _ => "",
    }
}

pub fn service_name(code: u8) -> &'static str {
    match code {
        0x00 => "System, all ships (general call)",
        0x02 => "FleetNET, group call",
        0x04 => "SafetyNET, warning to a rectangular area",
        0x11 => "System, Inmarsat system message",
        0x13 => "SafetyNET, coastal warning",
        0x14 => "SafetyNET, shore-to-ship distress alert to a circular area",
        0x23 => "System, EGC system message",
        0x24 => "SafetyNET, warning to a circular area",
        0x31 => "SafetyNET, NAVAREA/METAREA warning or forecast",
        0x33 => "System, download group identity",
        0x34 => "SafetyNET, SAR coordination to a rectangular area",
        0x44 => "SafetyNET, SAR coordination to a circular area",
        0x72 => "FleetNET, chart correction service",
        0x73 => "SafetyNET, chart correction service for fixed areas",
        _ => "Unknown service",
    }
}

pub fn priority_name(p: u8) -> &'static str {
    ["Routine", "Safety", "Urgency", "Distress"][(p & 3) as usize]
}

pub fn address_length(code: u8) -> usize {
    match code {
        0x11 | 0x31 => 4,
        0x02 | 0x72 => 5,
        0x13 | 0x23 | 0x33 | 0x73 => 6,
        0x04 | 0x14 | 0x24 | 0x34 | 0x44 => 7,
        _ => 3,
    }
}

pub fn services_text(m: u16) -> String {
    const N: [&str; 16] = [
        "Distress alerting",
        "SafetyNET",
        "Inmarsat-C",
        "Store and forward",
        "Half duplex",
        "Full duplex",
        "Closed network",
        "FleetNET",
        "Prefix SF",
        "Land mobile alerting",
        "Aero-C",
        "ITA2",
        "Data",
        "Basic X.400",
        "Enhanced X.400",
        "Low power CMES",
    ];
    (0..16)
        .filter(|i| m & (0x8000 >> i) != 0)
        .map(|i| N[i])
        .collect::<Vec<_>>()
        .join(", ")
}

pub fn frame_time_text(f: u32) -> String {
    let s = f as f64 * FRAME_SECONDS;
    format!(
        "{}:{:02}:{:04.1}",
        (s / 3600.0) as u32,
        ((s % 3600.0) / 60.0) as u32,
        s % 60.0
    )
}

pub fn ita2_to_text(codes: &[u8]) -> String {
    let mut s = String::new();
    let mut fig = false;
    for &c in codes {
        let c = c & 31;
        match c {
            0x1f => fig = false,
            0x1b => fig = true,
            _ => {
                let ch = if fig {
                    FIGS[c as usize]
                } else {
                    LTRS[c as usize]
                };
                if ch != 0 && ch != b'\r' {
                    s.push(ch as char);
                }
            }
        }
    }
    s
}

pub fn text_to_ita2(text: &str) -> Vec<u8> {
    let mut o = Vec::new();
    let (mut fig, mut known) = (false, false);
    for c in text.bytes() {
        let c = c.to_ascii_uppercase();
        let (code, f) = match (1..32).find(|&i| LTRS[i] == c) {
            Some(i) => (i, false),
            None => match (1..32).find(|&i| FIGS[i] == c) {
                Some(i) => (i, true),
                None => continue,
            },
        };
        let shared = c == b' ' || c == b'\n' || c == b'\r';
        if !shared && (!known || f != fig) {
            o.push(if f { 0x1b } else { 0x1f });
            fig = f;
            known = true;
        }
        o.push(code as u8);
    }
    o
}

pub fn decode_text(pres: u8, b: &[u8]) -> String {
    match pres {
        6 => ita2_to_text(b),
        7 => format!("[binary, {} bytes]", b.len()),
        _ => {
            let mut s = String::new();
            for &c in b {
                let c = c & 0x7f;
                if c == 0x03 {
                    break;
                }
                if c == b'\r' {
                    continue;
                }
                if c == b'\n' || c == b'\t' || c >= 0x20 {
                    s.push(c as char);
                }
            }
            s
        }
    }
}

// ---- EGC classification ----

pub fn roman(n: u32) -> &'static str {
    const R: [&str; 22] = [
        "", "I", "II", "III", "IV", "V", "VI", "VII", "VIII", "IX", "X", "XI", "XII", "XIII",
        "XIV", "XV", "XVI", "XVII", "XVIII", "XIX", "XX", "XXI",
    ];
    R.get(n as usize).copied().unwrap_or("")
}

pub fn area_number(s: &str) -> u32 {
    let s = s.to_ascii_uppercase();
    if s.is_empty() || s.len() > 5 {
        return 0;
    }
    if s.as_bytes()[0].is_ascii_digit() {
        return s
            .parse::<u32>()
            .ok()
            .filter(|v| (1..=21).contains(v))
            .unwrap_or(0);
    }
    (1..=21).find(|&n| roman(n) == s).unwrap_or(0)
}

pub fn classify_egc(service: u8, priority: u8, text: &str) -> EgcInfo {
    let mut r = EgcInfo::default();
    let u: Vec<u8> = text.bytes().map(|c| c.to_ascii_uppercase()).collect();
    let us = String::from_utf8_lossy(&u).into_owned();
    let has = |w: &str| us.contains(w);
    let alnum = |c: u8| c.is_ascii_alphanumeric();
    let mut i = 0;
    while i + 7 <= u.len() && r.area.is_empty() {
        let nav = &u[i..i + 7] == b"NAVAREA";
        let met = &u[i..i + 7] == b"METAREA";
        let whole = (i == 0 || !alnum(u[i - 1])) && (i + 7 >= u.len() || !alnum(u[i + 7]));
        if (nav || met) && whole {
            let mut j = i + 7;
            while j < u.len() && matches!(u[j], b' ' | b'\n' | b'\t') {
                j += 1;
            }
            let mut e = j;
            while e < u.len() && alnum(u[e]) {
                e += 1;
            }
            let n = area_number(&String::from_utf8_lossy(&u[j..e]));
            if n > 0 {
                r.area = if nav {
                    format!("NAVAREA {}", roman(n))
                } else {
                    format!("METAREA {n}")
                };
            }
        }
        i += 1;
    }
    let lim = u.len().min(200);
    let mut i = 0;
    while i < lim && r.ident.is_empty() {
        if !u[i].is_ascii_digit() || (i > 0 && u[i - 1].is_ascii_digit()) {
            i += 1;
            continue;
        }
        let mut e = i;
        while e < lim && u[e].is_ascii_digit() {
            e += 1;
        }
        if e - i <= 4
            && e + 2 < u.len()
            && u[e] == b'/'
            && u[e + 1].is_ascii_digit()
            && u[e + 2].is_ascii_digit()
            && !(e + 3 < u.len() && u[e + 3].is_ascii_digit())
        {
            r.ident = String::from_utf8_lossy(&u[i..e + 3]).into_owned();
        }
        i += 1;
    }
    let relay = priority >= 3
        || has("MAYDAY")
        || (has("DISTRESS") && !has("DISTRESS CALL"))
        || service == 0x14;
    r.subject = if matches!(service, 0x00 | 0x11 | 0x23 | 0x33) {
        ""
    } else if relay {
        "Distress relay"
    } else if service == 0x34
        || service == 0x44
        || has("SEARCH AND RESCUE")
        || has(" SAR ")
        || has("SAR OPERATION")
    {
        "Search and rescue"
    } else if has("FORECAST") || has("WEATHER BULLETIN") || has("SYNOPSIS") || has("OUTLOOK") {
        "Weather forecast"
    } else if has("GALE")
        || has("STORM")
        || has("CYCLONE")
        || has("HURRICANE")
        || has("TYPHOON")
        || has("SEVERE WEATHER")
    {
        "Weather warning"
    } else if has("PIRAT") || has("ARMED ROBBERY") || has("SECURITY") {
        "Security / piracy"
    } else if has("ICE ") || has("ICEBERG") || has("SEA ICE") {
        "Ice report"
    } else if service == 0x13 {
        "Coastal warning"
    } else if service == 0x72 || service == 0x73 {
        "Chart correction"
    } else if service == 0x02 {
        "FleetNET message"
    } else if matches!(service, 0x31 | 0x04 | 0x24)
        || has("NAVAREA")
        || has("HYDROLANT")
        || has("HYDROPAC")
        || has("HYDROARC")
        || has("NAV WARN")
    {
        "Navigational warning"
    } else {
        ""
    }
    .to_string();
    r
}

impl Default for BulletinBoard {
    fn default() -> Self {
        BulletinBoard {
            network_version: 1,
            frame_no: 0,
            signalling_channel: 0,
            count: 0,
            channel_type: 1,
            local: 0,
            sat: 3,
            les: 44,
            status: 0x70,
            services: 0xE001,
            random_interval: 8,
        }
    }
}
