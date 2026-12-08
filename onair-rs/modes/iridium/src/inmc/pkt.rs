// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat-C TDM packets (port of inmc_pkt.cpp and inmc_egc.cpp): a decoded 640-byte frame -> bulletin board, signalling
//! channel and EGC (SafetyNET / FleetNET) messages assembled across packets and frames, with the NAVAREA / METAREA, subject and
//! warning number read from the text; and the builders of the test signal. The EGC address bytes are shown as hex, not decoded
//! (their layout is not in a public specification).

use super::code::{FRAME_BYTES, FRAME_SECONDS, packet_check_ok, packet_check_set};
use std::collections::BTreeMap;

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

const LTRS: [u8; 32] = [
    0, b'E', b'\n', b'A', b' ', b'S', b'I', b'U', b'\r', b'D', b'R', b'J', b'N', b'F', b'C', b'K',
    b'T', b'Z', b'L', b'W', b'H', b'Y', b'P', b'Q', b'O', b'B', b'G', 0, b'M', b'X', b'V', 0,
];
const FIGS: [u8; 32] = [
    0, b'3', b'\n', b'-', b' ', b'\'', b'8', b'7', b'\r', 0, b'4', 0, b',', b'!', b':', b'(', b'5',
    b'+', b')', b'2', b'$', b'6', b'0', b'1', b'9', b'?', b'&', 0, b'.', b'/', b';', 0,
];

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

#[derive(Clone, Debug, Default, PartialEq)]
pub struct EgcInfo {
    pub area: String,
    pub subject: String,
    pub ident: String,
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

// ---- builders ----

#[derive(Clone, Debug)]
pub struct BulletinBoard {
    pub network_version: u8,
    pub frame_no: u16,
    pub signalling_channel: u8,
    pub count: u8,
    pub channel_type: u8,
    pub local: u8,
    pub sat: u8,
    pub les: u8,
    pub status: u8,
    pub services: u16,
    pub random_interval: u8,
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

pub fn build_bulletin_board(b: &BulletinBoard) -> Vec<u8> {
    let mut p = vec![0u8; 14];
    p[0] = 0x7d;
    p[1] = b.network_version;
    p[2..4].copy_from_slice(&b.frame_no.to_be_bytes());
    p[4] = b.signalling_channel << 2;
    p[5] = ((b.count / 2) & 15) << 4;
    p[6] = (b.channel_type << 5) | ((b.local & 7) << 2);
    p[7] = (b.sat << 6) | (b.les & 63);
    p[8] = b.status;
    p[9..11].copy_from_slice(&b.services.to_be_bytes());
    p[11] = b.random_interval;
    packet_check_set(&mut p);
    p
}

pub fn build_signalling(sv: u8, uplink_mhz: f64, slots: &[u8; 28]) -> Vec<u8> {
    let mut p = vec![0u8; 13];
    p[0] = 0x6c;
    p[1] = sv;
    let ch = ((uplink_mhz - 1626.5) / 0.0025).round() as i32 + 6000;
    p[2] = (ch >> 8) as u8;
    p[3] = ch as u8;
    for (i, &s) in slots.iter().enumerate() {
        p[4 + i / 4] |= (s & 3) << (6 - 2 * (i % 4));
    }
    packet_check_set(&mut p);
    p
}

#[derive(Clone, Debug)]
pub struct EgcPacket {
    pub desc: u8,
    pub service: u8,
    pub continuation: bool,
    pub priority: u8,
    pub repetition: u8,
    pub msg_id: u16,
    pub packet_no: u8,
    pub presentation: u8,
    pub address: Vec<u8>,
    pub payload: Vec<u8>,
}

pub fn build_egc(e: &EgcPacket) -> Vec<u8> {
    let al = address_length(e.service);
    let len = 8 + al + e.payload.len() + 2;
    let mut p = vec![0u8; len];
    p[0] = e.desc;
    p[1] = (len - 2) as u8;
    p[2] = e.service;
    p[3] = if e.continuation { 0x80 } else { 0 } | ((e.priority & 3) << 5) | (e.repetition & 31);
    p[4..6].copy_from_slice(&e.msg_id.to_be_bytes());
    p[6] = e.packet_no;
    p[7] = e.presentation;
    let na = al.min(e.address.len());
    p[8..8 + na].copy_from_slice(&e.address[..na]);
    p[8 + al..8 + al + e.payload.len()].copy_from_slice(&e.payload);
    packet_check_set(&mut p);
    p
}

// ---- parser ----

#[derive(Clone, Debug, Default)]
pub struct NcsInfo {
    pub valid: bool,
    pub network_version: u8,
    pub frame_no: u32,
    pub signalling_channel: u8,
    pub channel_type: u8,
    pub channel_type_name: &'static str,
    pub sat: i32,
    pub les_id: i32,
    pub status_text: String,
    pub services: u16,
    pub signalling_uplink_mhz: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Message {
    pub id: u16,
    pub service: u8,
    pub priority: u8,
    pub repetition: u8,
    pub presentation: u8,
    pub area_hex: String,
    pub sat: i32,
    pub les_id: i32,
    pub packets: usize,
    pub complete: bool,
    pub seen: u32,
    pub frame_no: u32,
    pub text: String,
    pub info: EgcInfo,
}

struct Slot {
    msg: Message,
    parts: BTreeMap<u32, Vec<u8>>,
    last_key: Option<u32>,
    pass_keys: Vec<u32>,
    counted: bool,
    order: u64,
    /// the decode of this broadcast went out
    reported: bool,
}

pub const MAX_SLOTS: usize = 150;

#[derive(Default)]
pub struct FrameParser {
    pub ncs: NcsInfo,
    slots: Vec<Slot>,
    pub pkt_ok: BTreeMap<u8, u64>,
    pub pkt_bad: BTreeMap<u8, u64>,
    pub packets_ok: u64,
    pub packets_bad: u64,
    pub message_count: u64,
    mfp: Vec<u8>,
    mfp_total: usize,
    cur_frame: u32,
    order: u64,
}

fn packet_length(f: &[u8], pos: usize, end: usize) -> Option<usize> {
    let d = f[pos];
    if d >> 7 == 0 {
        Some((d & 0x0f) as usize + 1)
    } else if d >> 6 == 2 && pos + 1 < end {
        Some(f[pos + 1] as usize + 2)
    } else {
        None
    }
}

impl FrameParser {
    pub fn reset(&mut self) {
        *self = FrameParser::default();
    }

    /// Parses one decoded frame; messages that became complete come back (one per broadcast). True in .0 when the frame starts
    /// with a good bulletin board.
    pub fn parse_frame(&mut self, f: &[u8]) -> (bool, Vec<Message>) {
        let mut done = Vec::new();
        let mut bb_first = false;
        let end = (FRAME_BYTES - 1).min(f.len());
        let mut pos = 0;
        while pos < end {
            let d = f[pos];
            if d == 0 {
                break;
            }
            let Some(len) = packet_length(f, pos, end).filter(|&l| l >= 3 && pos + l <= end) else {
                self.packets_bad += 1;
                *self.pkt_bad.entry(d).or_insert(0) += 1;
                break;
            };
            let p = &f[pos..pos + len];
            if !packet_check_ok(p) {
                self.packets_bad += 1;
                *self.pkt_bad.entry(d).or_insert(0) += 1;
                pos += len;
                continue;
            }
            self.packets_ok += 1;
            *self.pkt_ok.entry(d).or_insert(0) += 1;
            match d {
                0x7d if len >= 14 => {
                    if pos == 0 {
                        bb_first = true;
                    }
                    let n = &mut self.ncs;
                    n.valid = true;
                    n.network_version = p[1];
                    n.frame_no = u16::from_be_bytes([p[2], p[3]]) as u32;
                    n.signalling_channel = p[4] >> 2;
                    n.channel_type = p[6] >> 5;
                    n.channel_type_name = [
                        "Reserved",
                        "NCS",
                        "LES TDM",
                        "Joint NCS and TDM",
                        "Stand-by NCS",
                    ]
                    .get(n.channel_type as usize)
                    .copied()
                    .unwrap_or("Reserved");
                    n.sat = (p[7] >> 6) as i32;
                    n.les_id = (p[7] & 63) as i32;
                    let sn = [
                        "600 baud",
                        "operational",
                        "in service",
                        "clear",
                        "links open",
                    ];
                    n.status_text = (0..5)
                        .filter(|i| p[8] & (0x80 >> i) != 0)
                        .map(|i| sn[i])
                        .collect::<Vec<_>>()
                        .join(", ");
                    n.services = u16::from_be_bytes([p[9], p[10]]);
                    self.cur_frame = n.frame_no;
                }
                0x6c if len >= 13 => {
                    self.ncs.signalling_uplink_mhz =
                        (u16::from_be_bytes([p[2], p[3]]) as f64 - 6000.0) * 0.0025 + 1626.5;
                }
                0xb1 | 0xb2 if len >= 10 => {
                    if let Some(m) = self.egc(p) {
                        done.push(m);
                    }
                }
                0xbd if len >= 6 => {
                    let inner = p[2];
                    let il = if inner >> 7 == 0 {
                        (inner & 15) as usize + 1
                    } else if inner >> 6 == 2 {
                        p[3] as usize + 2
                    } else {
                        0
                    };
                    self.mfp = p[2..len - 2].to_vec();
                    self.mfp_total = il;
                }
                0xbe if len >= 4 && self.mfp_total > 0 => {
                    self.mfp.extend_from_slice(&p[2..len - 2]);
                    if self.mfp.len() > 4096 {
                        self.mfp.clear();
                        self.mfp_total = 0;
                    } else if self.mfp.len() + 2 >= self.mfp_total {
                        let mut m = std::mem::take(&mut self.mfp);
                        m.resize(self.mfp_total, 0);
                        self.mfp_total = 0;
                        // the assembled packet ends in its own two check bytes (its length counts them); they are not tested
                        if (m[0] == 0xb1 || m[0] == 0xb2)
                            && m.len() >= 10
                            && let Some(x) = self.egc(&m)
                        {
                            done.push(x);
                        }
                    }
                }
                _ => {}
            }
            pos += len;
        }
        (bb_first, done)
    }

    fn egc(&mut self, p: &[u8]) -> Option<Message> {
        let len = p.len();
        let svc = p[2];
        let al = address_length(svc);
        let hdr = 8 + al;
        if hdr > len - 2 {
            return None;
        }
        let cont = p[3] & 0x80 != 0;
        let prio = (p[3] >> 5) & 3;
        let rep = p[3] & 31;
        let id = u16::from_be_bytes([p[4], p[5]]);
        let pno = p[6] as u32;
        let pres = p[7];
        let key = pno * 2 + (p[0] == 0xb2) as u32;
        let body = p[hdr..len - 2].to_vec();
        let si = match self
            .slots
            .iter()
            .position(|s| s.msg.id == id && s.msg.service == svc)
        {
            Some(i) => i,
            None => {
                if self.slots.len() >= MAX_SLOTS
                    && let Some((o, _)) = self.slots.iter().enumerate().min_by_key(|(_, s)| s.order)
                {
                    self.slots.remove(o);
                }
                self.message_count += 1;
                self.slots.push(Slot {
                    msg: Message {
                        id,
                        service: svc,
                        frame_no: self.cur_frame,
                        ..Default::default()
                    },
                    parts: BTreeMap::new(),
                    last_key: None,
                    pass_keys: Vec::new(),
                    counted: false,
                    order: 0,
                    reported: false,
                });
                self.slots.len() - 1
            }
        };
        self.order += 1;
        let order = self.order;
        let cur = self.cur_frame;
        let s = &mut self.slots[si];
        if pno == 1 && p[0] == 0xb1 {
            let differs = s.parts.get(&key).is_some_and(|q| *q != body);
            if differs {
                s.parts.clear();
                s.last_key = None;
                s.msg.complete = false;
                s.msg.seen = 0;
                s.msg.text.clear();
                s.pass_keys.clear();
                s.counted = false;
                s.reported = false;
                s.msg.frame_no = cur;
            } else if s.msg.complete {
                s.pass_keys.clear();
                s.counted = false;
                s.msg.frame_no = cur;
            }
        }
        s.order = order;
        s.msg.priority = prio;
        s.msg.repetition = rep;
        s.msg.presentation = pres;
        s.msg.area_hex = p[9..8 + al]
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect::<Vec<_>>()
            .join(" ");
        s.msg.sat = (p[8] >> 6) as i32;
        s.msg.les_id = (p[8] & 63) as i32;
        if s.parts.len() < 256 || s.parts.contains_key(&key) {
            s.parts.insert(key, body);
        }
        if !cont {
            s.last_key = Some(s.last_key.map_or(key, |k| k.max(key)));
        }
        if !s.pass_keys.contains(&key) {
            s.pass_keys.push(key);
        }
        s.msg.packets = s.parts.len();
        let all: Vec<u8> = s.parts.values().flatten().copied().collect();
        s.msg.text = decode_text(pres, &all);
        s.msg.info = classify_egc(svc, prio, &s.msg.text);
        let done = s
            .last_key
            .is_some_and(|lk| (1..=lk / 2).all(|n| s.parts.keys().any(|q| q / 2 == n)));
        s.msg.complete = done;
        let mut out = None;
        if done && !s.counted && s.parts.keys().all(|q| s.pass_keys.contains(q)) {
            s.msg.seen += 1;
            s.counted = true;
        }
        if done && !s.reported {
            s.reported = true;
            out = Some(s.msg.clone());
        }
        out
    }

    /// newest first
    pub fn messages(&self) -> Vec<&Message> {
        let mut v: Vec<&Slot> = self.slots.iter().collect();
        v.sort_by_key(|s| std::cmp::Reverse(s.order));
        v.into_iter().map(|s| &s.msg).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ita2_round_trip() {
        let t = "NAVAREA IX 123/26 WRECK IN 25-10.5N 056-30.2E, BUOY: OK?";
        assert_eq!(ita2_to_text(&text_to_ita2(t)), t);
    }

    #[test]
    fn classify() {
        let i = classify_egc(0x31, 1, "NAVAREA IX 123/26\nGULF OF OMAN. GALE WARNING");
        assert_eq!(i.area, "NAVAREA IX");
        assert_eq!(i.ident, "123/26");
        assert_eq!(i.subject, "Weather warning");
        assert_eq!(
            classify_egc(0x31, 1, "METAREA 9 FORECAST").area,
            "METAREA 9"
        );
    }

    #[test]
    fn frame_with_two_part_message() {
        let mut f = vec![0u8; FRAME_BYTES];
        let mut pos = 0;
        for p in [
            build_bulletin_board(&BulletinBoard {
                frame_no: 77,
                ..Default::default()
            }),
            build_egc(&EgcPacket {
                desc: 0xb1,
                service: 0x31,
                continuation: true,
                priority: 1,
                repetition: 0,
                msg_id: 42,
                packet_no: 1,
                presentation: 0,
                address: vec![0xc4, 9, 0, 0],
                payload: b"NAVAREA IX 12/26 ".to_vec(),
            }),
            build_egc(&EgcPacket {
                desc: 0xb1,
                service: 0x31,
                continuation: false,
                priority: 1,
                repetition: 0,
                msg_id: 42,
                packet_no: 2,
                presentation: 0,
                address: vec![0xc4, 9, 0, 0],
                payload: b"MINE SWEEPING".to_vec(),
            }),
        ] {
            f[pos..pos + p.len()].copy_from_slice(&p);
            pos += p.len();
        }
        let mut ps = FrameParser::default();
        let (bb, done) = ps.parse_frame(&f);
        assert!(bb);
        assert_eq!(ps.ncs.frame_no, 77);
        assert_eq!(done.len(), 1);
        assert_eq!(done[0].text, "NAVAREA IX 12/26 MINE SWEEPING");
        assert_eq!(done[0].info.area, "NAVAREA IX");
        // the same broadcast again: no second decode, the message counts as seen twice
        let (_, again) = ps.parse_frame(&f);
        assert!(again.is_empty());
        assert_eq!(ps.messages()[0].seen, 2);
        f[20] ^= 1;
        let (_, bad) = ps.parse_frame(&f);
        assert!(bad.is_empty());
        assert!(ps.packets_bad > 0);
    }

    #[test]
    fn multiframe_packet() {
        let inner = build_egc(&EgcPacket {
            desc: 0xb1,
            service: 0x31,
            continuation: false,
            priority: 1,
            repetition: 0,
            msg_id: 7,
            packet_no: 1,
            presentation: 0,
            address: vec![0xc4, 9, 0, 0],
            payload: b"NAVAREA IX 99/26 SPLIT ACROSS TWO FRAMES".to_vec(),
        });
        let wrap = |d: u8, body: &[u8]| {
            let mut p = vec![d, (body.len() + 2) as u8];
            p.extend_from_slice(body);
            p.extend_from_slice(&[0, 0]);
            crate::inmc::code::packet_check_set(&mut p);
            p
        };
        let (a, b) = inner.split_at(20);
        let mut ps = FrameParser::default();
        let mut done = Vec::new();
        for pk in [wrap(0xbd, a), wrap(0xbe, b)] {
            let mut f = vec![0u8; FRAME_BYTES];
            f[..pk.len()].copy_from_slice(&pk);
            done.extend(ps.parse_frame(&f).1);
        }
        assert_eq!(done.len(), 1);
        assert_eq!(done[0].text, "NAVAREA IX 99/26 SPLIT ACROSS TWO FRAMES");
    }
}
