// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Digital Selective Calling (ITU-R M.493, operation M.541): 10-bit symbols, DX/RX time diversity, phasing, call
//! parsing and builders. Port of core/src/marine/marine_dsc.cpp. The decoder works on bits (100 Bd FSK on MF/HF,
//! 1200 Bd AFSK on VHF channel 70), so it is tested without the radio layer.

use crate::mmsi::mmsi_info;

fn pop7(v: u32) -> u32 {
    (v & 127).count_ones()
}

fn is_eos(s: i32) -> bool {
    s == 117 || s == 122 || s == 127
}

/// Phasing sequence (M.493 Annex 1 section 3): slots 0, 2 .. 10 are DX = 125; odd slots 1..15 carry RX symbols
/// 111 .. 104. -2 = not a phasing slot.
fn phasing_at(slot: i32) -> i32 {
    if !(0..=15).contains(&slot) {
        return -2;
    }
    if slot % 2 == 0 {
        return if slot < 12 { 125 } else { -2 };
    }
    111 - (slot - 1) / 2
}

/// Bits 1..7 = the symbol number, least significant first (Y = 1); bits 8..10 = the count of B elements, most
/// significant first. Returned with bit 1 in bit 9 of the value (bit 1 is sent first).
pub fn symbol_bits(sym: i32) -> u32 {
    let mut v = 0u32;
    for i in 0..7 {
        v = (v << 1) | ((sym >> i) & 1) as u32;
    }
    let zeros = 7 - pop7(sym as u32 & 127);
    (v << 3) | zeros
}

/// The symbol of ten received bits, None when the check bits do not match.
pub fn symbol_decode(bits10: u32) -> Option<i32> {
    let mut s = 0i32;
    for i in 0..7 {
        s |= (((bits10 >> (9 - i)) & 1) as i32) << i;
    }
    ((bits10 & 7) == 7 - pop7(s as u32)).then_some(s)
}

pub fn format_name(s: i32) -> &'static str {
    match s {
        112 => "Distress alert",
        116 => "All ships",
        114 => "Group call",
        120 => "Individual call",
        102 => "Geographic area call",
        123 => "Individual call (automatic)",
        _ => "Unknown format",
    }
}

pub fn category_name(s: i32) -> &'static str {
    match s {
        100 => "Routine",
        106 => "Ship's business",
        108 => "Safety",
        110 => "Urgency",
        112 => "Distress",
        _ => "Unknown",
    }
}

pub fn nature_name(s: i32) -> &'static str {
    match s {
        100 => "Fire, explosion",
        101 => "Flooding",
        102 => "Collision",
        103 => "Grounding",
        104 => "Listing, danger of capsizing",
        105 => "Sinking",
        106 => "Disabled and adrift",
        107 => "Undesignated distress",
        108 => "Abandoning ship",
        109 => "Piracy, armed robbery",
        110 => "Man overboard",
        112 => "EPIRB emission",
        _ => "Unknown",
    }
}

pub fn telecmd1_name(s: i32) -> &'static str {
    match s {
        100 => "F3E/G3E simplex telephony",
        101 => "F3E/G3E duplex telephony",
        103 => "Polling",
        104 => "Unable to comply",
        105 => "End of call",
        106 => "Data",
        109 => "J3E telephony",
        110 => "Distress acknowledgement",
        111 => "H3E telephony",
        112 => "Distress relay",
        113 => "F1B/J2B TTY-FEC",
        115 => "F1B/J2B TTY-ARQ",
        116 => "F1B/J2B TTY receive",
        118 => "Test",
        119 => "F1B/J2B TTY",
        120 | 123 => "A1A Morse",
        121 => "Position update",
        124 => "F1C/F2C/F3C fax",
        126 => "No information",
        _ => "",
    }
}

pub fn telecmd2_name(s: i32) -> &'static str {
    match s {
        100 => "No reason given",
        101 => "Congestion at switching centre",
        102 => "Busy",
        103 => "Queue indication",
        104 => "Station barred",
        105 => "No operator available",
        106 => "Operator temporarily unavailable",
        107 => "Equipment disabled",
        108 => "Unable to use proposed channel",
        109 => "Unable to use proposed mode",
        110 => "Ships and aircraft (Res. 18)",
        111 => "Medical transports",
        112 => "Pay-phone, public call office",
        113 => "Fax or data (M.1081)",
        126 => "No information",
        _ => "",
    }
}

fn two(s: i32) -> Option<String> {
    (0..=99).contains(&s).then(|| format!("{s:02}"))
}

/// Nine digits from five symbols (the tenth digit is 0, M.493 section 5.2), "" when a symbol is not 00..99.
pub fn mmsi_from_symbols(s: &[i32]) -> String {
    let mut r = String::new();
    for &v in s.iter().take(5) {
        match two(v) {
            Some(t) => r.push_str(&t),
            None => return String::new(),
        }
    }
    if r.len() < 10 {
        return String::new();
    }
    r.truncate(9);
    r
}

/// Like `mmsi_from_symbols`, '~' for a symbol that could not be read, "" when none could.
pub fn mmsi_lenient(s: &[i32]) -> String {
    let mut r = String::new();
    for i in 0..5 {
        match s.get(i).and_then(|&v| two(v)) {
            Some(t) => r.push_str(&t),
            None => r.push_str("~~"),
        }
    }
    r.truncate(9);
    if r.chars().all(|c| c == '~') {
        String::new()
    } else {
        r
    }
}

/// Five symbols of a nine digit MMSI, None when it is not nine digits.
pub fn mmsi_to_symbols(m: &str) -> Option<[i32; 5]> {
    let b = m.as_bytes();
    if b.len() != 9 || !b.iter().all(u8::is_ascii_digit) {
        return None;
    }
    let mut t = b.to_vec();
    t.push(b'0');
    let mut out = [0i32; 5];
    for (i, o) in out.iter_mut().enumerate() {
        *o = i32::from(t[2 * i] - b'0') * 10 + i32::from(t[2 * i + 1] - b'0');
    }
    Some(out)
}

/// A position: (lat, lon, text). None when all 9s or unreadable or out of range.
pub fn position_from_symbols(s: &[i32]) -> Option<(f64, f64, String)> {
    if s.len() < 5 {
        return None;
    }
    let mut d = [0i32; 10];
    let mut all9 = true;
    for i in 0..5 {
        if !(0..=99).contains(&s[i]) {
            return None;
        }
        d[2 * i] = s[i] / 10;
        d[2 * i + 1] = s[i] % 10;
        if s[i] != 99 {
            all9 = false;
        }
    }
    if all9 {
        return None;
    }
    let q = d[0];
    if q > 3 {
        return None;
    }
    let lat_d = d[1] * 10 + d[2];
    let lat_m = d[3] * 10 + d[4];
    let lon_d = d[5] * 100 + d[6] * 10 + d[7];
    let lon_m = d[8] * 10 + d[9];
    if lat_d > 90 || lat_m > 59 || lon_d > 180 || lon_m > 59 {
        return None;
    }
    let mut lat = f64::from(lat_d) + f64::from(lat_m) / 60.0;
    let mut lon = f64::from(lon_d) + f64::from(lon_m) / 60.0;
    let south = q == 2 || q == 3;
    let west = q == 1 || q == 3;
    if south {
        lat = -lat;
    }
    if west {
        lon = -lon;
    }
    let text = format!(
        "{lat_d:02}d{lat_m:02}'{} {lon_d:03}d{lon_m:02}'{}",
        if south { 'S' } else { 'N' },
        if west { 'W' } else { 'E' }
    );
    Some((lat, lon, text))
}

pub fn position_to_symbols(lat: f64, lon: f64) -> [i32; 5] {
    let south = lat < 0.0;
    let west = lon < 0.0;
    let (al, ao) = (lat.abs().min(90.0), lon.abs().min(180.0));
    let mut lat_d = al as i32;
    let mut lat_m = ((al - f64::from(lat_d)) * 60.0).round() as i32;
    let mut lon_d = ao as i32;
    let mut lon_m = ((ao - f64::from(lon_d)) * 60.0).round() as i32;
    if lat_m == 60 {
        lat_d += 1;
        lat_m = 0;
    }
    if lon_m == 60 {
        lon_d += 1;
        lon_m = 0;
    }
    let q = i32::from(south) * 2 + i32::from(west);
    let d = format!(
        "{q}{:02}{lat_m:02}{:03}{lon_m:02}",
        lat_d % 100,
        lon_d % 1000
    );
    let b = d.as_bytes();
    let mut out = [0; 5];
    for (i, o) in out.iter_mut().enumerate() {
        *o = i32::from(b[2 * i] - b'0') * 10 + i32::from(b[2 * i + 1] - b'0');
    }
    out
}

/// (hour, minute); None for 8888 or out of range.
pub fn time_from_symbols(a: i32, b: i32) -> Option<(i32, i32)> {
    if !(0..=99).contains(&a) || !(0..=99).contains(&b) || (a == 88 && b == 88) || a > 23 || b > 59
    {
        return None;
    }
    Some((a, b))
}

/// Three symbols in the order sent (HM TM first): "8291.0 kHz", "MF/HF channel 1234", "VHF ch 16", "" for 126 x 3.
pub fn frequency_text(s: &[i32]) -> String {
    if s.len() < 3 || (s[0] == 126 && s[1] == 126 && s[2] == 126) {
        return String::new();
    }
    if s[..3].iter().any(|v| !(0..=99).contains(v)) {
        return String::new();
    }
    // M.493-15 Table 13 note 2: character 1 (units and tens of 100 Hz) is the last one sent
    let (c3, c2, c1) = (s[0], s[1], s[2]);
    let hm = c3 / 10;
    if hm == 3 {
        return format!("MF/HF channel {}", (c3 % 10) * 10000 + c2 * 100 + c1);
    }
    if hm == 9 {
        let m = c2 / 10;
        return format!(
            "VHF ch {}{}",
            (c2 % 10) * 100 + c1,
            match m {
                1 => " (ship simplex)",
                2 => " (coast simplex)",
                _ => "",
            }
        );
    }
    format!("{:.1} kHz", f64::from(c3 * 10000 + c2 * 100 + c1) / 10.0)
}

pub fn frequency_to_symbols(v: i64) -> [i32; 3] {
    if v < 0 {
        return [126; 3];
    }
    [
        ((v / 10000) % 100) as i32,
        ((v / 100) % 100) as i32,
        (v % 100) as i32,
    ]
}

// ---- builders. Body = the information symbols from the format specifier to the last message symbol, without the
// repeated format specifier, EOS and ECC.

fn put_mmsi(v: &mut Vec<i32>, m: &str) {
    v.extend(mmsi_to_symbols(m).unwrap_or([126; 5]));
}

fn put_distress_block(
    v: &mut Vec<i32>,
    nature: i32,
    pos: Option<(f64, f64)>,
    time: Option<(i32, i32)>,
    sub: i32,
) {
    v.push(nature);
    match pos {
        Some((la, lo)) => v.extend(position_to_symbols(la, lo)),
        None => v.extend([99; 5]),
    }
    match time {
        Some((h, m)) => v.extend([h, m]),
        None => v.extend([88, 88]),
    }
    v.push(sub);
}

pub fn build_distress(
    mmsi: &str,
    nature: i32,
    pos: Option<(f64, f64)>,
    time: Option<(i32, i32)>,
    sub: i32,
) -> Vec<i32> {
    let mut v = vec![112];
    put_mmsi(&mut v, mmsi);
    put_distress_block(&mut v, nature, pos, time, sub);
    v
}

pub fn build_all_ships(mmsi: &str, cat: i32, tc1: i32, tc2: i32, rx: i64, tx: i64) -> Vec<i32> {
    let mut v = vec![116, cat];
    put_mmsi(&mut v, mmsi);
    v.extend([tc1, tc2]);
    v.extend(frequency_to_symbols(rx));
    v.extend(frequency_to_symbols(tx));
    v
}

#[allow(clippy::too_many_arguments)]
pub fn build_individual(
    to: &str,
    cat: i32,
    from: &str,
    tc1: i32,
    tc2: i32,
    rx: i64,
    tx: i64,
) -> Vec<i32> {
    let mut v = vec![120];
    put_mmsi(&mut v, to);
    v.push(cat);
    put_mmsi(&mut v, from);
    v.extend([tc1, tc2]);
    v.extend(frequency_to_symbols(rx));
    v.extend(frequency_to_symbols(tx));
    v
}

pub fn build_distress_ack(
    from: &str,
    distress_mmsi: &str,
    nature: i32,
    pos: Option<(f64, f64)>,
    time: Option<(i32, i32)>,
    sub: i32,
) -> Vec<i32> {
    let mut v = vec![116, 112];
    put_mmsi(&mut v, from);
    v.push(110);
    put_mmsi(&mut v, distress_mmsi);
    put_distress_block(&mut v, nature, pos, time, sub);
    v
}

/// Even parity over the information symbols.
pub fn ecc(body: &[i32], eos: i32) -> i32 {
    body.iter().fold(eos & 127, |e, &s| e ^ (s & 127))
}

/// The symbols of a whole call in the order of the slots (DX at even places).
pub fn frame_symbols(body: &[i32], eos: i32) -> Vec<i32> {
    if body.is_empty() {
        return Vec::new();
    }
    let mut dx = vec![body[0], body[0]];
    dx.extend_from_slice(&body[1..]);
    dx.extend([eos, ecc(body, eos), eos, eos]);
    let last = 12 + 2 * (dx.len() - 3) + 5; // the last place: the retransmission of the ECC
    let mut slots = vec![126; last + 1];
    for s in 0..16 {
        let p = phasing_at(s);
        if p >= 0 {
            slots[s as usize] = p;
        }
    }
    for (i, &d) in dx.iter().enumerate() {
        slots[12 + 2 * i] = d;
        let rx = 12 + 2 * i + 5;
        if rx <= last && rx >= 16 {
            slots[rx] = d;
        }
    }
    slots
}

/// The bits of a whole call: dot pattern, phasing, format specifier twice, the body, EOS ECC EOS EOS, each symbol
/// again five places later (RX). One entry per bit, 1 = Y.
pub fn frame_bits(body: &[i32], eos: i32, dot_bits: usize) -> Vec<u8> {
    let mut bits: Vec<u8> = (0..dot_bits).map(|i| u8::from(i % 2 == 0)).collect();
    for s in frame_symbols(body, eos) {
        let b = symbol_bits(s);
        for i in (0..10).rev() {
            bits.push(((b >> i) & 1) as u8);
        }
    }
    bits
}

/// A parsed call.
#[derive(Debug, Clone, PartialEq)]
pub struct DscCall {
    pub format: i32,
    pub format_name: String,
    pub category: i32,
    pub category_name: String,
    pub from_mmsi: String,
    pub to: String,
    pub distress: bool,
    pub nature: i32,
    pub nature_name: String,
    pub pos: Option<(f64, f64)>,
    pub pos_text: String,
    pub time: Option<(i32, i32)>,
    pub telecmd1: i32,
    pub telecmd2: i32,
    pub telecmd_text: String,
    pub freq_rx: String,
    pub freq_tx: String,
    pub distress_mmsi: String,
    pub eos: i32,
    pub ecc_ok: bool,
    pub erasures: i32,
    pub vhf: bool,
    pub text: String,
    pub kind: String,
    pub from_country: String,
    pub to_country: String,
    pub distress_country: String,
    pub from_type: String,
    pub to_type: String,
    pub symbols: Vec<i32>,
    pub repaired: i32,
    pub recovered: bool,
}

impl Default for DscCall {
    fn default() -> Self {
        DscCall {
            format: -1,
            format_name: String::new(),
            category: -1,
            category_name: String::new(),
            from_mmsi: String::new(),
            to: String::new(),
            distress: false,
            nature: -1,
            nature_name: String::new(),
            pos: None,
            pos_text: String::new(),
            time: None,
            telecmd1: -1,
            telecmd2: -1,
            telecmd_text: String::new(),
            freq_rx: String::new(),
            freq_tx: String::new(),
            distress_mmsi: String::new(),
            eos: -1,
            ecc_ok: false,
            erasures: 0,
            vhf: false,
            text: String::new(),
            kind: String::new(),
            from_country: String::new(),
            to_country: String::new(),
            distress_country: String::new(),
            from_type: String::new(),
            to_type: String::new(),
            symbols: Vec::new(),
            repaired: 0,
            recovered: false,
        }
    }
}

/// What the call is, from the format specifier, category, first telecommand and the end of sequence (M.493 sections
/// 4 and 6, M.541).
pub fn call_kind(c: &DscCall) -> String {
    let ack = c.eos == 122;
    if c.format == 112 {
        return "Distress alert".into();
    }
    if c.category == 112 && c.telecmd1 == 110 {
        return if c.format == 116 {
            "Distress alert acknowledgement"
        } else {
            "Distress alert relay acknowledgement"
        }
        .into();
    }
    if c.category == 112 && c.telecmd1 == 112 {
        return match c.format {
            116 => "Distress alert relay (all ships)",
            102 => "Distress alert relay (area)",
            _ => "Distress alert relay",
        }
        .into();
    }
    let who = match c.format {
        116 => "All ships",
        102 => "Area",
        114 => "Group",
        120 | 123 => "Individual",
        _ => return c.format_name.clone(),
    };
    if c.telecmd1 == 118 {
        return if ack {
            "Test acknowledgement"
        } else {
            "Test call"
        }
        .into();
    }
    if c.telecmd1 == 121 {
        return "Position update".into();
    }
    if c.telecmd1 == 103 {
        return if ack {
            "Position reply"
        } else {
            "Position request (polling)"
        }
        .into();
    }
    if ack && c.pos.is_some() {
        return "Position reply".into();
    }
    if ack {
        return format!("{who} call acknowledgement");
    }
    match c.category {
        110 => format!("{who} urgency call"),
        108 => format!("{who} safety call"),
        _ => format!("{who} call"),
    }
}

/// Parse the merged information symbols of a call (-1 = unreadable). `b` as for the builders; eos = 117/122/127.
pub fn parse_call(b: &[i32], eos: i32, ecc_ok: bool, erasures: i32) -> DscCall {
    let mut c = DscCall {
        eos,
        ecc_ok,
        erasures,
        ..DscCall::default()
    };
    let get = |k: usize| b.get(k).copied().unwrap_or(-1);
    let mut i = 0usize;
    let take5 = |i: &mut usize| -> [i32; 5] {
        let s = [get(*i), get(*i + 1), get(*i + 2), get(*i + 3), get(*i + 4)];
        *i += 5;
        s
    };
    c.format = get(i);
    i += 1;
    c.format_name = format_name(c.format).into();
    let mut to_text = String::new();
    if c.format == 112 {
        c.distress = true;
        c.category = 112;
    } else {
        match c.format {
            116 => to_text = "all ships".into(),
            120 | 114 | 123 => to_text = mmsi_lenient(&take5(&mut i)),
            102 => {
                let s5 = take5(&mut i);
                if s5.iter().all(|v| (0..=99).contains(v)) {
                    let d: Vec<char> = s5
                        .iter()
                        .flat_map(|v| {
                            [
                                (b'0' + (v / 10) as u8) as char,
                                (b'0' + (v % 10) as u8) as char,
                            ]
                        })
                        .collect();
                    let q = d[0] as u8 - b'0';
                    // quadrant, latitude (2), longitude (3), latitude span (2), longitude span (2); NW corner
                    to_text = format!(
                        "area ref {}{}{} {}{}{}{}, {}{} deg x {}{} deg",
                        if q == 2 || q == 3 { 'S' } else { 'N' },
                        d[1],
                        d[2],
                        if q == 1 || q == 3 { 'W' } else { 'E' },
                        d[3],
                        d[4],
                        d[5],
                        d[6],
                        d[7],
                        d[8],
                        d[9]
                    );
                }
            }
            _ => {}
        }
        c.category = get(i);
        i += 1;
    }
    c.category_name = category_name(c.category).into();
    c.from_mmsi = mmsi_lenient(&take5(&mut i));
    let distress_block = |c: &mut DscCall, i: &mut usize| {
        c.nature = get(*i);
        *i += 1;
        c.nature_name = nature_name(c.nature).into();
        let p = take5(i);
        if let Some((la, lo, t)) = position_from_symbols(&p) {
            c.pos = Some((la, lo));
            c.pos_text = t;
        }
        c.time = time_from_symbols(get(*i), get(*i + 1));
        *i += 2;
        c.telecmd2 = get(*i); // the type of communication wanted afterwards
        *i += 1;
    };
    if c.format == 112 {
        distress_block(&mut c, &mut i);
        c.telecmd1 = -1;
        c.to = "all stations".into();
    } else {
        c.to = to_text;
        c.telecmd1 = get(i);
        i += 1;
        if c.category == 112 && (c.telecmd1 == 110 || c.telecmd1 == 112) {
            c.distress = true;
            c.distress_mmsi = mmsi_lenient(&take5(&mut i));
            distress_block(&mut c, &mut i);
        } else {
            c.telecmd2 = get(i);
            i += 1;
            let f: Vec<i32> = (0..6).map(|k| get(i + k)).collect();
            let left = b.len().saturating_sub(i);
            if left >= 6 && f[0] == 55 {
                if let Some((la, lo, t)) = position_from_symbols(&f[1..6]) {
                    c.pos = Some((la, lo));
                    c.pos_text = t;
                }
                if left >= 8 {
                    c.time = time_from_symbols(get(i + 6), get(i + 7));
                }
            } else if left >= 3 {
                c.freq_rx = frequency_text(&f[0..3]);
                if left >= 6 {
                    c.freq_tx = frequency_text(&f[3..6]);
                }
            }
        }
    }
    if c.format == 112 || c.category == 112 {
        c.distress = true;
    }
    {
        let mut t = String::new();
        if c.telecmd1 >= 0 {
            t = telecmd1_name(c.telecmd1).into();
        }
        if c.format == 112 || (c.distress && c.telecmd1 >= 0) {
            let n = telecmd1_name(c.telecmd2);
            if !n.is_empty() {
                if !t.is_empty() {
                    t.push_str("; ");
                }
                t.push_str("then ");
                t.push_str(n);
            }
        } else if c.telecmd2 >= 0 {
            let n = telecmd2_name(c.telecmd2);
            if !n.is_empty() && c.telecmd2 != 126 {
                if !t.is_empty() {
                    t.push_str("; ");
                }
                t.push_str(n);
            }
        }
        c.telecmd_text = t;
    }
    c.symbols = b.to_vec();
    let f = mmsi_info(&c.from_mmsi);
    c.from_country = f.country.into();
    c.from_type = f.kind.name().into();
    c.distress_country = mmsi_info(&c.distress_mmsi).country.into();
    if c.to.len() == 9 && c.to.chars().all(|ch| ch.is_ascii_digit() || ch == '~') {
        let t = mmsi_info(&c.to);
        c.to_country = t.country.into();
        c.to_type = t.kind.name().into();
    }
    c.kind = call_kind(&c);
    let pos = if c.pos.is_some() {
        format!(" at {}", c.pos_text)
    } else {
        String::new()
    };
    let tm = c
        .time
        .map(|(h, m)| format!(" {h:02}:{m:02} UTC"))
        .unwrap_or_default();
    c.text = format!(
        "{} from {} to {}{}{}{}{}",
        c.format_name,
        if c.from_mmsi.is_empty() {
            "?"
        } else {
            &c.from_mmsi
        },
        if c.to.is_empty() { "?" } else { &c.to },
        if c.nature >= 0 {
            format!(" - {}", c.nature_name)
        } else {
            String::new()
        },
        pos,
        tm,
        if c.ecc_ok { "" } else { " (check failed)" }
    );
    c
}

// ---- decoder

#[derive(Debug, Clone, Copy)]
struct Sym {
    s: i32,
    conf: f32,
}

#[derive(Debug, Clone, Default)]
struct Cand {
    v: Vec<i32>,
    conf: f32,
}

/// Finds DSC calls in a bit stream: the phasing hunt on every bit phase, then the DX / RX slots up to the end of
/// sequence and the check character, with symbol-level repair from the two copies.
#[derive(Debug, Clone)]
pub struct DscDecoder {
    invert: bool,
    vhf: bool,
    reg: u32,
    reg_conf: [f32; 10],
    bit_count: u64,
    hist: [Vec<Sym>; 10],
    locked: bool,
    lock_phase: usize,
    slots: Vec<Sym>,
    pub calls_ok: u64,
    pub calls_bad: u64,
    /// Calls finished since the last take (checked and failed ones).
    pub calls: Vec<DscCall>,
}

impl DscDecoder {
    pub fn new(invert: bool, vhf: bool) -> DscDecoder {
        DscDecoder {
            invert,
            vhf,
            reg: 0,
            reg_conf: [0.0; 10],
            bit_count: 0,
            hist: Default::default(),
            locked: false,
            lock_phase: 0,
            slots: Vec::new(),
            calls_ok: 0,
            calls_bad: 0,
            calls: Vec::new(),
        }
    }

    pub fn reset(&mut self) {
        *self = DscDecoder::new(self.invert, self.vhf);
    }

    pub fn locked(&self) -> bool {
        self.locked
    }

    fn abort_lock(&mut self) {
        self.locked = false;
        self.slots.clear();
        for h in self.hist.iter_mut() {
            h.clear();
        }
    }

    /// One received bit; soft > 0 = Y (1) before the inversion, |soft| 0..1 = how sure.
    pub fn push_bit(&mut self, soft: f32) {
        let mut bit = u32::from(soft > 0.0);
        if self.invert {
            bit ^= 1;
        }
        let conf = if soft.is_finite() {
            soft.abs().min(1.0)
        } else {
            0.0
        };
        self.reg = ((self.reg << 1) | bit) & 0x3FF;
        self.reg_conf.copy_within(1.., 0);
        self.reg_conf[9] = conf;
        self.bit_count += 1;
        if self.bit_count < 10 {
            return;
        }
        let ph = (self.bit_count % 10) as usize;
        let s = symbol_decode(self.reg).unwrap_or(-1);
        let cmin = self.reg_conf.iter().copied().fold(1.0f32, f32::min);
        if self.locked {
            if ph != self.lock_phase {
                return;
            }
            self.slots.push(Sym { s, conf: cmin });
            self.try_finish();
            return;
        }
        let h = &mut self.hist[ph];
        h.push(Sym { s, conf: cmin });
        if h.len() > 24 {
            h.remove(0);
        }
        // phasing hunt: three symbols of the phasing sequence in their places (M.493 section 3.3)
        if s < 0 {
            return;
        }
        let n = h.len();
        let (mut best_slot, mut best_count) = (0usize, 0);
        for slot in 0..16.min(n) {
            if phasing_at(slot as i32) != s {
                continue;
            }
            let cnt = (0..=slot)
                .filter(|&j| h[n - 1 - j].s == phasing_at((slot - j) as i32))
                .count();
            if cnt > best_count {
                best_count = cnt;
                best_slot = slot;
            }
        }
        if best_count >= 3 {
            self.locked = true;
            self.lock_phase = ph;
            self.slots = h[n - (best_slot + 1)..].to_vec();
            for hh in self.hist.iter_mut() {
                hh.clear();
            }
            self.try_finish();
        }
    }

    fn emit(&mut self, c: DscCall) {
        if self.calls.len() < 64 {
            self.calls.push(c);
        }
    }

    fn try_finish(&mut self) {
        let n = self.slots.len();
        if n > 12 + 2 * 140 {
            self.abort_lock();
            return;
        }
        // carrier gone: the last 30 slots hold almost no valid symbol
        if n >= 60 {
            let bad = self.slots[n - 30..].iter().filter(|s| s.s < 0).count();
            if bad >= 24 {
                // a call cut short is reported as a bad call when enough of it arrived
                if n >= 12 + 2 * 8 + 30 {
                    let last_good = n - 30;
                    let mut era = 0;
                    let mut body = vec![self.slots.get(12).map_or(-1, |s| s.s)];
                    let mut i = 2;
                    while 12 + 2 * i < last_good {
                        let d = self.slots[12 + 2 * i].s;
                        let r = self.slots.get(12 + 2 * i + 5).map_or(-1, |s| s.s);
                        let m = if d >= 0 { d } else { r };
                        if m < 0 {
                            era += 1;
                        }
                        body.push(m);
                        i += 1;
                    }
                    let mut c = parse_call(&body, -1, false, era);
                    c.vhf = self.vhf;
                    self.calls_bad += 1;
                    self.emit(c);
                }
                self.abort_lock();
                return;
            }
        }
        if n < 12 + 2 * 3 {
            return;
        }
        let slot = |k: usize| -> i32 { if k < n { self.slots[k].s } else { -1 } };
        // (merged, pending)
        let tok = |i: usize| -> (i32, bool) {
            let dxs = 12 + 2 * i;
            let rxs = dxs + 5;
            let d = slot(dxs);
            let r = slot(rxs);
            (if d >= 0 { d } else { r }, rxs >= n)
        };
        // the end of sequence: the first of 117, 122, 127 among the information symbols after the two format specifiers
        let max_tok = (n - 1 - 12) / 2;
        let mut eos_idx = None;
        for i in 2..=max_tok {
            let (m, pend) = tok(i);
            if pend {
                break;
            }
            if is_eos(m) {
                eos_idx = Some(i);
                break;
            }
        }
        let Some(eos_idx) = eos_idx else { return };
        if tok(eos_idx + 1).1 {
            return; // wait for the retransmission of the ECC
        }
        // merge: per information symbol the candidates (the valid DX copy first, then the RX one); the check
        // character decides: fewest changes to the first choices that make the even parity right
        let cand = |dxs: usize, rxs: usize| -> (Cand, bool) {
            let mut cd = Cand::default();
            if dxs < n && self.slots[dxs].s >= 0 {
                cd.v.push(self.slots[dxs].s);
                cd.conf = self.slots[dxs].conf;
            }
            if rxs < n {
                let r = self.slots[rxs];
                if r.s >= 0 && (cd.v.is_empty() || r.s != cd.v[0]) {
                    cd.v.push(r.s);
                    if cd.v.len() == 1 {
                        cd.conf = r.conf;
                    }
                }
            }
            let ok = !cd.v.is_empty();
            if !ok {
                cd.conf = 0.0;
            }
            (cd, ok)
        };
        let mut cands: Vec<Cand> = Vec::new();
        let mut known: Vec<bool> = Vec::new();
        {
            // the format specifier is sent twice in each place: four copies
            let mut c0 = Cand::default();
            let mut k0 = false;
            for dxs in [12usize, 14] {
                let (t, ok) = cand(dxs, dxs + 5);
                if ok {
                    k0 = true;
                    for v in t.v {
                        if !c0.v.contains(&v) {
                            c0.v.push(v);
                        }
                    }
                    if c0.conf == 0.0 {
                        c0.conf = t.conf;
                    }
                }
            }
            if !k0 {
                c0 = cand(12, 17).0;
            }
            cands.push(c0);
            known.push(k0);
        }
        for i in 2..eos_idx {
            let (cd, ok) = cand(12 + 2 * i, 12 + 2 * i + 5);
            cands.push(cd);
            known.push(ok);
        }
        let ecc_pos = cands.len();
        {
            let (cd, ok) = cand(12 + 2 * (eos_idx + 1), 12 + 2 * (eos_idx + 1) + 5);
            cands.push(cd);
            known.push(ok);
        }
        let eos = tok(eos_idx).0;
        let unk: Vec<usize> = (0..ecc_pos).filter(|&k| !known[k]).collect();
        let erasures = unk.len() as i32;
        let mut ecc_ok = false;
        let mut repaired = 0;
        let mut recovered = false;
        let mut body: Vec<i32> = (0..ecc_pos)
            .map(|k| cands[k].v.first().copied().unwrap_or(-1))
            .collect();
        if !cands[ecc_pos].v.is_empty() {
            let mut done = false;
            if unk.is_empty() {
                // the changes that may be made, the least certain positions first; at most three
                let mut order: Vec<usize> =
                    (0..=ecc_pos).filter(|&k| cands[k].v.len() > 1).collect();
                order.sort_by(|&x, &y| cands[x].conf.total_cmp(&cands[y].conf));
                let mut alts: Vec<(usize, i32)> = Vec::new();
                for &k in &order {
                    for &v in &cands[k].v[1..] {
                        alts.push((k, v));
                    }
                }
                let base_ecc = cands[ecc_pos].v[0];
                let resid0 = ecc(&body, eos) ^ base_ecc;
                // a change at a body position flips the parity by (v0 ^ v); at the check position by the same
                let delta = |(k, v): (usize, i32)| (cands[k].v[0] ^ v) & 127;
                let mut pick: Vec<(usize, i32)> = Vec::new();
                for max_dev in 0..=3usize {
                    if search(&alts, 0, max_dev, resid0, &delta, &mut pick) {
                        done = true;
                        break;
                    }
                }
                if done {
                    for &(k, v) in &pick {
                        if k < ecc_pos {
                            body[k] = v;
                        }
                    }
                    repaired = pick.len() as i32;
                    ecc_ok = true;
                }
            }
            if !done && unk.len() == 1 && known[ecc_pos] {
                // one symbol lost in both copies: the check character gives it back
                let u = unk[0];
                let conflicts = (0..=ecc_pos).any(|k| k != u && cands[k].v.len() > 1);
                if !conflicts {
                    let mut x = eos & 127;
                    for k in 0..ecc_pos {
                        if k != u {
                            x ^= body[k] & 127;
                        }
                    }
                    x ^= cands[ecc_pos].v[0] & 127;
                    body[u] = x;
                    ecc_ok = true;
                    recovered = true;
                    repaired = 1;
                }
            }
        }
        let mut c = parse_call(&body, eos, ecc_ok, if recovered { 0 } else { erasures });
        c.repaired = repaired;
        c.recovered = recovered;
        c.vhf = self.vhf;
        if ecc_ok {
            self.calls_ok += 1;
        } else {
            self.calls_bad += 1;
        }
        self.abort_lock();
        self.emit(c);
    }
}

/// Choose up to `left` alternatives (distinct positions, in order) whose parity changes XOR to `resid`.
fn search(
    alts: &[(usize, i32)],
    from: usize,
    left: usize,
    resid: i32,
    delta: &dyn Fn((usize, i32)) -> i32,
    pick: &mut Vec<(usize, i32)>,
) -> bool {
    if resid == 0 && left == 0 {
        return true;
    }
    if left == 0 {
        return false;
    }
    for i in from..alts.len() {
        let a = alts[i];
        if pick.iter().any(|p| p.0 == a.0) {
            continue;
        }
        pick.push(a);
        if search(alts, i + 1, left - 1, resid ^ delta(a), delta, pick) {
            return true;
        }
        pick.pop();
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(d: &mut DscDecoder, bits: &[u8]) {
        for &b in bits {
            d.push_bit(if b == 1 { 0.9 } else { -0.9 });
        }
    }

    #[test]
    fn symbols_round_trip() {
        for s in 0..128 {
            assert_eq!(symbol_decode(symbol_bits(s)), Some(s));
        }
        // a single bit error is always detected
        let b = symbol_bits(125) ^ 0x40;
        assert_eq!(symbol_decode(b), None);
    }

    #[test]
    fn fields() {
        assert_eq!(mmsi_to_symbols("232123456"), Some([23, 21, 23, 45, 60]));
        assert_eq!(mmsi_from_symbols(&[23, 21, 23, 45, 60]), "232123456");
        assert_eq!(mmsi_lenient(&[23, -1, 23, 45, 60]), "23~~23456");
        let p = position_to_symbols(50.85, -1.3);
        let (la, lo, t) = position_from_symbols(&p).unwrap();
        assert!((la - 50.85).abs() < 0.01 && (lo + 1.3).abs() < 0.01, "{t}");
        assert_eq!(t, "50d51'N 001d18'W");
        assert_eq!(frequency_text(&frequency_to_symbols(82910)), "8291.0 kHz");
        assert_eq!(frequency_text(&frequency_to_symbols(900016)), "VHF ch 16");
        assert_eq!(time_from_symbols(88, 88), None);
    }

    #[test]
    fn decode_clean_and_repaired() {
        let body = build_distress("232123456", 103, Some((50.85, -1.3)), Some((12, 34)), 109);
        let bits = frame_bits(&body, 127, 200);
        let mut d = DscDecoder::new(false, false);
        feed(&mut d, &bits);
        assert_eq!(d.calls.len(), 1);
        let c = &d.calls[0];
        assert!(c.ecc_ok);
        assert_eq!(c.kind, "Distress alert");
        assert_eq!(c.from_mmsi, "232123456");
        assert_eq!(c.nature_name, "Grounding");
        assert_eq!(c.time, Some((12, 34)));
        assert_eq!(c.from_country, "United Kingdom");
        // knock out a DX copy of one symbol: the RX copy repairs it
        let mut bits2 = frame_bits(&body, 127, 200);
        let off = 200 + 10 * (12 + 2 * 3);
        bits2[off + 2] ^= 1;
        bits2[off + 5] ^= 1;
        let mut d = DscDecoder::new(false, false);
        feed(&mut d, &bits2);
        assert!(d.calls[0].ecc_ok, "{:?}", d.calls[0]);
        assert_eq!(d.calls[0].from_mmsi, "232123456");
        // inverted bits with an inverting decoder
        let inv: Vec<u8> = bits.iter().map(|b| b ^ 1).collect();
        let mut d = DscDecoder::new(true, false);
        feed(&mut d, &inv);
        assert!(d.calls[0].ecc_ok);
    }

    #[test]
    fn call_kinds() {
        let all = build_all_ships("235012345", 108, 100, 126, 900006, -1);
        let c = parse_call(&all, 127, true, 0);
        assert_eq!(c.kind, "All ships safety call");
        assert_eq!(c.freq_rx, "VHF ch 6");
        let ind = build_individual("002320064", 100, "232123456", 109, 126, 82910, 82910);
        let c = parse_call(&ind, 117, true, 0);
        assert_eq!(c.kind, "Individual call");
        assert_eq!(c.to_type, "coast station");
        let ack = build_distress_ack(
            "002320064",
            "232123456",
            103,
            Some((50.85, -1.3)),
            Some((12, 34)),
            109,
        );
        let c = parse_call(&ack, 127, true, 0);
        assert_eq!(c.kind, "Distress alert acknowledgement");
        assert_eq!(c.distress_mmsi, "232123456");
        assert!(c.pos.is_some());
    }

    #[test]
    fn garbage_bits() {
        let mut d = DscDecoder::new(false, true);
        let mut x = 12345u32;
        for _ in 0..200_000 {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            d.push_bit(if x & 1 == 1 { 0.5 } else { -0.5 });
        }
        assert!(d.calls.iter().all(|c| !c.ecc_ok || c.format >= 0));
    }
}
