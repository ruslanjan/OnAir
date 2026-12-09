// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Digital Selective Calling (ITU-R M.493, operation M.541): 10-bit symbols, DX/RX time diversity, phasing, call
//! parsing and builders. Port of core/src/marine/marine_dsc.cpp. The decoder works on bits (100 Bd FSK on MF/HF,
//! 1200 Bd AFSK on VHF channel 70), so it is tested without the radio layer.

use crate::mmsi::mmsi_info;

mod build;
mod call;
mod decoder;

pub use build::*;
pub use call::*;
pub use decoder::*;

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

#[cfg(test)]
mod tests;
