// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The ATIS identity (ETSI EN 300 698-1 annex B, ITU-R Report M.1159): format specifier 121, five symbols holding a
//! ten digit identity, end of sequence 127, the DSC check symbol. The identity is Z MID X1 X2 X3 X4 X5 X6: Z = 9,
//! MID = the country digits, X1 X2 = the second letter of the call sign (01 = A), X3 .. X6 = the number of the call
//! sign; the first letter of the call sign is the country's. Many radios are programmed with 9 + the MMSI instead.
//! Port of core/src/atis/atis_proto.cpp.

use crate::dsc::proto as dsc;
use crate::mmsi::mid_country;

pub const FORMAT_SPECIFIER: i32 = 121;
pub const END_OF_SEQUENCE: i32 = 127;

/// A decoded identity.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Id {
    /// Five symbols, each a pair of decimal digits (some may be unreadable, see `partial`).
    pub valid: bool,
    /// Ten digits, '~' for a digit that could not be read.
    pub digits: String,
    pub partial: bool,
    /// Starts with 9.
    pub standard_z: bool,
    /// The three digits after the 9 (0 when unreadable).
    pub mid: u32,
    /// "" when the MID is not allocated.
    pub country: String,
    /// The nine digits after the 9 (the MMSI form some radios use).
    pub mmsi: String,
    /// The call sign the digits spell, '?' for letters that are not known.
    pub callsign: String,
    /// How sure the first letter is: "likely" (from the country) or "unknown".
    pub first_letter_note: String,
}

fn all_digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}

/// The first letter of the call signs of a country, "" when not known.
pub fn callsign_first_letter(mid: u32) -> &'static str {
    match mid {
        244..=246 => "P",
        211 | 218 => "D",
        205 => "O",
        226..=228 => "F",
        269 => "H",
        253 => "L",
        203 => "O",
        243 => "H",
        267 => "O",
        270 => "O",
        264 => "Y",
        207 => "L",
        261 => "S",
        219 | 220 => "O",
        265 | 266 => "S",
        257..=259 => "L",
        230 => "O",
        _ => "",
    }
}

/// The identity of ten digits ('~' allowed for unreadable ones).
pub fn id_from_digits(ten: &str) -> Id {
    let mut id = Id::default();
    if ten.len() != 10 || !ten.is_ascii() {
        return id;
    }
    for c in ten.bytes() {
        if c == b'~' {
            id.partial = true;
        } else if !c.is_ascii_digit() {
            return id;
        }
    }
    id.digits = ten.to_owned();
    id.valid = true;
    id.standard_z = ten.starts_with('9');
    id.mmsi = ten[1..].to_owned();
    let m = &ten[1..4];
    if all_digits(m) {
        id.mid = m.parse().unwrap_or(0);
        id.country = mid_country(id.mid).to_owned();
    }
    let (x12, num) = (&ten[4..6], &ten[6..10]);
    let first = callsign_first_letter(id.mid);
    let mut second = '?';
    if all_digits(x12) {
        let v: u8 = x12.parse().unwrap_or(0);
        if (1..=26).contains(&v) {
            second = char::from(b'A' + v - 1);
        }
    }
    id.callsign = format!(
        "{}{second}{num}",
        if first.is_empty() { "?" } else { first }
    );
    id.first_letter_note = if first.is_empty() {
        "unknown"
    } else {
        "likely"
    }
    .into();
    id
}

/// The identity from the information symbols of a call: body[0] = format specifier, body[1..6] = the identity.
pub fn id_from_symbols(b: &[i32]) -> Id {
    if b.len() < 6 || b[0] != FORMAT_SPECIFIER {
        return Id::default();
    }
    let mut d = String::new();
    for &s in &b[1..6] {
        if (0..=99).contains(&s) {
            d.push_str(&format!("{s:02}"));
        } else {
            d.push_str("~~");
        }
    }
    id_from_digits(&d)
}

/// "PC8075" and MID 244 -> "9244038075"; "" when the call sign is not letter, letter, four digits.
pub fn id_from_callsign(cs: &str, mid: u32) -> String {
    let b = cs.as_bytes();
    if b.len() != 6 || !(100..=999).contains(&mid) || !all_digits(&cs[2..]) {
        return String::new();
    }
    let l = b[1].to_ascii_uppercase();
    if !l.is_ascii_uppercase() {
        return String::new();
    }
    format!("9{mid:03}{:02}{}", l - b'A' + 1, &cs[2..])
}

/// "207072225" -> "9207072225" ("" when not nine digits).
pub fn id_from_mmsi(m: &str) -> String {
    if m.len() == 9 && all_digits(m) {
        format!("9{m}")
    } else {
        String::new()
    }
}

/// The symbols (format specifier and five identity symbols) of an identity; empty when not ten digits.
pub fn body_from_digits(ten: &str) -> Vec<i32> {
    if ten.len() != 10 || !all_digits(ten) {
        return Vec::new();
    }
    let d: Vec<i32> = ten.bytes().map(|c| i32::from(c - b'0')).collect();
    let mut v = vec![FORMAT_SPECIFIER];
    v.extend((0..5).map(|k| d[2 * k] * 10 + d[2 * k + 1]));
    v
}

/// The bits of a whole ATIS burst, 1 = Y (1300 Hz).
pub fn frame_bits(ten: &str, dot_bits: usize) -> Vec<u8> {
    let body = body_from_digits(ten);
    if body.is_empty() {
        return Vec::new();
    }
    dsc::frame_bits(&body, END_OF_SEQUENCE, dot_bits)
}

/// The check symbol (the standard's example: 92 44 03 80 75 -> 110).
pub fn check_symbol(ten: &str) -> Option<i32> {
    let body = body_from_digits(ten);
    (!body.is_empty()).then(|| dsc::ecc(&body, END_OF_SEQUENCE))
}

/// The identities of the test signal.
pub fn test_ids() -> Vec<String> {
    vec![
        id_from_callsign("PC8075", 244), // the example of the standard: 9244038075
        id_from_callsign("DB1234", 211),
        id_from_callsign("OT5678", 205),
        id_from_mmsi("207072225"), // a radio programmed with 9 + MMSI
        id_from_callsign("HB0042", 269),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_example() {
        let t = id_from_callsign("PC8075", 244);
        assert_eq!(t, "9244038075");
        assert_eq!(check_symbol(&t), Some(110));
        let id = id_from_symbols(&body_from_digits(&t));
        assert!(id.valid && !id.partial && id.standard_z);
        assert_eq!(id.callsign, "PC8075");
        assert_eq!(id.country, "Netherlands");
        let p = id_from_symbols(&[121, 92, 44, -1, 80, 75]);
        assert!(p.partial && p.digits == "9244~~8075");
        assert!(!id_from_symbols(&[120, 1, 2, 3, 4, 5]).valid);
        assert_eq!(id_from_mmsi("20707222"), "");
        assert_eq!(id_from_callsign("P18075", 244), "");
    }
}
