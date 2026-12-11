// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode A / C reply code: the framing, the squawk (Mode A) and the Gillham altitude (Mode C).
//!
//! A reply is 15 pulse positions 1.45 us apart, each 0.45 us wide: F1, then C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4, then F2 (20.3 us after
//! F1). The SPI ("ident") pulse follows F2 by 4.35 us. The reply does not say whether it is a squawk or an altitude: the interrogation does.
//! The thirteen information positions are kept as one word: slot 1 (C1) is bit 12, slot 13 (D4) is bit 0, the same layout as the Mode S
//! identity field (ID13).

/// Pulse position pitch, us.
pub const SLOT_US: f64 = 1.45;
/// Pulse width, us.
pub const PULSE_US: f64 = 0.45;
/// F2 is the fifteenth position.
pub const SLOT_F2: usize = 14;
/// SPI: 4.35 us after F2.
pub const SLOT_SPI: usize = 17;
/// From F1 to the end of the SPI position, us.
pub const REPLY_US: f64 = 24.65 + PULSE_US;

/// (name, digit 0 A / 1 B / 2 C / 3 D or none, weight) per slot.
const SLOTS: [(&str, i8, u8); 14] = [
    ("F1", -1, 0),
    ("C1", 2, 1),
    ("A1", 0, 1),
    ("C2", 2, 2),
    ("A2", 0, 2),
    ("C4", 2, 4),
    ("A4", 0, 4),
    ("X", -1, 0),
    ("B1", 1, 1),
    ("D1", 3, 1),
    ("B2", 1, 2),
    ("D2", 3, 2),
    ("B4", 1, 4),
    ("D4", 3, 4),
];

pub fn slot_bit(bits: u16, slot: usize) -> bool {
    (1..=13).contains(&slot) && (bits >> (13 - slot)) & 1 != 0
}

pub fn set_slot(bits: u16, slot: usize, on: bool) -> u16 {
    if !(1..=13).contains(&slot) {
        return bits;
    }
    if on {
        bits | 1 << (13 - slot)
    } else {
        bits & !(1 << (13 - slot))
    }
}

pub fn slot_name(slot: usize) -> &'static str {
    if (1..=13).contains(&slot) {
        SLOTS[slot].0
    } else {
        "?"
    }
}

/// The squawk written like its digits: 7700 for A=7 B=7 C=0 D=0.
pub fn squawk_of(bits: u16) -> u32 {
    let mut d = [0u32; 4];
    for (s, &(_, digit, w)) in SLOTS.iter().enumerate().skip(1) {
        if digit >= 0 && slot_bit(bits, s) {
            d[digit as usize] += w as u32;
        }
    }
    d[0] * 1000 + d[1] * 100 + d[2] * 10 + d[3]
}

/// X = 0; digits above 7 are masked to three bits.
pub fn bits_of_squawk(squawk: u32) -> u16 {
    let d = [
        squawk / 1000 % 10,
        squawk / 100 % 10,
        squawk / 10 % 10,
        squawk % 10,
    ];
    let mut b = 0;
    for (s, &(_, digit, w)) in SLOTS.iter().enumerate().skip(1) {
        if digit >= 0 && d[digit as usize] & w as u32 != 0 {
            b = set_slot(b, s, true);
        }
    }
    b
}

/// The Gray part of the altitude, most significant first: D1 D2 D4 A1 A2 A4 B1 B2 B4 (500 ft units).
const GRAY_SLOTS: [usize; 9] = [9, 11, 13, 2, 4, 6, 8, 10, 12];
/// C1 C2 C4 for the 100 ft step 1 to 5 (000 and 111 are not in the code); run backwards in every odd 500 ft block.
const STEP_C: [[bool; 3]; 6] = [
    [false, false, false],
    [false, false, true],
    [false, true, true],
    [false, true, false],
    [true, true, false],
    [true, false, false],
];

/// Pressure altitude in feet (-1200 to 126700), `None` when the bits are not a Gillham code or X is set.
pub fn altitude_of(bits: u16) -> Option<i32> {
    if slot_bit(bits, 7) {
        return None;
    }
    let c = [slot_bit(bits, 1), slot_bit(bits, 3), slot_bit(bits, 5)];
    let mut step = (1..=5).find(|&s| STEP_C[s] == c)? as i32;
    let gray = GRAY_SLOTS
        .iter()
        .fold(0u32, |g, &s| (g << 1) | slot_bit(bits, s) as u32);
    let mut n = 0u32;
    let mut g = gray;
    while g != 0 {
        n ^= g;
        g >>= 1;
    }
    if n & 1 != 0 {
        step = 6 - step;
    }
    let ft = n as i32 * 500 + step * 100 - 1300;
    (-1200..=126_700).contains(&ft).then_some(ft)
}

/// The nearest 100 ft step, clamped to the range; X = 0.
pub fn bits_of_altitude(feet: i32) -> u16 {
    let i = ((feet as f64 + 1200.0) / 100.0).round().clamp(0.0, 1279.0) as u32;
    let n = i / 5;
    let mut step = (i % 5 + 1) as usize;
    if n & 1 != 0 {
        step = 6 - step;
    }
    let gray = n ^ (n >> 1);
    let mut b = 0;
    for (k, &s) in GRAY_SLOTS.iter().enumerate() {
        if (gray >> (8 - k)) & 1 != 0 {
            b = set_slot(b, s, true);
        }
    }
    b = set_slot(b, 1, STEP_C[step][0]);
    b = set_slot(b, 3, STEP_C[step][1]);
    set_slot(b, 5, STEP_C[step][2])
}

pub fn squawk_text(squawk: u32) -> String {
    format!("{:04}", squawk.min(7777))
}

/// 7500 hijack, 7600 radio failure, 7700 general emergency.
pub fn emergency_name(squawk: u32) -> Option<&'static str> {
    match squawk {
        7500 => Some("hijack"),
        7600 => Some("radio failure"),
        7700 => Some("general emergency"),
        _ => None,
    }
}

/// The pulses as "C1 A2 ..." for the detail view.
pub fn pulses_text(bits: u16) -> String {
    let v: Vec<&str> = (1..=13)
        .filter(|&s| slot_bit(bits, s))
        .map(slot_name)
        .collect();
    if v.is_empty() {
        "none".into()
    } else {
        v.join(" ")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn squawk_round_trip_and_id13_layout() {
        for sq in 0..=7777u32 {
            if sq.to_string().chars().any(|c| c > '7') {
                continue;
            }
            let b = bits_of_squawk(sq);
            assert_eq!(squawk_of(b), sq);
            assert_eq!(rusty_air_sdr_adsb::altitude::decode_id13(b as u32), sq as i32);
            assert!(!slot_bit(b, 7));
        }
    }

    #[test]
    fn altitude_round_trip_gray_and_ac13() {
        let mut prev: Option<u16> = None;
        for i in 0..=1279 {
            let ft = i * 100 - 1200;
            let b = bits_of_altitude(ft);
            assert_eq!(altitude_of(b), Some(ft), "{ft}");
            if let Some(p) = prev {
                assert_eq!((p ^ b).count_ones(), 1, "one bit per 100 ft at {ft}");
            }
            prev = Some(b);
            // D1 = 0 below 62,000 ft or so: then the bits are the Mode S AC13 field with M = Q = 0
            if !slot_bit(b, 9) {
                assert_eq!(
                    rusty_air_sdr_adsb::altitude::decode_ac13(b as u32),
                    Some(ft),
                    "{ft}"
                );
            }
        }
        assert_eq!(altitude_of(0), None);
        assert_eq!(altitude_of(set_slot(bits_of_altitude(5000), 7, true)), None);
    }
}
