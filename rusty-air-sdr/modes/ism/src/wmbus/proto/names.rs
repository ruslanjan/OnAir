// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Manufacturers, device types and the C and CI fields.

pub fn mfr_to_string(m: u16) -> String {
    [(m >> 10) & 31, (m >> 5) & 31, m & 31]
        .iter()
        .map(|&v| (v as u8 + 64) as char)
        .collect()
}

pub fn mfr_code(t: &str) -> u16 {
    let b = t.as_bytes();
    let g = |i: usize| (b.get(i).copied().unwrap_or(64).wrapping_sub(64) & 31) as u16;
    (g(0) << 10) | (g(1) << 5) | g(2)
}

pub fn device_type_name(t: u8) -> &'static str {
    match t {
        0x00 => "other",
        0x01 => "oil",
        0x02 => "electricity",
        0x03 => "gas",
        0x04 => "heat (outlet)",
        0x05 => "steam",
        0x06 => "warm water",
        0x07 => "water",
        0x08 => "heat cost allocator",
        0x09 => "compressed air",
        0x0A => "cooling (outlet)",
        0x0B => "cooling (inlet)",
        0x0C => "heat (inlet)",
        0x0D => "heat / cooling",
        0x0E => "bus / system",
        0x0F => "unknown",
        0x15 => "hot water",
        0x16 => "cold water",
        0x17 => "dual water",
        0x18 => "pressure",
        0x19 => "A/D converter",
        0x1A => "smoke detector",
        0x1B => "room sensor",
        0x1C => "gas detector",
        0x20 => "breaker (electricity)",
        0x21 => "valve (gas or water)",
        0x25 => "customer unit",
        0x28 => "waste water",
        0x29 => "garbage",
        0x2A => "carbon dioxide",
        0x31 => "communication controller",
        0x32 => "unidirectional repeater",
        0x33 => "bidirectional repeater",
        0x36 => "radio converter (system)",
        0x37 => "radio converter (meter)",
        _ => "reserved",
    }
}

/// The 8-digit BCD address (bytes in little-endian order).
pub fn bcd_id(b: &[u8]) -> String {
    let mut s = String::with_capacity(8);
    for i in 0..4 {
        let v = b[3 - i];
        s.push((b'0' + ((v >> 4) & 15) % 10) as char);
        s.push((b'0' + (v & 15) % 10) as char);
    }
    s
}

pub fn c_name(c: u8) -> &'static str {
    match c {
        0x44 => "SND-NR (send, no reply)",
        0x46 => "SND-IR (installation)",
        0x47 => "ACC-NR (access)",
        0x48 => "ACC-DMD (demand)",
        0x08 => "RSP-UD (response)",
        0x40 => "SND-NKE",
        0x43 | 0x53 | 0x73 => "SND-UD (send user data)",
        0x5A | 0x7A => "REQ-UD1",
        0x5B | 0x7B => "REQ-UD2",
        _ => "other",
    }
}

pub fn ci_name(ci: u8) -> &'static str {
    match ci {
        0x72 => "long header, variable data",
        0x7A => "short header, variable data",
        0x78 => "variable data, no header",
        0x7B => "compact data, short header",
        0x79 => "compact data, no header",
        0x8C => "extended link layer (short)",
        0x8D => "extended link layer (with payload CRC)",
        0x51 => "data send",
        0x52 => "selection of slaves",
        0x70 => "application error",
        0x71 => "alarm",
        0x69..=0x6B => "reduced format",
        0x90 => "authentication / fragmentation",
        0xA0..=0xB7 => "manufacturer specific",
        _ => "other",
    }
}
