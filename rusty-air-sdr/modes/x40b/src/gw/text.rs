// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Ported from Rivet (GW.java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

//! The tables: shore stations, characters and MMSI digits.

pub(super) fn station_name(id: i32) -> &'static str {
    match id {
        0xcc => "LFI, Rogaland, Norway & 9MG, Georgetown, Malaysia",
        0xb8 => "HLF, Seoul, South Korea",
        0x9c => "VCS, Halifax, Canada",
        0xae => "KEJ, Honolulu, Hawaii",
        0x5e => "CPK, Santa Cruz, Bolivia",
        0xbe => "A9M, Hamala, Bahrain",
        0x63 => "9HD, Malta",
        0xf0 => "XSV, Tianjin, China",
        0xc9 => "ZLA, Awanui, New Zealand",
        0xd2 => "ZSC, Capetown, RSA",
        0xfa => "KPH, San Francisco, USA",
        0xc6 => "WNU, Slidell Radio, USA",
        0xf6 => "KHF, Agana, Guam",
        0xce => "KFS, Palo Alto, USA",
        0xee => "LSD836, Buenos Aires, Argentina",
        0xde => "SAB, Goeteborg, Sweden",
        0xe3 => "8PO, Bridgetown, Barbados",
        _ => "Unknown",
    }
}

pub(super) fn gw_char(c: i32) -> String {
    match c {
        0x60 => "0",
        0x20 => "1",
        0x40 => "2",
        0x00 => "3",
        0x70 => "4",
        0x30 => "5",
        0x50 => "6",
        0x10 => "7",
        0x68 => "8",
        0x28 => "9",
        0x78 | 0x3e | 0x4e | 0xf8 => "<",
        0x2e | 0x7c => ",",
        0x5c => ".",
        0x74 => "$",
        0x4c => "*",
        0x27 => "A",
        0x47 | 0x3f => "B",
        0x37 | 0x07 => "E",
        0x17 => "G",
        0x7f | 0x63 => "L",
        0x5f => "N",
        0x1f | 0x43 => "O",
        0x13 => "W",
        _ => return format!("[0x{c:x}]"),
    }
    .into()
}

pub(super) fn convert_mmsi(n: i32, alt: bool) -> &'static str {
    match n & 7 {
        0 => "3",
        1 => "7",
        2 => {
            if alt {
                "9"
            } else {
                "1"
            }
        }
        3 => "5",
        4 => "2",
        5 => "6",
        6 => {
            if alt {
                "8"
            } else {
                "0"
            }
        }
        _ => "4",
    }
}

pub(super) fn convert_shore(n: i32, alt: bool) -> &'static str {
    const A: [&str; 8] = ["7", "3", "5", "1", "6", "2", "4", "0"];
    const B: [&str; 8] = ["7", "3", "5", "9", "6", "2", "4", "8"];
    if alt {
        B[(n & 7) as usize]
    } else {
        A[(n & 7) as usize]
    }
}

/// Rivet's displayGW_ShipMMSI / displayGW_ShoreMMSI: per byte the low nibble, then the high one.
pub(super) fn mmsi(m: &[i32], digits: usize, shore: bool) -> String {
    let mut s = String::new();
    for a in 0..6.min(m.len()) {
        let (hn, ln) = ((m[a] & 240) >> 4, m[a] & 15);
        let follow = if a < 5 && a + 1 < m.len() {
            (m[a + 1] & 240) >> 4
        } else {
            0
        };
        s += if shore {
            convert_shore(ln, follow < 8)
        } else {
            convert_mmsi(ln, follow >= 8)
        };
        if s.len() == digits {
            return s;
        }
        s += if shore {
            convert_shore(hn, ln < 8)
        } else {
            convert_mmsi(hn, ln >= 8)
        };
        if s.len() == digits {
            return s;
        }
    }
    s
}

pub(super) fn bytes_from(s: &[u8], start: usize) -> Vec<i32> {
    let mut v = Vec::new();
    let mut i = start;
    while i + 8 <= s.len() {
        v.push(
            s[i..i + 8]
                .iter()
                .fold(0, |a, &c| (a << 1) | (c == b'1') as i32),
        );
        i += 8;
    }
    v
}
