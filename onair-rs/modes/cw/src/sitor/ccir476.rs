// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CCIR 476 / ITU-R M.476 7-unit code (four marks in seven), the FEC (mode B) slot layout and the text encoder (port of
//! the code parts of core/src/marine/marine_navtex.cpp). The table follows ITU-R M.476 / M.625 as published by fldigi
//! (src/navtex/navtex.cxx); where national variants differ the international alphabet no. 2 is used.

pub const ALPHA: u8 = 0x0F;
pub const BETA: u8 = 0x33;
pub const REP: u8 = 0x66;
pub const LTRS: u8 = 0x5A;
pub const FIGS: u8 = 0x36;
pub const SPARE: u8 = 0x6A;
pub const SPACE: u8 = 0x5C;
pub const CR: u8 = 0x78;
pub const LF: u8 = 0x6C;

const ROWS: [(u8, u8, u8); 29] = [
    (0x17, b'J', 0),
    (0x1B, b'F', b'!'),
    (0x1D, b'C', b':'),
    (0x1E, b'K', b'('),
    (0x27, b'W', b'2'),
    (0x2B, b'Y', b'6'),
    (0x2D, b'P', b'0'),
    (0x2E, b'Q', b'1'),
    (0x35, b'G', b'&'),
    (0x39, b'M', b'.'),
    (0x3A, b'X', b'/'),
    (0x3C, b'V', b'='),
    (0x47, b'A', b'-'),
    (0x4B, b'S', b'\''),
    (0x4D, b'I', b'8'),
    (0x4E, b'U', b'7'),
    (0x53, b'D', b'$'),
    (0x55, b'R', b'4'),
    (0x56, b'E', b'3'),
    (0x59, b'N', b','),
    (0x5C, b' ', b' '),
    (0x63, b'Z', b'+'),
    (0x65, b'L', b')'),
    (0x69, b'H', b'#'),
    (0x6C, b'\n', b'\n'),
    (0x71, b'O', b'9'),
    (0x72, b'B', b'?'),
    (0x74, b'T', b'5'),
    (0x78, b'\r', b'\r'),
];

pub fn valid(code: u8) -> bool {
    code < 128 && code.count_ones() == 4
}

pub fn is_control(c: u8) -> bool {
    matches!(c, ALPHA | BETA | REP | LTRS | FIGS | SPARE)
}

/// The character of a code in the letter or figure set (0: none or bell).
pub fn char_of(code: u8, figs: bool) -> u8 {
    ROWS.iter()
        .find(|r| r.0 == code)
        .map(|r| if figs { r.2 } else { r.1 })
        .unwrap_or(0)
}

pub fn code_of(c: u8, figs: bool) -> Option<u8> {
    let c = c.to_ascii_uppercase();
    ROWS.iter()
        .find(|r| c != 0 && if figs { r.2 == c } else { r.1 == c })
        .map(|r| r.0)
}

/// Text -> codes, with the letter / figure shifts.
pub fn encode(text: &str) -> Vec<u8> {
    let mut out = vec![LTRS];
    let mut figs = false;
    for c in text.bytes() {
        let c = c.to_ascii_uppercase();
        match c {
            b'\n' => {
                out.extend([CR, LF, if figs { FIGS } else { LTRS }]);
            }
            b'\r' => {}
            b' ' | b'\t' => out.push(SPACE),
            b'A'..=b'Z' => {
                if figs {
                    out.push(LTRS);
                    figs = false;
                }
                if let Some(k) = code_of(c, false) {
                    out.push(k);
                }
            }
            _ => {
                if let Some(k) = code_of(c, true) {
                    if !figs {
                        out.push(FIGS);
                        figs = true;
                    }
                    out.push(k);
                }
            }
        }
    }
    out
}

/// FEC mode B: DX characters (None = idle) -> the codes on the air, DX at even places, the retransmission five places
/// later at odd places (beta / alpha where there is nothing).
pub fn sitor_b_slots(tok: &[Option<u8>]) -> Vec<u8> {
    let n = tok.len() + 2;
    let mut out = vec![0u8; 2 * n];
    for j in 0..n {
        out[2 * j] = tok.get(j).copied().flatten().unwrap_or(BETA);
        out[2 * j + 1] = if j >= 2 {
            tok[j - 2].unwrap_or(ALPHA)
        } else {
            ALPHA
        };
    }
    out
}

/// Codes -> bits, least significant first.
pub fn codes_to_bits(codes: &[u8]) -> Vec<u8> {
    codes
        .iter()
        .flat_map(|&c| (0..7).map(move |i| (c >> i) & 1))
        .collect()
}
