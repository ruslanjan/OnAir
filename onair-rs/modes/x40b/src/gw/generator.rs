// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Ported from Rivet (GW.java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

//! The generator: GW packets and markers.

use super::*;

pub(super) fn gw_bytes(v: &[i32]) -> String {
    v.iter().map(|x| format!("{:08b}", x & 0xff)).collect()
}

/// A packet: 10, type (4 bits), count bit, subtype (7 bits), six bytes, then 8 more bits.
pub fn gw_packet(ty: i32, count: i32, sub: i32, six: &[i32]) -> String {
    format!(
        "10{:04b}{}{:07b}{}11001010",
        ty & 15,
        count & 1,
        sub & 127,
        gw_bytes(six)
    )
}

pub fn gw_marker(station: i32) -> String {
    let mut f = vec![
        0x55, 0x38, 0xA3, 0x55, 0x55, 0x55, 0x55, 0x55, 0xf2, 0xf2, 0xf2,
    ];
    f.extend([station; 6]);
    f.extend([0xff, 0x55, 0x55]);
    gw_bytes(&f)
}

/// The text characters Rivet knows (the first code of each).
pub fn gw_code(c: u8) -> i32 {
    match c {
        b'0' => 0x60,
        b'1' => 0x20,
        b'2' => 0x40,
        b'3' => 0x00,
        b'4' => 0x70,
        b'5' => 0x30,
        b'6' => 0x50,
        b'7' => 0x10,
        b'8' => 0x68,
        b'9' => 0x28,
        b'<' => 0x78,
        b',' => 0x2e,
        b'.' => 0x5c,
        b'$' => 0x74,
        b'*' => 0x4c,
        b'A' => 0x27,
        b'B' => 0x47,
        b'E' => 0x37,
        b'G' => 0x17,
        b'L' => 0x7f,
        b'N' => 0x5f,
        b'O' => 0x1f,
        b'W' => 0x13,
        _ => 0x60,
    }
}

pub fn text6(s: &str) -> Vec<i32> {
    s.bytes().take(6).map(gw_code).collect()
}

/// A ship MMSI coded as Rivet's displayGW_ShipMMSI reads it.
pub fn gw_ship_mmsi(digits: &str) -> Vec<i32> {
    let base = |c: u8| match c {
        b'3' => 0,
        b'7' => 1,
        b'1' | b'9' => 2,
        b'5' => 3,
        b'2' => 4,
        b'6' => 5,
        b'0' | b'8' => 6,
        _ => 7,
    };
    let alt = |c: u8| c == b'9' || c == b'8';
    let mut d = digits.as_bytes().to_vec();
    d.resize(12.max(d.len()), b'3');
    let mut lo: Vec<i32> = (0..6).map(|a| base(d[2 * a])).collect();
    let mut hi: Vec<i32> = (0..6).map(|a| base(d[2 * a + 1])).collect();
    for a in 0..6 {
        if alt(d[2 * a + 1]) {
            lo[a] |= 8;
        }
        if a < 5 && alt(d[2 * a]) {
            hi[a + 1] |= 8;
        }
    }
    (0..6).map(|a| (hi[a] << 4) | lo[a]).collect()
}

/// Bursts of bits with gaps of silence between them; the low tone is 1.
pub fn gw_signal(bursts: &[String], centre: f64, fs: f64, p: &Path, gap: f64) -> Vec<C32> {
    let (one, zero, t) = (centre - 100.0, centre + 100.0, 1.0 / BAUD);
    let mut x = Vec::new();
    for (k, b) in bursts.iter().enumerate() {
        let seg: Vec<(f64, f64)> = b
            .bytes()
            .map(|c| (if c == b'1' { one } else { zero }, t))
            .collect();
        let q = Path {
            lead: if k == 0 { p.lead } else { gap },
            tail: if k + 1 == bursts.len() { p.tail } else { 0.0 },
            ..*p
        };
        x.extend(tone_seq(&seg, fs, &q));
    }
    x
}

pub fn generator() -> Box<dyn Generator> {
    let b = vec![
        gw_marker(0xfa),
        gw_packet(2, 0, 106, &text6("AB12E3")),
        gw_packet(2, 1, 101, &gw_ship_mmsi("235012389")),
    ];
    let x = gw_signal(&b, 1700.0, RATE, &Path::default(), 0.6);
    Box::new(LoopGen::new(ID, x, sigma_3k(15.0, RATE), 1))
}
