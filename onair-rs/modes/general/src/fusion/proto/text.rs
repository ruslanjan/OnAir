// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Text fields, GPS blocks and radio names.

/// Printable ASCII, trailing spaces removed, NUL as space, others as '.'.
pub fn trim_field(p: &[u8]) -> String {
    let s: String = p
        .iter()
        .map(|&c| {
            if (32..127).contains(&c) {
                c as char
            } else if c == 0 {
                ' '
            } else {
                '.'
            }
        })
        .collect();
    s.trim_end().to_owned()
}

pub fn pad_field(s: &str, n: usize) -> Vec<u8> {
    let mut v: Vec<u8> = s.bytes().take(n).collect();
    v.resize(n, b' ');
    v
}

/// Fusion GPS in the slow data (tags 0x22 0x62 or 0x47 0x64, packed digit latitude and longitude, the radio model byte; layout as
/// in Jonathan Naylor's YSFGateway): (lat, lon, radio).
pub fn gps_parse(b: &[u8]) -> Option<(f64, f64, String)> {
    let n = b.len();
    if n < 15 || !((b[1] == 0x22 && b[2] == 0x62) || (b[1] == 0x47 && b[2] == 0x64)) {
        return None;
    }
    let mut end = None;
    for i in (1..n - 1).rev() {
        if b[i] != 0x03 {
            continue;
        }
        let c = b[..=i].iter().fold(0u8, |a, &x| a.wrapping_add(x));
        if c == b[i + 1] {
            end = Some(i);
            break;
        }
    }
    if end? < 14 {
        return None;
    }
    if (5..=10).any(|i| !matches!(b[i] >> 4, 5 | 3)) {
        return None;
    }
    let dig = |x: u8| u32::from(x & 15);
    let la_d = dig(b[5]) * 10 + dig(b[6]);
    let la_m = dig(b[7]) * 10 + dig(b[8]);
    let la_f = dig(b[9]) * 10 + dig(b[10]);
    if la_d > 89 || la_m > 59 || la_f > 99 {
        return None;
    }
    let lat_s = if b[8] >> 4 == 5 { 1.0 } else { -1.0 };
    let lon_s = if b[10] >> 4 == 3 { 1.0 } else { -1.0 };
    let v = b[11];
    let lo_d = if b[9] >> 4 == 5 {
        match v {
            0x76..=0x7F => i32::from(v) - 0x76,
            0x6C..=0x75 => 100 + i32::from(v) - 0x6C,
            0x26..=0x6B => 110 + i32::from(v) - 0x26,
            _ => -1,
        }
    } else if (0x26..=0x7F).contains(&v) {
        10 + i32::from(v) - 0x26
    } else {
        -1
    };
    let m = b[12];
    let lo_m = match m {
        0x58..=0x61 => i32::from(m) - 0x58,
        0x26..=0x57 => 10 + i32::from(m) - 0x26,
        _ => -1,
    };
    let fr = if (0x1C..=0x7F).contains(&b[13]) {
        i32::from(b[13]) - 0x1C
    } else {
        -1
    };
    if lo_d < 0 || lo_m < 0 || !(0..=99).contains(&fr) || lo_d > 179 || lo_m > 59 {
        return None;
    }
    let lat = lat_s * (f64::from(la_d) + (f64::from(la_m) + f64::from(la_f) * 0.01) / 60.0);
    let lon = lon_s * (f64::from(lo_d) + (f64::from(lo_m) + f64::from(fr) * 0.01) / 60.0);
    Some((lat, lon, radio_name(b[4])))
}

pub fn radio_name(b: u8) -> String {
    match b {
        0x20 => "DR-2X".into(),
        0x24 => "FT-1D".into(),
        0x25 => "FTM-400D".into(),
        0x26 => "DR-1X".into(),
        0x27 => "FT-991A".into(),
        0x28 => "FT-2D".into(),
        0x29 => "FTM-100D".into(),
        0x30 => "FT-3D".into(),
        0x31 => "FTM-300D".into(),
        0x33 => "FT-5D".into(),
        _ => format!("0x{b:02X}"),
    }
}

/// A GPS block that [`gps_parse`] reads (for the test signal).
pub fn gps_block(lat: f64, lon: f64, radio: u8) -> Vec<u8> {
    let mut b = vec![0u8; 16];
    b[1] = 0x22;
    b[2] = 0x62;
    b[3] = 0x00;
    b[4] = radio;
    let (la, lo) = (lat.abs(), lon.abs());
    let la_d = la as u32;
    let la_mm = ((la - f64::from(la_d)) * 6000.0).round() as u32; // minutes * 100
    let (la_m, la_f) = ((la_mm / 100).min(59), la_mm % 100);
    let lo_d = lo as u32;
    let lo_mm = ((lo - f64::from(lo_d)) * 6000.0).round() as u32;
    let (lo_m, lo_f) = ((lo_mm / 100).min(59), lo_mm % 100);
    let hi_lon = if (10..100).contains(&lo_d) {
        0x30
    } else {
        0x50
    };
    b[5] = 0x50 | (la_d / 10) as u8;
    b[6] = 0x50 | (la_d % 10) as u8;
    b[7] = 0x50 | (la_m / 10) as u8;
    b[8] = (if lat >= 0.0 { 0x50 } else { 0x30 }) | (la_m % 10) as u8;
    b[9] = hi_lon | (la_f / 10) as u8;
    b[10] = (if lon >= 0.0 { 0x30 } else { 0x50 }) | (la_f % 10) as u8;
    b[11] = match lo_d {
        0..=9 => 0x76 + lo_d as u8,
        10..=99 => 0x26 + (lo_d - 10) as u8,
        100..=109 => 0x6C + (lo_d - 100) as u8,
        _ => 0x26 + (lo_d.min(179) - 110) as u8,
    };
    b[12] = if lo_m < 10 {
        0x58 + lo_m as u8
    } else {
        0x26 + (lo_m - 10) as u8
    };
    b[13] = 0x1C + lo_f as u8;
    b[14] = 0x03;
    b[15] = b[..15].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    b
}
