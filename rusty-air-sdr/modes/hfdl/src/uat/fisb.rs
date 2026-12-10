// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FIS-B products of the UAT uplink (RTCA DO-358B): short product names, the text shown for a payload, the global
//! block NEXRAD products (63 regional, 64 CONUS; run-length and empty-block bitmap encodings) and the TWGO text and
//! graphic overlay records (NOTAM, AIRMET, SIGMET, G-AIRMET). Port of the C++ `uat_nexrad`, `uat_twgo` and
//! `uat_fisb_view`.

use std::fmt::Write;

/// The short name the product list shows.
pub fn product_name(id: u16) -> String {
    match id {
        0 => "METAR".into(),
        1 => "TAF".into(),
        2 => "NEXRAD".into(),
        8 => "AIRMET".into(),
        10 => "SIGMET".into(),
        12 => "GAIRMET".into(),
        413 => "Winds aloft".into(),
        _ => format!("FIS-B {id}"),
    }
}

fn is_text_product(id: u16) -> bool {
    matches!(id, 0 | 1 | 8 | 10 | 12)
}

fn printable(d: &[u8]) -> bool {
    d.iter()
        .all(|&c| c == b'\r' || c == b'\n' || c == b'\t' || (0x20..0x7F).contains(&c))
}

/// 16 bytes a line, each line starting with its offset.
pub fn hex_view(d: &[u8]) -> String {
    let mut s = String::new();
    for (i, b) in d.iter().enumerate() {
        if i % 16 == 0 {
            if i > 0 {
                s.push('\n');
            }
            let _ = write!(s, "{i:04X}:");
        }
        let _ = write!(s, " {b:02X}");
    }
    s
}

/// The text of a payload: the text itself for a printable text product, a hex view otherwise.
pub fn payload_text(id: u16, d: &[u8]) -> String {
    if d.is_empty() {
        return String::new();
    }
    if !is_text_product(id) || !printable(d) {
        return hex_view(d);
    }
    String::from_utf8_lossy(d)
        .trim_end_matches(['\r', '\n', ' '])
        .to_owned()
}

/// Six-bit DLAC text (the C++ `uatDlacToText`: control codes dropped, a tab followed by a count of spaces).
pub fn dlac_to_text(d: &[u8]) -> String {
    const A: &[u8; 64] =
        b"\x01ABCDEFGHIJKLMNOPQRSTUVWXYZ\x01\t\x01\n| !\"#$%&'()*+,-./0123456789:;<=>?";
    let mut out = String::new();
    let mut have = 0;
    let mut acc: u32 = 0;
    let mut tab = false;
    for &b in d {
        acc = (acc << 8) | b as u32;
        have += 8;
        while have >= 6 {
            let c = ((acc >> (have - 6)) & 63) as usize;
            have -= 6;
            if tab {
                tab = false;
                out.extend(std::iter::repeat_n(' ', c));
            } else if A[c] == b'\t' {
                tab = true;
            } else if A[c] != 1 {
                out.push(A[c] as char);
            }
        }
        acc &= (1 << have) - 1;
    }
    out
}

// ---------------------------------------------------------------- NEXRAD

const RING: u32 = 450;
const BLOCK_H: f64 = 4.0 / 60.0;
const BLOCK_W: f64 = 48.0 / 60.0;
const WIDE_FROM: u32 = 405_000;

/// One NEXRAD block: 4 rows of 32 bins, west to east, north row first.
#[derive(Clone, Debug, PartialEq)]
pub struct NexradBlock {
    pub product: u16,
    pub block: u32,
    /// Degrees; longitude 0..360 east as the block numbers give it.
    pub lat_north: f64,
    pub lon_west: f64,
    pub lat_size: f64,
    pub lon_size: f64,
    /// Intensity 0..7.
    pub bins: [u8; 128],
}

fn place(product: u16, num: u32, sf: u8, south: bool) -> NexradBlock {
    let sc = match sf {
        1 => 5.0,
        2 => 9.0,
        _ => 1.0,
    };
    let bn = if num >= WIDE_FROM { num & !1 } else { num };
    let raw_lat = BLOCK_H * (bn / RING) as f64;
    NexradBlock {
        product,
        block: bn,
        lat_north: if south { -raw_lat } else { raw_lat + BLOCK_H },
        lon_west: (bn % RING) as f64 * BLOCK_W,
        lat_size: BLOCK_H * sc,
        lon_size: if bn >= WIDE_FROM {
            2.0 * BLOCK_W
        } else {
            BLOCK_W
        } * sc,
        bins: [0; 128],
    }
}

/// Decodes a NEXRAD payload (products 63 and 64) into blocks; `false` for other products or a malformed payload.
pub fn nexrad_decode(product: u16, d: &[u8], out: &mut Vec<NexradBlock>) -> bool {
    if (product != 63 && product != 64) || d.len() < 3 {
        return false;
    }
    let rle = d[0] & 0x80 != 0;
    let south = d[0] & 0x40 != 0;
    let sf = (d[0] >> 4) & 3;
    let num = ((d[0] as u32 & 0x0f) << 16) | ((d[1] as u32) << 8) | d[2] as u32;
    if rle {
        let mut b = place(product, num, sf, south);
        let mut bin = 0;
        for &v in &d[3..] {
            if bin >= 128 {
                break;
            }
            let run = (v >> 3) as usize + 1;
            for _ in 0..run {
                if bin >= 128 {
                    break;
                }
                b.bins[bin] = v & 7;
                bin += 1;
            }
        }
        if bin != 128 {
            return false;
        }
        out.push(b);
        return true;
    }
    if d.len() < 4 {
        return false;
    }
    let l = (d[3] & 15) as usize;
    if 4 + l > d.len() {
        return false;
    }
    let ring_size = if num >= WIDE_FROM { 225 } else { RING };
    let fill = if product == 64 { 1 } else { 0 };
    let step = if num >= WIDE_FROM { 2 } else { 1 };
    let base = (num / RING) * RING;
    let ring_block = |off: u32| base + (((num - base) / step + off) % ring_size) * step;
    let mut emit = |bn: u32| {
        let mut b = place(product, bn, sf, south);
        b.bins = [fill; 128];
        out.push(b);
    };
    emit(num);
    for j in 0..4 {
        if d[3] & (0x10 << j) != 0 {
            emit(ring_block(j + 1));
        }
    }
    for i in 0..l {
        let m = d[4 + i];
        for j in 0..8u32 {
            if m & (1 << j) != 0 {
                emit(ring_block(8 * (i as u32 + 1) + j - 3));
            }
        }
    }
    true
}

/// A run-length NEXRAD payload of a block (the test signal).
pub fn nexrad_encode_rle(b: &NexradBlock, scale: u8, south: bool) -> Vec<u8> {
    let mut out = vec![
        0x80 | if south { 0x40 } else { 0 } | ((scale & 3) << 4) | ((b.block >> 16) & 15) as u8,
        (b.block >> 8) as u8,
        b.block as u8,
    ];
    let mut i = 0;
    while i < 128 {
        let mut r = 1;
        while i + r < 128 && b.bins[i + r] == b.bins[i] && r < 32 {
            r += 1;
        }
        out.push((((r - 1) << 3) as u8) | (b.bins[i] & 7));
        i += r;
    }
    out
}

// ---------------------------------------------------------------- TWGO

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OverlayPoint {
    pub lat: f64,
    pub lon: f64,
    pub alt_ft: i32,
}

/// One graphic overlay record.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Overlay {
    pub report_number: u32,
    pub report_year: u32,
    pub record_id: u32,
    pub geometry: u32,
    pub object_type: u32,
    pub object_status: u32,
    pub label: String,
    pub pts: Vec<OverlayPoint>,
    pub radius_nm: f64,
}

fn wrap(v: f64, half: f64) -> f64 {
    if v > half { v - 2.0 * half } else { v }
}

/// Decodes a TWGO payload (format 2 text records, format 8 overlay records); `None` when the format is not one of those
/// or no record could be read.
pub fn twgo_decode(product: u16, d: &[u8], ov: &mut Vec<Overlay>) -> Option<String> {
    let n = d.len();
    if n < 6 {
        return None;
    }
    let fmt = d[0] >> 4;
    let count = d[1] >> 4;
    if fmt != 2 && fmt != 8 {
        return None;
    }
    let loc = dlac_to_text(&d[2..5]);
    let mut p = 6usize;
    let mut t = String::new();
    for _ in 0..count {
        if p + 5 > n {
            break;
        }
        if fmt == 2 {
            let len = ((d[p] as usize) << 8) | d[p + 1] as usize;
            if len < 5 || p + len > n {
                break;
            }
            let number = ((d[p + 2] as u32) << 6) | (d[p + 3] as u32 >> 2);
            let status = (d[p + 4] >> 2) & 1;
            let body = dlac_to_text(&d[p + 5..p + len]);
            let _ = writeln!(
                t,
                "[{loc} #{number}{}] {body}",
                if status != 0 { "" } else { " cancelled" }
            );
            p += len;
            continue;
        }
        let len = ((d[p] as usize) << 2) | (d[p + 1] as usize >> 6);
        if len < 7 || p + len > n {
            break;
        }
        let end = p + len;
        let mut o = Overlay {
            report_number: (((d[p + 1] & 0x3F) as u32) << 8) | d[p + 2] as u32,
            report_year: (d[p + 3] >> 1) as u32,
            record_id: ((d[p + 4] >> 1) & 15) as u32 + 1,
            ..Default::default()
        };
        let label_flag = d[p + 4] & 1;
        let mut q = p + 5;
        if label_flag != 0 {
            if q + 9 > end {
                break;
            }
            o.label = dlac_to_text(&d[q..q + 9]);
            q += 9;
        } else {
            q += 2;
        }
        if q + 2 > end {
            break;
        }
        let a = d[q];
        let bb = d[q + 1];
        q += 2;
        let qual = (a >> 6) & 1 != 0;
        let param = (a >> 5) & 1 != 0;
        o.object_type = (bb >> 4) as u32;
        o.object_status = (bb & 15) as u32;
        if product == 14 && qual {
            q += 3;
        }
        if param {
            q += 2;
        }
        if q + 2 > end {
            break;
        }
        let appl = d[q] >> 6;
        let dtf = (d[q] >> 4) & 3;
        o.geometry = (d[q] & 15) as u32;
        q += 1;
        let n_vert = (d[q] & 0x3F) as usize + 1;
        q += 1;
        let dt = match dtf {
            1 => 4,
            2 => 3,
            3 => 2,
            _ => 0,
        };
        if appl == 1 || appl == 2 {
            q += dt;
        } else if appl == 3 {
            q += 2 * dt;
        }
        match o.geometry {
            3 | 4 | 9..=12 => {
                if q + 6 * n_vert > end {
                    break;
                }
                for v in 0..n_vert {
                    let g = &d[q + 6 * v..q + 6 * v + 6];
                    let lon_r = ((g[0] as u32) << 11) | ((g[1] as u32) << 3) | (g[2] as u32 >> 5);
                    let lat_r =
                        (((g[2] & 0x1F) as u32) << 14) | ((g[3] as u32) << 6) | (g[4] as u32 >> 2);
                    let alt = (((g[4] & 3) as i32) << 8) | g[5] as i32;
                    o.pts.push(OverlayPoint {
                        lon: wrap(lon_r as f64 * 360.0 / 524288.0, 180.0),
                        lat: wrap(lat_r as f64 * 360.0 / 524288.0, 90.0),
                        alt_ft: alt * 100,
                    });
                }
            }
            7 | 8 => {
                if q + 14 * n_vert > end {
                    break;
                }
                for v in 0..n_vert {
                    let g = &d[q + 14 * v..q + 14 * v + 14];
                    let lon_b = ((g[0] as u32) << 10) | ((g[1] as u32) << 2) | (g[2] as u32 >> 6);
                    let lat_b =
                        (((g[2] & 0x3F) as u32) << 12) | ((g[3] as u32) << 4) | (g[4] as u32 >> 4);
                    o.pts.push(OverlayPoint {
                        lon: wrap(lon_b as f64 * 360.0 / 262144.0, 180.0),
                        lat: wrap(lat_b as f64 * 360.0 / 262144.0, 90.0),
                        alt_ft: (g[9] >> 1) as i32 * 500,
                    });
                    o.radius_nm = ((((g[10] & 3) as u32) << 7) | (g[11] as u32 >> 1)) as f64 * 0.2;
                }
            }
            0 => {}
            _ => {
                p += len;
                continue;
            }
        }
        let _ = write!(
            t,
            "[{loc} #{}] overlay {}, {} points",
            o.report_number,
            o.record_id,
            o.pts.len()
        );
        if let Some(p0) = o.pts.first() {
            let _ = write!(t, " from {:.4} {:.4}", p0.lat, p0.lon);
            if o.radius_nm > 0.0 {
                let _ = write!(t, ", radius {:.1} NM", o.radius_nm);
            }
        }
        t.push('\n');
        ov.push(o);
        p += len;
    }
    let t = t.trim_end_matches('\n');
    if t.is_empty() {
        None
    } else {
        Some(t.to_owned())
    }
}
