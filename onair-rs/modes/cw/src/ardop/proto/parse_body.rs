// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The body of a frame, checked (Reed-Solomon, CRC or two of three copies); None when it does not pass.
pub fn parse_body(code: u8, body: &[u8]) -> Option<Parsed> {
    let d = frame_def(code)?;
    let need = body_length(code)?;
    if body.len() < need {
        return None;
    }
    let mut o = Parsed::default();
    match d.kind {
        Kind::Id | Kind::ConReq | Kind::Ping => {
            let mut b = body[..16].to_vec();
            o.rs_fixed = rs_correct(&mut b, 4)?;
            o.from = unpacked6(&b[..6]);
            let c = unpacked6(&b[6..12]);
            if d.kind == Kind::Id {
                o.locator = c;
            } else {
                o.to = c;
            }
        }
        Kind::ConAck | Kind::PingAck => {
            let v = &body[..3];
            let best = if v[0] == v[1] || v[0] == v[2] {
                v[0]
            } else if v[1] == v[2] {
                v[1]
            } else {
                return None;
            };
            if d.kind == Kind::ConAck {
                o.leader_ms = Some(best as i32 * 10);
            } else {
                o.snr_db = Some(((best & 0xF8) >> 3) as i32 - 10);
                o.quality = Some((best & 7) as i32 * 10 + 30);
            }
        }
        Kind::Data => {
            let mut b = body[..need].to_vec();
            o.rs_fixed = rs_correct(&mut b, d.rs_bytes)?;
            let dl = d.data_bytes + 1;
            let c = crc16(&b[..dl]);
            if b[dl] != (c >> 8) as u8 || b[dl + 1] != (c as u8) ^ code {
                return None;
            }
            let cnt = (b[0] as usize).min(d.data_bytes);
            o.payload = b[1..1 + cnt].to_vec();
        }
        _ => {}
    }
    Some(o)
}

/// A Maidenhead locator (4 or 6 characters) to the centre of its square.
pub fn locator_lat_lon(g: &str) -> Option<(f64, f64)> {
    let b = g.as_bytes();
    if b.len() < 4 {
        return None;
    }
    let (a, c) = (b[0].to_ascii_uppercase(), b[1].to_ascii_uppercase());
    if !(b'A'..=b'R').contains(&a)
        || !(b'A'..=b'R').contains(&c)
        || !b[2].is_ascii_digit()
        || !b[3].is_ascii_digit()
    {
        return None;
    }
    let mut lon = (a - b'A') as f64 * 20.0 - 180.0 + (b[2] - b'0') as f64 * 2.0;
    let mut lat = (c - b'A') as f64 * 10.0 - 90.0 + (b[3] - b'0') as f64;
    if b.len() >= 6 {
        let (e, f) = (b[4].to_ascii_uppercase(), b[5].to_ascii_uppercase());
        if (b'A'..=b'X').contains(&e) && (b'A'..=b'X').contains(&f) {
            lon += (e - b'A') as f64 / 12.0 + 1.0 / 24.0;
            lat += (f - b'A') as f64 / 24.0 + 1.0 / 48.0;
            return Some((lat, lon));
        }
    }
    Some((lat + 0.5, lon + 1.0))
}
