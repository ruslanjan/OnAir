// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn parse_lct(d: &[u8]) -> Option<LctHeader> {
    if d.len() < 8 {
        return None;
    }
    let mut h = LctHeader {
        version: d[0] >> 4,
        ..Default::default()
    };
    if h.version != 1 {
        return None;
    }
    let c = ((d[0] >> 2) & 3) as usize;
    h.psi = d[0] & 3;
    let s = (d[1] >> 7) as usize;
    let o = ((d[1] >> 5) & 3) as usize;
    let hh = ((d[1] >> 4) & 1) as usize;
    h.close_session = d[1] & 2 != 0;
    h.close_object = d[1] & 1 != 0;
    let hl = d[2] as usize * 4;
    h.codepoint = d[3];
    if hl < 8 || hl > d.len() {
        return None;
    }
    let mut p = 4 + (c + 1) * 4;
    let tsi_bytes = s * 4 + hh * 2;
    let toi_bytes = o * 4 + hh * 2;
    if p + tsi_bytes + toi_bytes > hl {
        return None;
    }
    for i in 0..tsi_bytes {
        h.tsi = (h.tsi << 8) | d[p + i] as u64;
    }
    p += tsi_bytes;
    for i in 0..toi_bytes {
        // wider than 64 bits: the low 64 bits
        h.toi = (h.toi << 8) | d[p + i] as u64;
    }
    p += toi_bytes;
    h.tsi_bits = tsi_bytes as u32 * 8;
    h.toi_bits = toi_bytes as u32 * 8;
    while p < hl {
        let het = d[p];
        let mut len = 4;
        if het < 128 {
            if p + 1 >= hl {
                return None;
            }
            len = d[p + 1] as usize * 4;
            if len < 4 {
                return None;
            }
        }
        if p + len > hl {
            return None;
        }
        if het == 192 {
            h.fdt_instance =
                Some(((d[p + 1] as u32 & 15) << 16) | ((d[p + 2] as u32) << 8) | d[p + 3] as u32);
        } else if het == 64 && len >= 8 {
            let mut l = 0u64;
            for i in 0..6 {
                l = (l << 8) | d[p + 2 + i] as u64;
            }
            let (e, b) = if len >= 12 {
                (
                    u16::from_be_bytes([d[p + 8], d[p + 9]]) as u32,
                    u16::from_be_bytes([d[p + 10], d[p + 11]]) as u32,
                )
            } else {
                (0, 0)
            };
            h.fti = Some((l, e, b));
        }
        p += len;
    }
    h.header_len = hl;
    Some(h)
}
