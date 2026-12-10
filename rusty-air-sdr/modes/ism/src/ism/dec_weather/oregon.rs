// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Written from rtl_433 (GPL-2.0-or-later) src/devices/oregon_scientific.c. The formats, checks and constants are theirs.
// Port of core/src/ism/ism_dec_weather.cpp.

//! Oregon Scientific sensors.

use super::*;

pub fn os_temp(m: &[u8]) -> f64 {
    let mut t = (((m[5] >> 4) as i32 * 100)
        + ((m[4] & 0x0f) as i32 * 10)
        + ((m[4] >> 4) & 0x0f) as i32) as f64
        / 10.0;
    t += (m[5] & 0x07) as f64 * 100.0;
    if m[5] & 0x08 != 0 { -t } else { t }
}

pub fn os_hum(m: &[u8]) -> i32 {
    ((m[6] & 0x0f) as i32 * 10) + (m[6] >> 4) as i32
}

pub fn os_checksum(m: &[u8], idx: usize) -> bool {
    let mut sum: u32 = 0;
    let mut i = 0;
    while i + 1 < idx {
        sum += (m[i >> 1] >> 4) as u32 + (m[i >> 1] & 0x0f) as u32;
        i += 2;
    }
    let chk: u32 = if idx & 1 != 0 {
        sum += (m[idx >> 1] >> 4) as u32;
        (m[idx >> 1] & 0x0f) as u32 | (m[(idx + 1) >> 1] & 0xf0) as u32
    } else {
        (m[idx >> 1] >> 4) as u32 | (((m[idx >> 1] & 0x0f) as u32) << 4)
    };
    (sum & 0xff) == chk
}

/// oregon_scientific.c: v2.1 THGR122N / THGR228N / THGR968 and v3 THGR810 (Manchester, sum of nibbles).
pub fn oregon(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let r0 = b.row(0);
    // v2.1
    if (r0[1] == 0x55 && r0[2] == 0x55) || (r0[1] == 0xAA && r0[2] == 0xAA) {
        let mut db = Bits::new();
        let sync =
            ((r0[3] as u32) << 24) | ((r0[4] as u32) << 16) | ((r0[5] as u32) << 8) | r0[6] as u32;
        let mut found = false;
        for k in 0..8 {
            let mask = 0xffff_0000u32 >> k;
            let (p1, p2) = (0x5599_0000u32 >> k, 0xaa99_0000u32 >> k);
            if sync & mask != p1 && sync & mask != p2 {
                continue;
            }
            manchester(b, 0, k + 40, &mut db, 173);
            found = true;
            break;
        }
        if !found {
            return;
        }
        let bits = db.n[0];
        let mut m = db.row(0);
        for v in m.iter_mut().take(bits.div_ceil(8)) {
            *v = reflect4(*v);
        }
        let sid = ((m[0] as u32) << 8) | m[1] as u32;
        if sid == 0x1d20 || sid == 0x1d30 {
            if !((bits == 68 || bits == 76) && os_checksum(&m, 15)) {
                return;
            }
            let model = if sid == 0x1d30 {
                "Oregon-THGR968"
            } else if bits == 76 {
                "Oregon-THGR122N"
            } else {
                "Oregon-THGR228N"
            };
            let id = ((m[2] & 0x0f) | (m[3] & 0xf0)) as u32;
            let mut rd = Reading::new(model, "Weather", id.to_string(), "CHECKSUM");
            rd.channel = ((m[2] >> 4) & 0x0f) as i32;
            rd.battery = i32::from((m[3] >> 2) & 1 == 0);
            rd.add("Temperature", os_temp(&m), "C", 2);
            rd.add("Humidity", os_hum(&m) as f64, "%", 0);
            out.push(rd);
        }
        return;
    }
    // v3
    if ((r0[0] & 0xf) != 0x0f || r0[1] != 0xff || (r0[2] & 0xc0) != 0xc0)
        && ((r0[0] & 0xf) != 0x00 || r0[1] != 0x00 || (r0[2] & 0xc0) != 0x00)
    {
        return;
    }
    const PAT: [u8; 2] = [0x00, 0x05];
    let pos = b.search(0, 0, &PAT, 16) + 16;
    if pos > b.n[0] || b.n[0] - pos < 56 {
        return;
    }
    let len = b.n[0] - pos;
    if len > 44 * 8 {
        return;
    }
    let mut m = [0u8; 44];
    b.extract(0, pos, &mut m, len);
    for v in m.iter_mut().take(len.div_ceil(8)) {
        *v = reflect4(*v);
    }
    let sid = ((m[0] as u32) << 8) | m[1] as u32;
    if (sid & 0xf0ff) == 0xf024 || sid == 0xf8b4 {
        if !os_checksum(&m, 15) {
            return;
        }
        if (m[5] >> 4) & 0x0F > 9
            || m[4] & 0x0F > 9
            || (m[4] >> 4) & 0x0F > 9
            || m[6] & 0x0F > 9
            || (m[6] >> 4) & 0x0F > 9
        {
            return;
        }
        let tc = os_temp(&m);
        if !(-50.0..=70.0).contains(&tc) {
            return;
        }
        let id = ((m[2] & 0x0f) | (m[3] & 0xf0)) as u32;
        let mut rd = Reading::new("Oregon-THGR810", "Weather", id.to_string(), "CHECKSUM");
        rd.channel = ((m[2] >> 4) & 0x0f) as i32;
        rd.battery = i32::from((m[3] >> 2) & 1 == 0);
        rd.add("Temperature", tc, "C", 2);
        rd.add("Humidity", os_hum(&m) as f64, "%", 0);
        out.push(rd);
    }
}
