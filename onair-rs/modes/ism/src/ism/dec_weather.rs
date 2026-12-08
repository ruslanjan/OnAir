// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Device decoders for weather stations (Nexus, Rubicson, LaCrosse TX141, Acurite, Fine Offset WH1080, Ambient F007TH, Oregon).
//!
//! Written from rtl_433 (GPL-2.0-or-later) src/devices/: nexus.c, rubicson.c, generic_temperature_sensor.c, lacrosse_tx141x.c,
//! acurite.c, fineoffset_wh1080.c, ambient_weather.c, oregon_scientific.c. The formats, checks and constants are theirs.
//! Port of core/src/ism/ism_dec_weather.cpp.

use super::bits::*;
use super::proto::{Ctx, Out, Reading};

fn i16s(hi: u8, lo: u8, shl_hi: u32, shl_lo: u32) -> i32 {
    ((((hi as u32) << shl_hi) | ((lo as u32) << shl_lo)) as u16 as i16) as i32
}

/// nexus.c: Nexus, FreeTec NC-7345, NX-3980, Solight TE82S, TFA 30.3209 (36 bits PPM, no check: a row repeated 3 times).
pub fn nexus(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let Some(r) = b.find_repeated_row(3, 36) else {
        return;
    };
    if b.n[r] > 37 {
        return;
    }
    let m = b.row(r);
    if m[3] & 0xf0 != 0xf0 {
        return;
    }
    if (m[0] == 0 && m[2] == 0 && m[3] == 0) || (m[0] == 0xff && m[2] == 0xff && m[3] == 0xff) {
        return;
    }
    if m[1] & 0x30 == 0x30 {
        return;
    }
    let c = [
        m[0],
        m[1],
        m[2],
        m[3] & 0xf0,
        ((m[3] & 0x0f) << 4) | ((m[4] & 0xf0) >> 4),
    ];
    if crc8(&c, 0x31, 0x6c) == 0 {
        return; // a Rubicson frame
    }
    let hum = (((m[3] & 0x0F) as i32) << 4) | (m[4] >> 4) as i32;
    if hum > 100 {
        return;
    }
    let traw = i16s(m[1], m[2], 12, 4);
    let mut rd = Reading::new(
        if hum != 0 { "Nexus-TH" } else { "Nexus-T" },
        "Weather",
        m[0].to_string(),
        "REPEAT",
    );
    rd.channel = (((m[1] & 0x30) >> 4) + 1) as i32;
    rd.battery = i32::from(m[1] & 0x80 != 0);
    rd.add("Temperature", (traw >> 4) as f64 * 0.1, "C", 1);
    if hum != 0 {
        rd.add("Humidity", hum as f64, "%", 0);
    }
    out.push(rd);
}

/// rubicson.c: Rubicson, TFA 30.3197, InFactory PT-310 (36 bits PPM, CRC-8 poly 0x31 init 0x6c).
pub fn rubicson(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let Some(r) = b.find_repeated_row(3, 36) else {
        return;
    };
    if b.n[r] < 36 || b.n[r] > 38 {
        return;
    }
    let m = b.row(r);
    if m[3] & 0xf0 != 0xf0 {
        return;
    }
    let c = [
        m[0],
        m[1],
        m[2],
        m[3] & 0xf0,
        ((m[3] & 0x0f) << 4) | ((m[4] & 0xf0) >> 4),
    ];
    if crc8(&c, 0x31, 0x6c) != 0 {
        return;
    }
    let traw = i16s(m[1], m[2], 12, 4);
    let mut rd = Reading::new("Rubicson-Temperature", "Weather", m[0].to_string(), "CRC");
    rd.channel = (((m[1] & 0x30) >> 4) + 1) as i32;
    rd.battery = i32::from(m[1] & 0x80 != 0);
    rd.add("Temperature", (traw >> 4) as f64 * 0.1, "C", 1);
    out.push(rd);
}

/// generic_temperature_sensor.c: 10 frames of 24 bits PPM, no check: 9 rows of exactly 24 bits, and a repeated row.
pub fn generic_temp(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() < 10 || (1..10).any(|i| b.n[i] != 24) {
        return;
    }
    let m = b.row(1);
    if (m[0] == 0 && m[1] == 0 && m[2] == 0) || (m[0] == 0xff && m[1] == 0xff && m[2] == 0xff) {
        return;
    }
    if b.find_repeated_row(3, 24).is_none() {
        return; // stricter than rtl_433: the frame must repeat (there is no check)
    }
    let traw = i16s(m[1] & 0x3f, m[2], 10, 2);
    let mut rd = Reading::new("Generic-Temperature", "Weather", m[0].to_string(), "REPEAT");
    rd.add("Temperature", (traw >> 4) as f64 * 0.1, "C", 2);
    rd.add("Battery?", ((m[1] & 0xC0) >> 6) as f64, "", 0);
    out.push(rd);
}

/// lacrosse_tx141x.c: LaCrosse TX141-Bv2, TX141TH-Bv2, TX141-Bv3, TX141W, TFA 30.3221.02 (PWM).
pub fn tx141(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    b.invert();
    let mut r = b.find_repeated_row(if b.rows() > 5 { 5 } else { 3 }, 32);
    if r.is_none() {
        r = b.find_repeated_row(2, 64);
    }
    if r.is_none() && b.rows() <= 4 {
        r = (0..b.rows()).find(|&row| {
            let m = b.row(row);
            (b.n[row] == 40 || b.n[row] == 41) && lfsr_digest8_reflect(&m[..4], 0x31, 0xf4) == m[4]
        });
    }
    let Some(r) = r else { return };
    let nb = b.n[r];
    #[derive(PartialEq)]
    enum Dev {
        B32,
        B37,
        Th,
        Bv3,
        W,
    }
    let dev = if nb >= 64 {
        Dev::W
    } else if nb > 41 {
        return;
    } else if nb >= 41 {
        if b.rows() > 12 {
            return;
        }
        Dev::Th
    } else if nb >= 40 {
        Dev::Th
    } else if nb >= 37 {
        Dev::B37
    } else if nb == 32 {
        Dev::B32
    } else {
        Dev::Bv3
    };
    let m = b.row(r);
    if dev == Dev::W {
        if (m[0] >> 3) != 0x01 || crc8(&m[..8], 0x31, 0x00) != 0 {
            return;
        }
        let id = (((m[0] & 0x07) as u64) << 16) | ((m[1] as u64) << 8) | m[2] as u64;
        let ty = m[3] & 0x0f;
        let traw = ((m[4] as i32) << 4) | (m[5] >> 4) as i32;
        let hum = (((m[5] & 0x0f) as i32) << 8) | m[6] as i32;
        let mut rd = Reading::new("LaCrosse-TX141W", "Weather", hex_lower(id, 5), "CRC");
        rd.channel = ((m[3] & 0x30) >> 4) as i32;
        rd.battery = i32::from(m[3] >> 7 == 0);
        if ty == 1 {
            rd.add("Temperature", (traw - 500) as f64 * 0.1, "C", 1);
            rd.add("Humidity", hum as f64, "%", 0);
        } else if ty == 2 {
            rd.add("Wind speed", traw as f64 * 0.1, "km/h", 1);
            rd.add("Wind direction", hum as f64, "deg", 0);
        } else {
            return;
        }
        out.push(rd);
        return;
    }
    let id = m[0];
    let bat_low = if dev == Dev::Th {
        m[1] >> 7
    } else {
        u8::from(m[1] >> 7 == 0)
    };
    let traw = (((m[1] & 0x0F) as i32) << 8) | m[2] as i32;
    let tc = (traw - 500) as f64 * 0.1;
    let hum = if dev == Dev::Th { m[3] } else { 0 };
    if id == 0 || (dev == Dev::Th && (hum == 0 || hum > 100)) || !(-40.0..=140.0).contains(&tc) {
        return;
    }
    if dev == Dev::Th && lfsr_digest8_reflect(&m[..4], 0x31, 0xf4) != m[4] {
        return;
    }
    let model = match dev {
        Dev::B32 => "LaCrosse-TX141B",
        Dev::B37 => "LaCrosse-TX141Bv2",
        Dev::Bv3 => "LaCrosse-TX141Bv3",
        _ => "LaCrosse-TX141THBv2",
    };
    let mut rd = Reading::new(
        model,
        "Weather",
        hex_lower(id as u64, 2),
        if dev == Dev::Th { "CRC" } else { "REPEAT" },
    );
    if dev != Dev::B32 {
        rd.channel = ((m[1] & 0x30) >> 4) as i32;
    }
    rd.battery = i32::from(bat_low == 0);
    rd.add("Temperature", tc, "C", 1);
    if dev == Dev::Th {
        rd.add("Humidity", hum as f64, "%", 0);
    }
    out.push(rd);
}

const ACURITE_5N1_DIR: [i32; 16] = [14, 11, 13, 12, 15, 10, 0, 9, 3, 6, 4, 5, 2, 7, 1, 8];

fn acurite_check(bb: &[u8], browlen: usize, explen: usize) -> bool {
    if browlen < 6 || browlen < explen {
        return false;
    }
    if add_bytes(&bb[..explen - 1]) & 0xff != bb[explen - 1] as u32 {
        return false;
    }
    if parity_bytes(&bb[2..explen - 1]) != 0 {
        return false;
    }
    (bb[0] & 0xC0) >> 6 != 1
}

/// acurite.c: Acurite 592TXR tower sensor and 5-in-1 (Iris) weather station (PWM, add checksum and byte parity).
pub fn acurite(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    b.invert();
    const CHAN: [&str; 4] = ["C", "E", "B", "A"];
    for r in 0..b.rows() {
        let browlen = b.n[r] / 8;
        if !(6..=10).contains(&browlen) {
            continue;
        }
        let bb = b.row(r);
        if bb[0] == 0 && bb[1] == 0 && bb[2] == 0 && bb[browlen - 1] == 0 {
            continue;
        }
        let mt = bb[2] & 0x3f;
        if mt == 0x04 {
            if !acurite_check(&bb, browlen, 7) {
                continue;
            }
            let hum = bb[3] & 0x7f;
            if hum > 100 && hum != 127 {
                continue;
            }
            let tc = (((((bb[4] & 0x7F) as i32) << 7) | (bb[5] & 0x7F) as i32) - 1000) as f64 * 0.1;
            if !(-40.0..=70.0).contains(&tc) {
                continue;
            }
            let id = (((bb[0] & 0x3f) as u32) << 8) | bb[1] as u32;
            let mut rd = Reading::new("Acurite-Tower", "Weather", id.to_string(), "CHECKSUM");
            rd.channel_name = CHAN[((bb[0] & 0xC0) >> 6) as usize].into();
            rd.battery = i32::from(bb[2] & 0x40 != 0);
            rd.add("Temperature", tc, "C", 1);
            if hum != 127 {
                rd.add("Humidity", hum as f64, "%", 0);
            }
            out.push(rd);
        } else if mt == 0x31 || mt == 0x38 {
            if !acurite_check(&bb, browlen, 8) {
                continue;
            }
            let id = (((bb[0] & 0x0f) as u32) << 8) | bb[1] as u32;
            let mut rd = Reading::new("Acurite-5n1", "Weather", id.to_string(), "CHECKSUM");
            rd.channel_name = CHAN[((bb[0] & 0xC0) >> 6) as usize].into();
            rd.battery = i32::from(bb[2] & 0x40 != 0);
            let wraw = (((bb[3] & 0x1F) as i32) << 3) | ((bb[4] & 0x70) >> 4) as i32;
            let wkph = if wraw > 0 {
                wraw as f64 * 0.8278 + 1.0
            } else {
                0.0
            };
            rd.add("Wind speed", wkph, "km/h", 1);
            if mt == 0x31 {
                rd.add(
                    "Wind direction",
                    ACURITE_5N1_DIR[(bb[4] & 0x0f) as usize] as f64 * 22.5,
                    "deg",
                    1,
                );
                rd.add(
                    "Rain",
                    ((((bb[5] & 0x7f) as i32) << 7) | (bb[6] & 0x7F) as i32) as f64 * 0.01,
                    "in",
                    2,
                );
            } else {
                let tf =
                    (((((bb[4] & 0x0F) as i32) << 7) | (bb[5] & 0x7F) as i32) - 400) as f64 * 0.1;
                let hum = bb[6] & 0x7f;
                if !(-40.0..=158.0).contains(&tf) || hum > 100 {
                    continue;
                }
                rd.add("Temperature", tf, "F", 1);
                rd.add("Humidity", hum as f64, "%", 0);
            }
            out.push(rd);
        }
    }
}

const WH1080_DIR: [i32; 16] = [
    0, 23, 45, 68, 90, 113, 135, 158, 180, 203, 225, 248, 270, 293, 315, 338,
];

/// fineoffset_wh1080.c: Fine Offset WH1080 / WH3080 weather message (OOK PWM, CRC-8 poly 0x31 init 0xff over the preamble byte too).
pub fn wh1080(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() != 1 {
        return;
    }
    let br: Vec<u8> = if b.n[0] >= 88 && b.n[0] < 100 {
        b.row(0)
    } else if b.n[0] == 87 {
        let mut buf = vec![0u8; 16];
        b.extract(0, 7, &mut buf[1..], 80);
        buf[0] = (b.byte_at(0, 0) >> 1) | 0x80;
        buf
    } else {
        return;
    };
    if br[0] != 0xff || crc8(&br[..11], 0x31, 0xff) != 0 {
        return;
    }
    if br[1] >> 4 != 0x0a {
        return; // the weather message; time and UV messages are not shown
    }
    let id = ((br[1] << 4) & 0xf0) as u32 | (br[2] >> 4) as u32;
    let mut rd = Reading::new("Fineoffset-WHx080", "Weather", id.to_string(), "CRC");
    rd.battery = i32::from(br[9] >> 4 != 1);
    rd.add(
        "Temperature",
        (((((br[2] & 0x03) as i32) << 8) | br[3] as i32) - 400) as f64 * 0.1,
        "C",
        1,
    );
    rd.add("Humidity", br[4] as f64, "%", 0);
    rd.add(
        "Wind direction",
        WH1080_DIR[(br[9] & 0x0f) as usize] as f64,
        "deg",
        0,
    );
    rd.add("Wind speed", br[5] as f64 * 0.34 * 3.6, "km/h", 2);
    rd.add("Wind gust", br[6] as f64 * 0.34 * 3.6, "km/h", 2);
    rd.add(
        "Rain",
        ((((br[7] & 0x0f) as i32) << 8) | br[8] as i32) as f64 * 0.3,
        "mm",
        1,
    );
    out.push(rd);
}

/// ambient_weather.c: Ambient Weather F007TH, F012TH, TFA 30.3208.02, SwitchDoc F016TH (Manchester, LFSR digest).
pub fn f007th(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 2] = [0x01, 0x45];
    const INV: [u8; 2] = [0xfd, 0x45];
    let one = |row: usize, pos: usize, out: &mut Out| -> bool {
        let mut m = [0u8; 6];
        b.extract(row, pos, &mut m, 48);
        if lfsr_digest8(&m[..5], 0x98, 0x3e) ^ 0x64 != m[5] {
            return false;
        }
        let hum = m[4];
        let traw = (((m[2] & 0x0f) as i32) << 8) | m[3] as i32;
        let tf = (traw - 400) as f64 * 0.1;
        if hum > 100 || !(-40.0..344.0).contains(&tf) {
            return false;
        }
        let mut rd = Reading::new("Ambientweather-F007TH", "Weather", m[1].to_string(), "CRC");
        rd.channel = (((m[2] & 0x70) >> 4) + 1) as i32;
        rd.battery = i32::from(m[2] & 0x80 == 0);
        rd.add("Temperature", tf, "F", 1);
        rd.add("Humidity", hum as f64, "%", 0);
        out.push(rd);
        true
    };
    for row in 0..b.rows() {
        let mut pos = 0;
        loop {
            pos = b.search(row, pos, &PRE, 12);
            if pos + 8 + 48 > b.n[row] {
                break;
            }
            if one(row, pos + 8, out) {
                return;
            }
            pos += 16;
        }
        pos = 0;
        loop {
            pos = b.search(row, pos, &INV, 12);
            if pos + 8 + 48 > b.n[row] {
                break;
            }
            if one(row, pos + 8, out) {
                return;
            }
            pos += 15;
        }
    }
}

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
