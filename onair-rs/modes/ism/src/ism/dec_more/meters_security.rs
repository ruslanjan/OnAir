// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Written from the protocol descriptions in rtl_433 (GPL-2.0-or-later) src/devices/: ert_scm.c, ert_idm.c, solight_te44.c,
// kerui.c, springfield.c, honeywell.c. The formats, checks and constants are theirs. Port of core/src/ism/ism_dec_more.cpp.

//! ERT utility meters (SCM, IDM), Solight TE44, Kerui, Springfield and Honeywell.

use super::*;

/// ert_scm.c: Itron ERT Standard Consumption Message (96 bits Manchester, CRC-16 poly 0x6F63 over bytes 2 to 11).
pub fn ert_scm(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() < 1 || b.n[0] != 96 {
        return;
    }
    let m = b.row(0);
    if m[..4].iter().all(|&x| x == 0) || crc16(&m[2..12], 0x6F63, 0) != 0 {
        return;
    }
    let id =
        (((m[2] & 0x06) as u32) << 23) | ((m[7] as u32) << 16) | ((m[8] as u32) << 8) | m[9] as u32;
    let mut rd = Reading::new("ERT-SCM", "Meter", id.to_string(), "CRC");
    rd.add("Physical tamper", ((m[3] & 0xC0) >> 6) as f64, "", 0);
    rd.add("ERT type", ((m[3] >> 2) & 0x0F) as f64, "", 0);
    rd.add("Encoder tamper", (m[3] & 0x03) as f64, "", 0);
    rd.add(
        "Consumption",
        (((m[4] as u32) << 16) | ((m[5] as u32) << 8) | m[6] as u32) as f64,
        "",
        0,
    );
    out.push(rd);
}

/// ert_idm.c: Itron ERT Interval Data Message (720 bits after the sync word 0x16A31C, CRC-16 poly 0x1021 init 0xD895).
pub fn ert_idm(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const SYNC: [u8; 3] = [0x16, 0xA3, 0x1C];
    if b.rows() < 1 || b.n[0] < 720 {
        return;
    }
    let s = b.search(0, 0, &SYNC, 24);
    if s >= b.n[0] || b.n[0] - s < 720 {
        return;
    }
    let mut m = [0u8; 92];
    b.extract(0, s, &mut m, 720);
    if crc16(&m[2..88], 0x1021, 0xD895) != ((m[88] as u16) << 8 | m[89] as u16) {
        return;
    }
    let be = |i: usize| {
        ((m[i] as u32) << 24)
            | ((m[i + 1] as u32) << 16)
            | ((m[i + 2] as u32) << 8)
            | m[i + 3] as u32
    };
    let mut rd = Reading::new("ERT-IDM", "Meter", be(7).to_string(), "CRC");
    rd.add("ERT type", m[6] as f64, "", 0);
    rd.add("Packet type", m[2] as f64, "", 0);
    rd.add("Application version", m[5] as f64, "", 0);
    rd.add("Interval count", m[11] as f64, "", 0);
    rd.add("Last consumption count", be(27) as f64, "", 0);
    rd.add(
        "Transmit time offset",
        (((m[84] as u32) << 8) | m[85] as u32) as f64,
        "",
        0,
    );
    out.push(rd);
}

/// solight_te44.c: Solight TE44 / TE66, EMOS E0107T (the Rubicson frame, 37 bits at 972 / 1932 us).
pub fn solight_te44(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let Some(r) = b.find_repeated_row(3, 36) else {
        return;
    };
    if b.n[r] != 37 {
        return;
    }
    let m = b.row(r);
    if m[3] & 0xf0 != 0xf0 {
        return;
    }
    let t = [
        m[0],
        m[1],
        m[2],
        m[3] & 0xf0,
        ((m[3] & 0x0f) << 4) | ((m[4] & 0xf0) >> 4),
    ];
    if crc8(&t, 0x31, 0x6c) != 0 {
        return;
    }
    let traw = i16s(((m[1] as u32) << 12) | ((m[2] as u32) << 4));
    let mut rd = Reading::new("Solight-TE44", "Weather", m[0].to_string(), "CRC");
    rd.channel = (((m[1] & 0x30) >> 4) + 1) as i32;
    rd.add("Temperature", (traw >> 4) as f64 * 0.1, "C", 2);
    out.push(rd);
}

/// kerui.c: Kerui PIR / contact sensors (25-bit rows, at least 9 identical ones; bits inverted; 20-bit id, 4-bit command).
pub fn kerui(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let Some(r) = b.find_repeated_row(9, 25) else {
        return;
    };
    if b.n[r] != 25 {
        return;
    }
    let p = b.row(r);
    if p[0] == 0 && p[1] == 0 && p[2] == 0 {
        return;
    }
    let (b0, b1, b2) = (!p[0], !p[1], !p[2]);
    let id = ((b0 as u64) << 12) | ((b1 as u64) << 4) | (b2 >> 4) as u64;
    let cmd = b2 & 0x0F;
    let st = match cmd {
        0xa => "motion",
        0xe => "open",
        0x7 => "close",
        0xb => "tamper",
        0x5 => "water",
        0xf => "battery low",
        _ => return,
    };
    let mut rd = Reading::new("Kerui-Security", "Sensor", hex_lower(id, 5), "REPEAT");
    rd.add_text("State", st);
    if cmd == 0xf {
        rd.battery = 0;
    }
    out.push(rd);
}

/// springfield.c: Springfield PreciseTemp temperature and soil moisture (36 / 37 bits PPM, nibble XOR check).
pub fn springfield(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let Some(r) = b.find_repeated_row(3, 36) else {
        return;
    };
    if b.n[r] != 36 && b.n[r] != 37 {
        return;
    }
    let m = b.row(r);
    let all = ((m[0] as u32) << 24) | ((m[1] as u32) << 16) | ((m[2] as u32) << 8) | m[3] as u32;
    if all == 0xffff_ffff || all == 0 {
        return;
    }
    let chk = xor_bytes(&m[..4]);
    if (chk >> 4) ^ (chk & 0x0f) != 0 {
        return;
    }
    let traw = i16s((((m[1] & 0x0f) as u32) << 12) | ((m[2] as u32) << 4));
    let tc = (traw >> 4) as f64 * 0.1;
    let moist = (m[3] >> 4) as i32 * 10;
    if !(-30.0..=70.0).contains(&tc) || moist > 100 {
        return;
    }
    let mut rd = Reading::new("Springfield-Soil", "Weather", m[0].to_string(), "CHECKSUM");
    rd.channel = (((m[1] >> 4) & 3) + 1) as i32;
    rd.battery = i32::from(m[1] & 0x80 == 0);
    rd.add("Temperature", tc, "C", 1);
    rd.add("Moisture", moist as f64, "%", 0);
    out.push(rd);
}

/// honeywell.c: Honeywell / Ademco 345 MHz door and window sensors, 2Gig DW10 / DW11 (Manchester, preamble 0xFFFE, CRC-16).
pub fn honeywell(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 3] = [0x55, 0x55, 0x56];
    if b.rows() < 1 || b.n[0] < 120 {
        return;
    }
    let len = b.n[0];
    let mut pos = 0;
    loop {
        pos = b.search(0, pos, &PRE, 24);
        if pos + 24 >= len {
            return;
        }
        let mut d = Bits::new();
        manchester(b, 0, pos + 24, &mut d, 96);
        pos += 1;
        if d.n[0] < 48 {
            continue;
        }
        let mut m = [0u8; 10];
        d.extract(0, 0, &mut m, d.n[0].min(80));
        let channel = (m[0] >> 4) as i32;
        let id = (((m[0] & 0xf) as u64) << 16) | ((m[1] as u64) << 8) | m[2] as u64;
        let crc = ((m[4] as u16) << 8) | m[5] as u16;
        if id == 0 && crc == 0 {
            continue;
        }
        let poly = if matches!(channel, 0x2 | 0x4 | 0x9 | 0xA | 0xC) {
            0x8050
        } else {
            0x8005
        };
        if crc != crc16(&m[..4], poly, 0) {
            continue;
        }
        let ev = m[3];
        let mut rd = Reading::new("Honeywell-Security", "Sensor", hex_lower(id, 5), "CRC");
        rd.channel = channel;
        rd.battery = i32::from(ev & 0x08 == 0);
        rd.add_text("State", if ev & 0x80 != 0 { "open" } else { "closed" });
        rd.add("Event", ev as f64, "", 0);
        rd.add("Tamper", ((ev & 0x40) >> 6) as f64, "", 0);
        rd.add("Alarm", ((ev & 0x10) >> 4) as f64, "", 0);
        rd.add("Heartbeat", ((ev & 0x04) >> 2) as f64, "", 0);
        out.push(rd);
        return;
    }
}
