// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Home automation (X10 RF, Insteon), thermometers (inFactory, Ambient Weather / Ecowitt WH31E), tyre pressure (Nissan, GM
//! aftermarket), energy and utility meters (Efergy Optical, ESIC EMT7110, Itron ERT SCM+).
//!
//! Written from the protocol descriptions in rtl_433 (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>) src/devices/:
//! x10_rf.c, insteon.c, infactory.c, ambientweather_wh31e.c, tpms_nissan.c, tpms_gm.c, efergy_optical.c, esic_emt7110.c,
//! scmplus.c. The formats, checks and constants are theirs. Port of core/src/ism/ism_dec_39.cpp.

use super::bits::*;
use super::proto::{Ctx, Out, Reading};

fn be32(m: &[u8]) -> u32 {
    ((m[0] as u32) << 24) | ((m[1] as u32) << 16) | ((m[2] as u32) << 8) | m[3] as u32
}

/// x10_rf.c: X10 RF remotes and sensors. Row 0 is the 9 ms sync, row 1 the 32 bits; bytes 1 and 3 are complements of 0 and 2.
pub fn x10_rf(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() < 2 || b.n[1] != 32 {
        return;
    }
    let m = b.row(1);
    if m[0] ^ m[1] != 0xff || m[2] ^ m[3] != 0xff {
        return;
    }
    const MASK: [u8; 4] = [0x0B, 0x0B, 0x07, 0x07];
    const VAL: [u8; 4] = [0x00, 0x0B, 0x00, 0x07];
    if (0..4).any(|i| m[i] & MASK[i] != VAL[i]) {
        return;
    }
    let (h0, h1, h2, h3) = (
        (m[0] >> 7) & 1,
        (m[0] >> 6) & 1,
        (m[0] >> 5) & 1,
        (m[0] >> 4) & 1,
    );
    let house = ((!(h0 ^ h1) & 1) << 3) | ((!h1 & 1) << 2) | (((h1 ^ h2) & 1) << 1) | (h3 & 1);
    let mut unit = ((((m[0] & 0x04) << 1)
        | ((m[2] & 0x40) >> 4)
        | ((m[2] & 0x08) >> 2)
        | ((m[2] & 0x10) >> 4))
        + 1) as i32;
    let ev = if m[2] & 0x80 != 0 {
        unit = 0;
        match m[2] {
            0x98 => "DIM",
            0x88 => "BRI",
            0x90 => "ALL LTS ON",
            0x80 => "ALL OFF",
            _ => "UNKNOWN",
        }
    } else if m[2] & 0x20 == 0 {
        "ON"
    } else {
        "OFF"
    };
    let mut rd = Reading::new("X10-RF", "Remote", unit.to_string(), "PARITY");
    rd.channel_name = ((b'A' + house) as char).to_string();
    rd.add_text("State", ev);
    rd.add("Command code", m[2] as f64, "", 0);
    rd.add_text("Data", hex_lower(be32(&m) as u64, 8));
    out.push(rd);
}

fn insteon_crc(d: &[u8]) -> u8 {
    let mut r = 0u8;
    for &x in &d[..9] {
        r ^= x;
        r ^= ((r ^ (r << 1)) & 0x0F) << 4;
    }
    r
}

fn insteon_ext_crc(d: &[u8]) -> u8 {
    let r = d[7..22].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    (!r).wrapping_add(1)
}

/// The two CRCs for the generator.
pub fn insteon_check(d: &[u8], ext: bool) -> u8 {
    if ext {
        insteon_ext_crc(d)
    } else {
        insteon_crc(d)
    }
}

fn insteon_packet(b: &Bits, row: usize, mut start: usize, out: &mut Out) -> bool {
    let mut res = [0u8; 35];
    let mut n = 0;
    start += 7;
    let mut ib = Bits::new();
    let mut db = Bits::new();
    let next = manchester(b, row, start, &mut ib, 5);
    let mut pi = reverse8(ib.byte_at(0, 0));
    manchester(b, row, next, &mut db, 8);
    res[n] = reverse8(db.byte_at(0, 0));
    n += 1;
    if pi != 31 {
        return false;
    }
    let mut two = [0u8];
    b.extract(row, start + 26, &mut two, 2);
    if two[0] != 0xc0 {
        return false;
    }
    let ext = res[0] & 0x10 != 0;
    let (max_len, min_len) = if ext { (32, 23) } else { (13, 10) };
    let mut prev = 33u8;
    for _ in 1..max_len {
        start += 28;
        ib.clear();
        db.clear();
        let next = manchester(b, row, start, &mut ib, 5);
        let next = manchester(b, row, next, &mut db, 8);
        if next.wrapping_sub(start) != 26 {
            break;
        }
        pi = reverse8(ib.byte_at(0, 0));
        res[n] = reverse8(db.byte_at(0, 0));
        n += 1;
        if pi < prev {
            prev = pi;
        } else {
            return false;
        }
    }
    if n < min_len || res[min_len - 1] != insteon_check(&res, ext) {
        return false;
    }
    const KTYPE: [&str; 8] = [
        "Direct Message",
        "ACK of Direct Message",
        "Group Cleanup Direct Message",
        "ACK of Group Cleanup Direct Message",
        "Broadcast Message",
        "NAK of Direct Message",
        "Group Broadcast Message",
        "NAK of Group Cleanup Direct Message",
    ];
    let from = format!("{:02X}{:02X}{:02X}", res[6], res[5], res[4]);
    let to = format!("{:02X}{:02X}{:02X}", res[3], res[2], res[1]);
    let cmd = res[7..min_len - 1]
        .iter()
        .map(|x| format!("{x:02X}"))
        .collect::<Vec<_>>()
        .join(" ");
    let mut rd = Reading::new("Insteon", "Sensor", from, "CRC");
    rd.add_text("To", to);
    rd.add_text("Message", KTYPE[((res[0] >> 5) & 7) as usize]);
    rd.add("Message type", ((res[0] >> 5) & 7) as f64, "", 0);
    rd.add("Cmd1", res[7] as f64, "", 0);
    rd.add("Extended", if ext { 1.0 } else { 0.0 }, "", 0);
    rd.add("Hops max", (res[0] & 3) as f64, "", 0);
    rd.add("Hops left", ((res[0] >> 2) & 3) as f64, "", 0);
    rd.add_text("Command", cmd);
    out.push(rd);
    true
}

/// insteon.c: Insteon RF (915 MHz FSK, 9.124 kbit/s, inverted; 28-bit blocks of a Manchester index and byte).
pub fn insteon(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 2] = [0xCE, 0xAA];
    const MIN_BITS: usize = 10 * 28 + 2;
    b.invert();
    for row in 0..b.rows() {
        if b.n[row] < MIN_BITS {
            continue;
        }
        let mut idx = 0;
        while b.n[row] - idx >= MIN_BITS {
            let s = b.search(row, idx, &PRE, 16);
            if s >= b.n[row] {
                break;
            }
            idx = if insteon_packet(b, row, s, out) {
                s + MIN_BITS
            } else {
                s + 16
            };
            if idx >= b.n[row] {
                break;
            }
        }
    }
}

/// infactory.c: inFactory NC-3982-913, nor-tec 73383, DAY 73365, Tchibo NC-3982-675 (40 bits PPM, CRC-4 poly 3).
pub fn infactory(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() < 1 || !(40..=42).contains(&b.n[0]) {
        return;
    }
    let r = b.row(0);
    let channel = (r[4] & 0x03) as i32;
    if channel == 0 {
        return;
    }
    let m = [r[0], (r[1] & 0x0F) | ((r[4] & 0x0F) << 4), r[2], r[3], r[4]];
    if crc4(&m[..4], 0x13, 0) ^ (r[4] >> 4) != r[1] >> 4 {
        return;
    }
    let traw = ((r[2] as i32) << 4) | (r[3] >> 4) as i32;
    let hum = (r[3] & 0x0F) as i32 * 10 + (r[4] >> 4) as i32;
    let tf = (traw - 900) as f64 * 0.1;
    if hum > 100 || !(-40.0..=158.0).contains(&tf) {
        return;
    }
    let mut rd = Reading::new("inFactory-TH", "Weather", r[0].to_string(), "CRC");
    rd.channel = channel;
    rd.battery = i32::from((r[1] >> 2) & 1 == 0);
    rd.add("Temperature", (tf - 32.0) / 1.8, "C", 1);
    rd.add("Humidity", hum as f64, "%", 0);
    rd.add("Button", ((r[1] >> 3) & 1) as f64, "", 0);
    out.push(rd);
}

/// ambientweather_wh31e.c: Ambient Weather WH31E / WH31B, Ecowitt (FSK PCM 56 us, aa 2d d4 sync; CRC-8 poly 0x31 and SUM-8).
pub fn wh31e(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 3] = [0xaa, 0x2d, 0xd4];
    for row in 0..b.rows() {
        let s = b.search(row, 0, &PRE, 24);
        if s >= b.n[row] || b.n[row] - s < 24 + 56 {
            continue;
        }
        let mut m = [0u8; 18];
        b.extract(row, s + 24, &mut m, 18 * 8);
        if (m[0] != 0x30 && m[0] != 0x37) || crc8(&m[..6], 0x31, 0) != 0 {
            continue;
        }
        if (add_bytes(&m[..6]) as u8).wrapping_sub(m[6]) != 0 {
            continue;
        }
        let model = if m[0] == 0x30 {
            "AmbientWeather-WH31E"
        } else {
            "AmbientWeather-WH31B"
        };
        let mut rd = Reading::new(model, "Weather", m[1].to_string(), "CRC");
        rd.channel = (((m[2] & 0x70) >> 4) + 1) as i32;
        rd.battery = i32::from(m[2] & 0x04 == 0);
        rd.add(
            "Temperature",
            (((((m[2] & 0x03) as i32) << 8) | m[3] as i32) - 400) as f64 * 0.1,
            "C",
            1,
        );
        rd.add("Humidity", m[4] as f64, "%", 0);
        out.push(rd);
        return;
    }
}

/// The Nissan 2-bit checksum sum (the frame is valid when `!sum & 3 == 0`).
pub fn nissan_sum(m: &[u8]) -> u8 {
    let mut chk = 0u8;
    for &x in &m[..4] {
        chk = chk
            .wrapping_add(x >> 7)
            .wrapping_add(x >> 5)
            .wrapping_add(x >> 3)
            .wrapping_add(x >> 1)
            .wrapping_add(x << 1);
    }
    chk.wrapping_add(m[4] >> 7)
        .wrapping_add(m[4] >> 5)
        .wrapping_add(m[4] >> 3)
}

/// tpms_nissan.c: Nissan TPMS (FSK PCM 120 us; preamble f5 55 55 55 e, 37 bits Manchester inverted, 2-bit checksum).
pub fn nissan(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 5] = [0xf5, 0x55, 0x55, 0x55, 0xe0];
    if b.rows() < 1 {
        return;
    }
    let mut pos = 0;
    loop {
        pos = b.search(0, pos, &PRE, 36);
        if pos + 77 > b.n[0] {
            return;
        }
        let mut pk = Bits::new();
        manchester(b, 0, pos + 36, &mut pk, 113);
        pos += 1;
        if pk.n[0] < 37 {
            continue;
        }
        pk.invert();
        let m = pk.row(0);
        if !nissan_sum(&m) & 0x03 != 0 {
            continue;
        }
        let id = (((m[0] & 0x1F) as u64) << 19)
            | ((m[1] as u64) << 11)
            | ((m[2] as u64) << 3)
            | (m[3] >> 5) as u64;
        let praw = (((m[3] & 0x1F) as i32) << 3) | (m[4] >> 5) as i32;
        let mut rd = Reading::new("Nissan", "TPMS", hex_lower(id, 6), "CHECKSUM");
        rd.add("Pressure", praw as f64 / 4.0 - 3.0, "PSI", 2);
        rd.add("Mode", (m[0] >> 5) as f64, "", 0);
        out.push(rd);
        return;
    }
}

/// tpms_gm.c: GM aftermarket TPMS (OOK Manchester, 130 bits: 48 zero bits, flags, id, pressure, temperature, sum).
pub fn gm_tpms(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() != 1 || b.n[0] != 130 {
        return;
    }
    let mut m = [0u8; 17];
    b.extract(0, 0, &mut m, 130);
    if m[..6].iter().any(|&x| x != 0) {
        return;
    }
    let sum = m[6..15].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    let zero = m[6..15].iter().all(|&x| x == 0);
    if sum != m[15] || (zero && m[15] == 0) {
        return;
    }
    let id = ((m[8] as u64) << 32)
        | ((m[9] as u64) << 24)
        | ((m[10] as u64) << 16)
        | ((m[11] as u64) << 8)
        | m[12] as u64;
    let flags = ((m[6] as i32) << 8) | m[7] as i32;
    let mut rd = Reading::new("GM-Aftermarket", "TPMS", id.to_string(), "CHECKSUM");
    rd.battery = i32::from((flags >> 5) & 1 == 0);
    rd.add("Pressure", m[13] as f64 * 2.75, "kPa", 2);
    rd.add("Temperature", m[14] as f64 - 60.0, "C", 0);
    let learn = (flags >> 8) & 1 == 0 && (flags >> 1) & 1 == 0 && flags & 1 == 0;
    rd.add("Learn mode", if learn { 1.0 } else { 0.0 }, "", 0);
    rd.add("Flags", flags as f64, "", 0);
    out.push(rd);
}

/// efergy_optical.c: Efergy optical pulse counter (FSK PWM; 12 bytes, CRC-16 XMODEM over 10; sent inverted by some units).
pub fn efergy_optical(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() < 1 {
        return;
    }
    let mut nb = b.n[0];
    if !(96..=100).contains(&nb) {
        return;
    }
    let mut m = b.row(0);
    m.resize(m.len().max(16), 0);
    while m[0] & 0xf0 != 0xf0 && m[0] & 0xf0 != 0x00 {
        nb -= 1;
        if nb < 96 {
            return;
        }
        for i in 0..nb.div_ceil(8) {
            m[i] = (m[i] << 1) | ((m[i + 1] & 0x80) >> 7);
        }
    }
    if m[0] & 0xf0 != 0 {
        for v in m[..12].iter_mut() {
            *v = !*v;
        }
    }
    if m[8..12].iter().all(|&x| x == 0)
        || crc16(&m[..10], 0x1021, 0) != ((m[10] as u16) << 8 | m[11] as u16)
    {
        return;
    }
    let id = ((m[0] as u32) << 16) | ((m[1] as u32) << 8) | m[2] as u32;
    let sec = ((((m[3] & 0x30) >> 4) + 1) as f64) * 30.0;
    let mut rd = Reading::new("Efergy-Optical", "Energy", id.to_string(), "CRC");
    rd.add("Interval", sec, "s", 0);
    rd.add("Pulse count", m[8] as f64, "", 0);
    for k in [1000, 2000, 3200, 4000, 500] {
        rd.add(
            &format!("Energy at {k} imp/kWh"),
            m[8] as f64 / k as f64 * (3600.0 / sec),
            "kWh",
            3,
        );
    }
    out.push(rd);
}

/// esic_emt7110.c: ESIC EMT7110 plug power meter (868.28 MHz FSK, aaaa 2dd4; the 12 bytes sum to 0).
pub fn emt7110(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 3] = [0xAA, 0x2D, 0xD4];
    if b.rows() != 1 || !(120..=140).contains(&b.n[0]) {
        return;
    }
    let off = b.search(0, 0, &PRE, 24) + 24;
    if off > b.n[0] {
        return;
    }
    let mut m = [0u8; 12];
    b.extract(0, off, &mut m, 96);
    if add_bytes(&m) & 0xff != 0 {
        return;
    }
    let mut rd = Reading::new(
        "ESIC-EMT7110",
        "Energy",
        hex_lower(be32(&m) as u64, 8),
        "CHECKSUM",
    );
    rd.add(
        "Power",
        ((((m[4] & 0x3f) as u32) << 8) | m[5] as u32) as f64 * 0.5,
        "W",
        1,
    );
    rd.add(
        "Current",
        (((m[6] as u32) << 8) | m[7] as u32) as f64 * 0.001,
        "A",
        3,
    );
    rd.add("Voltage", (m[8] as f64 + 256.0) * 0.5, "V", 1);
    rd.add(
        "Energy",
        ((((m[9] & 0x3f) as u32) << 8) | m[10] as u32) as f64 * 0.01,
        "kWh",
        2,
    );
    rd.add("Pairing", ((m[4] >> 7) & 1) as f64, "", 0);
    rd.add("Connected", ((m[4] >> 6) & 1) as f64, "", 0);
    out.push(rd);
}

/// scmplus.c: Itron ERT SCM+ (OOK Manchester; 16 bytes from the sync 16 A3 1E, CRC-16 poly 0x1021 init 0x0971).
pub fn scm_plus(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const SYNC: [u8; 3] = [0x16, 0xA3, 0x1E];
    if b.rows() < 1 || b.n[0] < 128 {
        return;
    }
    let s = b.search(0, 0, &SYNC, 24);
    if s >= b.n[0] || b.n[0] - s < 128 {
        return;
    }
    let mut m = [0u8; 16];
    b.extract(0, s, &mut m, 128);
    if crc16(&m[2..14], 0x1021, 0x0971) != ((m[14] as u16) << 8 | m[15] as u16) {
        return;
    }
    let ty = match m[3] & 0x0f {
        4 | 5 | 7 | 8 => "Electric",
        0 | 1 | 2 | 9 | 12 => "Gas",
        3 | 11 | 13 => "Water",
        _ => "unknown",
    };
    let mut rd = Reading::new("SCMplus", "Meter", be32(&m[4..]).to_string(), "CRC");
    rd.add_text("Meter type", ty);
    rd.add("Consumption", be32(&m[8..]) as f64, "", 0);
    rd.add("Endpoint type", m[3] as f64, "", 0);
    rd.add(
        "Tamper",
        (((m[12] as u32) << 8) | m[13] as u32) as f64,
        "",
        0,
    );
    out.push(rd);
}
