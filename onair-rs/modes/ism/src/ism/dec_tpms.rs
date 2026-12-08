// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Device decoders for TPMS (tyre pressure) sensors, the EV1527 remote and the Bresser / LaCrosse / Fine Offset FSK stations.
//!
//! Written from rtl_433 (GPL-2.0-or-later) src/devices/: schraeder.c, generic_remote.c, bresser_5in1.c, bresser_6in1.c,
//! bresser_7in1.c, lacrosse_tx35.c, fineoffset.c (WH24), tpms_toyota.c, tpms_pmv107j.c, tpms_citroen.c, tpms_renault.c,
//! tpms_ford.c, tpms_hyundai_vdo.c, tpms_abarth124.c. Port of core/src/ism/ism_dec_tpms.cpp.

use super::bits::*;
use super::proto::{Ctx, Out, Reading};

/// schraeder.c: Schrader TPMS (FCC MRXGG4, 68 bits Manchester, CRC-8 poly 0x07 init 0xf0).
pub fn schrader(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.n[0] != 68 {
        return;
    }
    let mut m = [0u8; 8];
    b.extract(0, 4, &mut m, 64);
    if m[7] != crc8(&m[..7], 0x07, 0xf0) {
        return;
    }
    let id =
        (((m[1] & 0x0F) as u64) << 24) | ((m[2] as u64) << 16) | ((m[3] as u64) << 8) | m[4] as u64;
    let mut rd = Reading::new("Schrader", "TPMS", hex_upper(id, 7), "CRC");
    rd.add("Pressure", m[5] as f64 * 25.0 * 0.1, "kPa", 1);
    rd.add("Temperature", m[6] as f64 - 50.0, "C", 0);
    rd.add_text(
        "Flags",
        hex_lower((((m[0] & 0x0F) << 4) | (m[1] >> 4)) as u64, 2),
    );
    out.push(rd);
}

/// schraeder.c: Schrader EG53MA4 (Opel, Saab, Chevrolet; 120 bits Manchester, add checksum).
pub fn schrader_eg53(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.n[0] != 120 {
        return;
    }
    let mut m = [0u8; 10];
    b.extract(0, 40, &mut m, 80);
    if m[1] == 0 && m[2] == 0 && m[4] == 0 && m[5] == 0 && m[7] == 0 && m[8] == 0 {
        return;
    }
    if add_bytes(&m[..9]) & 0xff != m[9] as u32 {
        return;
    }
    let id = ((m[4] as u64) << 16) | ((m[5] as u64) << 8) | m[6] as u64;
    let mut rd = Reading::new("Schrader-EG53MA4", "TPMS", hex_upper(id, 6), "CHECKSUM");
    rd.add("Pressure", m[7] as f64 * 25.0 * 0.1, "kPa", 1);
    rd.add("Temperature", m[8] as f64, "F", 0);
    out.push(rd);
}

/// generic_remote.c: PT2260 / PT2262 / SC2260 / EV1527 remotes and sensors (25 bits PWM; no check, so the code must come twice).
pub fn generic_remote(b: &mut Bits, ctx: &mut Ctx, out: &mut Out) {
    if b.n[0] != 25 {
        return;
    }
    let r = b.row(0);
    let m = [!r[0], !r[1], !r[2], r[3]];
    if m[3] & 0x80 == 0 || (m[0] == 0 && m[1] == 0) || m[2] == 0 {
        return;
    }
    let full = ((m[0] as u32) << 16) | ((m[1] as u32) << 8) | m[2] as u32;
    if !ctx.remote_seen.contains(&full) {
        ctx.remote_seen.push(full); // the first frame of a burst
        return;
    }
    let id = (((m[0] as u32) << 8) | m[1] as u32).to_string();
    if out
        .iter()
        .any(|r| r.model == "Generic-Remote" && r.id == id)
    {
        return;
    }
    let tri: String = (0..12)
        .map(|k| b"0ZX1"[((full >> (22 - 2 * k)) & 3) as usize] as char)
        .collect();
    let mut rd = Reading::new("Generic-Remote", "Remote", id, "REPEAT");
    rd.add_text("Code", hex_lower(full as u64, 6));
    rd.add("Command", m[2] as f64, "", 0);
    rd.add_text("Tri-state", tri);
    out.push(rd);
}

fn ones(m: &[u8]) -> u32 {
    m.iter().map(|b| b.count_ones()).sum()
}

/// bresser_5in1.c: Bresser Weather Center 5-in-1 (FSK, 26 bytes: the first 13 inverted copies of the last 13).
pub fn bresser5in1(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 5] = [0xaa, 0xaa, 0xaa, 0x2d, 0xd4];
    if b.rows() != 1 || b.n[0] < 248 || b.n[0] > 440 {
        return;
    }
    let mut sp = b.search(0, 0, &PRE, 40);
    if sp == b.n[0] {
        return;
    }
    sp += 40;
    let len = b.n[0] - sp;
    let mut msg = [0u8; 26];
    if len.div_ceil(8) < msg.len() {
        return;
    }
    b.extract(0, sp, &mut msg, len.min(26 * 8));
    if (0..13).any(|c| msg[c] ^ msg[c + 13] != 0xff) {
        return;
    }
    // uu: the number of set bits in bytes 14 to 25, as the file documents (its examples agree; rtl_433 does not test it). Without it a
    // message shifted by a bit after the sync word still passes the inverted copy about half the time.
    if ones(&msg[14..26]) != msg[13] as u32 {
        return;
    }
    let tok = msg[20] & 0x0f <= 9;
    let hok = msg[22] & 0x0f <= 9;
    let mut traw = (msg[20] & 0x0f) as i32
        + ((msg[20] & 0xf0) >> 4) as i32 * 10
        + (msg[21] & 0x0f) as i32 * 100;
    if msg[25] & 0x0f != 0 {
        traw = -traw;
    }
    let hum = (msg[22] & 0x0f) as i32 + ((msg[22] & 0xf0) >> 4) as i32 * 10;
    let stype = msg[15] & 0x7f;
    let rain = ((msg[23] & 0x0f) as i32
        + ((msg[23] & 0xf0) >> 4) as i32 * 10
        + (msg[24] & 0x0f) as i32 * 100
        + ((msg[24] & 0xf0) >> 4) as i32 * 1000) as f64
        * 0.1;
    let gauge = (0x39..=0x3b).contains(&stype);
    let mut rd = Reading::new(
        if gauge {
            "Bresser-ProRainGauge"
        } else {
            "Bresser-5in1"
        },
        "Weather",
        msg[14].to_string(),
        "CHECKSUM",
    );
    rd.battery = i32::from(msg[25] & 0x80 == 0);
    if tok {
        rd.add("Temperature", traw as f64 * 0.1, "C", 1);
    }
    if gauge {
        rd.add("Rain", rain * 2.5, "mm", 1);
        out.push(rd);
        return;
    }
    if hok {
        rd.add("Humidity", hum as f64, "%", 0);
    }
    rd.add(
        "Wind gust",
        ((((msg[17] & 0x0f) as i32) << 8) + msg[16] as i32) as f64 * 0.1,
        "m/s",
        1,
    );
    rd.add(
        "Wind speed",
        ((msg[18] & 0x0f) as i32
            + ((msg[18] & 0xf0) >> 4) as i32 * 10
            + (msg[19] & 0x0f) as i32 * 100) as f64
            * 0.1,
        "m/s",
        1,
    );
    rd.add(
        "Wind direction",
        ((msg[17] & 0xf0) >> 4) as f64 * 22.5,
        "deg",
        1,
    );
    rd.add("Rain", rain, "mm", 1);
    out.push(rd);
}

/// bresser_6in1.c: Bresser 6-in-1, 7-in-1 indoor, new 5-in-1, 3-in-1 wind, soil, thermo-hygro, pool (FSK, LFSR-16 digest and add checksum).
pub fn bresser6in1(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 4] = [0xaa, 0xaa, 0x2d, 0xd4];
    const MOIST: [i32; 16] = [0, 7, 13, 20, 27, 33, 40, 47, 53, 60, 67, 73, 80, 87, 93, 99];
    if b.rows() != 1 || b.n[0] < 160 || b.n[0] > 440 {
        return;
    }
    let sp = b.search(0, 0, &PRE, 32) + 32;
    if sp >= b.n[0] || b.n[0] - sp < 18 * 8 {
        return;
    }
    let mut msg = [0u8; 18];
    b.extract(0, sp, &mut msg, 144);
    if (((msg[0] as u16) << 8) | msg[1] as u16) != lfsr_digest16(&msg[2..17], 0x8810, 0x5412) {
        return;
    }
    if add_bytes(&msg[2..18]) & 0xff != 0xff {
        return;
    }
    let id =
        ((msg[2] as u64) << 24) | ((msg[3] as u64) << 16) | ((msg[4] as u64) << 8) | msg[5] as u64;
    let stype = (msg[6] >> 4) as i32;
    let chan = (msg[6] & 7) as i32;
    let bat = ((msg[13] >> 1) & 1) as i32;
    let tok = msg[12] <= 0x99 && (msg[13] & 0xf0) <= 0x90;
    let traw = (msg[12] >> 4) as i32 * 100 + (msg[12] & 0x0f) as i32 * 10 + (msg[13] >> 4) as i32;
    let mut tc = if (msg[13] >> 3) & 1 != 0 {
        (traw - 1000) as f64 * 0.1
    } else {
        traw as f64 * 0.1
    };
    if tc < -50.0 {
        tc = -traw as f64 * 0.1;
    }
    let hum = (msg[14] >> 4) as i32 * 10 + (msg[14] & 0x0f) as i32;
    let (n15, n16) = (!msg[15], !msg[16]);
    let mut uvok = msg[16] & 0x0f == 0 && n15 <= 0x99 && (n16 & 0xf0) <= 0x90;
    let uvraw =
        ((n15 & 0xf0) >> 4) as i32 * 100 + (n15 & 0x0f) as i32 * 10 + ((n16 & 0xf0) >> 4) as i32;
    let (w7, w8, w9) = (!msg[7], !msg[8], !msg[9]);
    let mut wok = w7 <= 0x99 && w8 <= 0x99 && w9 <= 0x99;
    let gust = (w7 >> 4) as i32 * 100 + (w7 & 0x0f) as i32 * 10 + (w8 >> 4) as i32;
    let wavg = (w9 >> 4) as i32 * 100 + (w9 & 0x0f) as i32 * 10 + (w8 & 0x0f) as i32;
    let wdir = ((msg[10] & 0xf0) >> 4) as i32 * 100
        + (msg[10] & 0x0f) as i32 * 10
        + ((msg[11] & 0xf0) >> 4) as i32;
    let (r12, r13, r14) = (!msg[12], !msg[13], !msg[14]);
    let rok = msg[16] & 1 != 0;
    let rraw = (r12 >> 4) as i32 * 100000
        + (r12 & 0x0f) as i32 * 10000
        + (r13 >> 4) as i32 * 1000
        + (r13 & 0x0f) as i32 * 100
        + (r14 >> 4) as i32 * 10
        + (r14 & 0x0f) as i32;
    if stype == 2 || stype == 4 {
        wok = false;
        uvok = false;
    }
    let mo = if stype == 4 && tok && (1..=16).contains(&hum) {
        MOIST[(hum - 1) as usize]
    } else {
        -1
    };
    let mut rd = Reading::new("Bresser-6in1", "Weather", hex_lower(id, 8), "CRC");
    rd.channel = chan;
    if !rok {
        rd.battery = bat;
    }
    if tok {
        rd.add("Temperature", tc, "C", 1);
    }
    if tok && mo < 0 {
        rd.add("Humidity", hum as f64, "%", 0);
    }
    if mo >= 0 {
        rd.add("Moisture", mo as f64, "%", 0);
    }
    if wok {
        rd.add("Wind gust", gust as f64 * 0.1, "m/s", 1);
        rd.add("Wind speed", wavg as f64 * 0.1, "m/s", 1);
        rd.add("Wind direction", wdir as f64, "deg", 0);
    }
    if rok {
        rd.add("Rain", rraw as f64 * 0.1, "mm", 1);
    }
    if uvok {
        rd.add("UV index", uvraw as f64 * 0.1, "", 1);
    }
    rd.add("Sensor type", stype as f64, "", 0);
    out.push(rd);
}

fn d2(x: u8) -> i32 {
    (x >> 4) as i32 * 10 + (x & 0x0f) as i32
}

/// bresser_7in1.c: Bresser 7-in-1 / 3-in-1 / 8-in-1 weather, PM2.5/PM10, CO2, HCHO/VOC (FSK, whitened 0xaa, LFSR-16 digest).
pub fn bresser7in1(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 5] = [0xaa, 0xaa, 0xaa, 0x2d, 0xd4];
    if b.rows() != 1 || b.n[0] < 160 {
        return;
    }
    let sp = b.search(0, 0, &PRE, 40) + 40;
    if sp >= b.n[0] || sp + 21 * 8 >= b.n[0] {
        return;
    }
    let mut msg = [0u8; 25];
    b.extract(0, sp, &mut msg, 200);
    if msg[21] == 0x00 {
        return;
    }
    let stype = (msg[6] >> 4) as i32;
    let chan = (msg[6] & 0x07) as i32;
    for v in msg.iter_mut() {
        *v ^= 0xaa;
    }
    if ((((msg[0] as u16) << 8) | msg[1] as u16) ^ lfsr_digest16(&msg[2..25], 0x8810, 0xba95))
        != 0x6df1
    {
        return;
    }
    let id = (((msg[2] as u32) << 8) | msg[3] as u32).to_string();
    let bat_low = msg[15] & 0x06 == 0x06;
    if stype == 1 || stype == 12 || stype == 13 {
        let wdir = d2(msg[4]) * 10 + (msg[5] >> 4) as i32;
        let wg = d2(msg[7]) * 10 + (msg[8] >> 4) as i32;
        let wa = (msg[8] & 0x0f) as i32 * 100 + d2(msg[9]);
        let rr = d2(msg[10]) * 10000 + d2(msg[11]) * 100 + d2(msg[12]);
        let traw = d2(msg[14]) * 10 + (msg[15] >> 4) as i32;
        let tc = if traw > 600 {
            (traw - 1000) as f64 * 0.1
        } else {
            traw as f64 * 0.1
        };
        let hum = d2(msg[16]);
        let lux = d2(msg[17]) * 10000 + d2(msg[18]) * 100 + d2(msg[19]);
        let uv = d2(msg[20]) * 10 + (msg[21] >> 4) as i32;
        let mut rd = Reading::new("Bresser-7in1", "Weather", id, "CRC");
        rd.battery = i32::from(!bat_low);
        rd.add("Temperature", tc, "C", 1);
        rd.add("Humidity", hum as f64, "%", 0);
        if stype != 12 {
            rd.add("Wind gust", wg as f64 * 0.1, "m/s", 1);
            rd.add("Wind speed", wa as f64 * 0.1, "m/s", 1);
            rd.add("Wind direction", wdir as f64, "deg", 0);
        }
        rd.add("Rain", rr as f64 * 0.1, "mm", 1);
        if stype != 12 {
            rd.add("Light", lux as f64, "lux", 0);
            rd.add("UV index", uv as f64 * 0.1, "", 1);
        }
        if stype == 13 && (msg[23] >> 4) < 10 {
            rd.add(
                "Globe temperature",
                d2(msg[22]) as f64 + (msg[23] >> 4) as f64 * 0.1,
                "C",
                1,
            );
        }
        out.push(rd);
    } else if stype == 8 {
        let mut rd = Reading::new("Bresser-7in1", "Sensor", id, "CRC");
        rd.channel = chan;
        rd.battery = i32::from(!bat_low);
        if msg[10] & 0x0f != 0x0f {
            rd.add(
                "PM2.5",
                ((msg[10] & 0x0f) as i32 * 1000 + d2(msg[11]) * 10 + (msg[12] >> 4) as i32) as f64,
                "ug/m3",
                0,
            );
        }
        if msg[12] & 0x0f != 0x0f {
            rd.add(
                "PM10",
                ((msg[12] & 0x0f) as i32 * 1000 + d2(msg[13]) * 10 + (msg[14] >> 4) as i32) as f64,
                "ug/m3",
                0,
            );
        }
        out.push(rd);
    } else if stype == 10 || stype == 11 {
        let mut rd = Reading::new(
            if stype == 10 {
                "Bresser-CO2"
            } else {
                "Bresser-HCHOVOC"
            },
            "Sensor",
            id,
            "CRC",
        );
        rd.channel = chan;
        rd.battery = i32::from(!bat_low);
        let v = d2(msg[4]) * 100 + d2(msg[5]);
        if msg[5] & 0x0f != 0x0f {
            if stype == 10 {
                rd.add("CO2", v as f64, "ppm", 0);
            } else {
                rd.add("Formaldehyde", v as f64, "ppb", 0);
            }
        }
        if stype == 11 && msg[22] & 0x0f != 0x0f {
            rd.add("VOC level", (msg[22] & 0x0f) as f64, "", 0);
        }
        out.push(rd);
    }
}

pub fn tx29(b: &mut Bits, ctx: &mut Ctx, out: &mut Out) {
    tx29_35(b, ctx, out, false)
}

pub fn tx35(b: &mut Bits, ctx: &mut Ctx, out: &mut Out) {
    tx29_35(b, ctx, out, true)
}

/// lacrosse_tx35.c: LaCrosse TX29-IT / TX35DTH-IT, TFA 30.3159.IT / 30.3155 (FSK, CRC-8 poly 0x31).
fn tx29_35(b: &mut Bits, ctx: &mut Ctx, out: &mut Out, tx35: bool) {
    const PRE: [u8; 3] = [0xa2, 0xdd, 0x49];
    // the two share the frame and differ in the bit width (55 / 105 us); the slicer's measured width tells them apart
    let w = if tx35 { 105.0f32 } else { 55.0 };
    if (ctx.pcm_bit_us - w).abs() > w * 0.2 {
        return;
    }
    for r in 0..b.rows() {
        let sp = b.search(r, 0, &PRE, 24);
        if sp >= b.n[r] {
            continue;
        }
        let mut m = [0u8; 5];
        b.extract(r, sp + 20, &mut m, 40);
        if m[4] != crc8(&m[..4], 0x31, 0x00) {
            continue;
        }
        let mut id = (((m[0] & 0x0f) as i32) << 2) | (m[1] >> 6) as i32;
        let tc =
            10.0 * (m[1] & 0x0f) as f64 + ((m[2] >> 4) & 0x0f) as f64 + 0.1 * (m[2] & 0x0f) as f64
                - 40.0;
        let hum = m[3] & 0x7f;
        if hum == 0x7d {
            id += 0x40;
        }
        let mut rd = Reading::new(
            if tx35 {
                "LaCrosse-TX35DTHIT"
            } else {
                "LaCrosse-TX29IT"
            },
            "Weather",
            id.to_string(),
            "CRC",
        );
        rd.battery = i32::from(m[3] >> 7 == 0);
        rd.add("Temperature", tc, "C", 1);
        if hum != 0x6a && hum != 0x7d {
            rd.add("Humidity", hum as f64, "%", 0);
        }
        if (m[1] >> 5) & 1 != 0 {
            rd.add("New battery", 1.0, "", 0);
        }
        out.push(rd);
    }
}

/// fineoffset.c (fineoffset_WH24_callback): Fine Offset / Ecowitt WH24, WH65, WS69, HP1000, Misol WS2320 (FSK, CRC-8 and add checksum).
pub fn wh24(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 3] = [0xAA, 0x2D, 0xD4];
    let nb = b.n[0];
    if !(190..=268).contains(&nb) {
        return;
    }
    let off = b.search(0, 0, &PRE, 24) + 24;
    if off + 17 * 8 > nb {
        return;
    }
    let mut ty = if nb - off - 17 * 8 < 8 {
        if off < 61 { 24 } else { 65 }
    } else {
        65
    };
    if nb > 215 {
        ty = 69;
    }
    let mut m = [0u8; 25];
    b.extract(0, off, &mut m, 200);
    if m[0] != 0x24 {
        return;
    }
    if crc8(&m[..16], 0x31, 0x00) != 0 || (add_bytes(&m[..16]) & 0xff) as u8 != m[16] {
        return;
    }
    let wdir = m[2] as i32 | (((m[3] & 0x80) as i32) << 1);
    let traw = (((m[3] & 0x07) as i32) << 8) | m[4] as i32;
    let hum = m[5];
    let wsraw = m[6] as i32 | (((m[3] & 0x10) as i32) << 4);
    let gust = m[7];
    let rain = ((m[8] as i32) << 8) | m[9] as i32;
    let uv = ((m[10] as i32) << 8) | m[11] as i32;
    let light = ((m[12] as i32) << 16) | ((m[13] as i32) << 8) | m[14] as i32;
    let wf = if ty == 24 { 1.12 } else { 0.51 };
    let rf = if ty == 24 { 0.3 } else { 0.254 };
    let model = match ty {
        24 => "Fineoffset-WH24",
        65 => "Fineoffset-WH65B",
        _ => "Fineoffset-WS69",
    };
    let mut rd = Reading::new(model, "Weather", m[1].to_string(), "CRC");
    rd.battery = i32::from((m[3] & 0x08) >> 3 == 0);
    if traw != 0x7ff {
        rd.add("Temperature", (traw - 400) as f64 * 0.1, "C", 1);
    }
    if hum != 0xff {
        rd.add("Humidity", hum as f64, "%", 0);
    }
    if wdir != 0x1ff {
        rd.add("Wind direction", wdir as f64, "deg", 0);
    }
    if wsraw != 0x1ff {
        rd.add("Wind speed", wsraw as f64 * 0.125 * wf, "m/s", 1);
    }
    if gust != 0xff {
        rd.add("Wind gust", gust as f64 * wf, "m/s", 1);
    }
    rd.add("Rain", rain as f64 * rf, "mm", 1);
    if uv != 0xffff {
        const UP: [i32; 13] = [
            432, 851, 1210, 1570, 2017, 2450, 2761, 3100, 3512, 3918, 4277, 4650, 5029,
        ];
        let i = UP.iter().take_while(|&&u| u < uv).count();
        rd.add("UV index", i as f64, "", 0);
    }
    if light != 0xffffff {
        rd.add("Light", light as f64 * 0.1, "lux", 1);
    }
    out.push(rd);
}

/// tpms_toyota.c: Toyota / Pacific PMV-C210 (FSK, differential Manchester, CRC-8 poly 0x07 init 0x80, inverted pressure copy).
pub fn toyota(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 2] = [0xa9, 0xe0];
    let mut pos = 0;
    loop {
        pos = b.search(0, pos, &PRE, 12);
        if pos + 156 > b.n[0] {
            return;
        }
        let mut pk = Bits::new();
        let sp = diff_manchester(b, 0, pos + 11, &mut pk, 80);
        let start = pos + 11;
        pos += 2;
        if sp < start || sp - start < 144 {
            continue;
        }
        let m = pk.row(0);
        if crc8(&m[..8], 0x07, 0x80) != m[8] {
            continue;
        }
        let p1 = (((m[4] & 0x7f) as u32) << 1) | (m[5] >> 7) as u32;
        let t = (((m[5] & 0x7f) as u32) << 1) | (m[6] >> 7) as u32;
        let p2 = (m[7] ^ 0xff) as u32;
        if p1 != p2 {
            continue;
        }
        let id = ((m[0] as u64) << 24) | ((m[1] as u64) << 16) | ((m[2] as u64) << 8) | m[3] as u64;
        let mut rd = Reading::new("Toyota", "TPMS", hex_lower(id, 8), "CRC");
        rd.add("Pressure", p1 as f64 * 0.25 - 7.0, "PSI", 2);
        rd.add("Temperature", t as f64 - 40.0, "C", 0);
        rd.add("Status", ((m[4] & 0x80) | (m[6] & 0x7f)) as f64, "", 0);
        out.push(rd);
        return;
    }
}

/// tpms_pmv107j.c: Pacific PMV-107J (Toyota, 315 MHz; FSK differential Manchester, CRC-8 poly 0x13).
pub fn pmv107j(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 1] = [0xf8];
    let mut pos = 0;
    loop {
        pos = b.search(0, pos, &PRE, 6);
        if pos + 67 * 2 > b.n[0] {
            return;
        }
        let mut pk = Bits::new();
        let start = pos + 6;
        let sp = diff_manchester(b, 0, start, &mut pk, 70);
        pos += 2;
        if sp < start || sp - start < 67 * 2 {
            continue;
        }
        let mut m = [0u8; 9];
        m[0] = pk.byte_at(0, 0) >> 6;
        pk.extract(0, 2, &mut m[1..], 64);
        if crc8(&m[..8], 0x13, 0x00) != m[8] {
            continue;
        }
        if m[5] != m[6] ^ 0xff {
            continue;
        }
        let id = ((m[0] as u64) << 26)
            | ((m[1] as u64) << 18)
            | ((m[2] as u64) << 10)
            | ((m[3] as u64) << 2)
            | (m[4] >> 6) as u64;
        let mut rd = Reading::new("PMV-107J", "TPMS", hex_lower(id & 0xffff_ffff, 8), "CRC");
        rd.battery = i32::from((m[4] & 0x20) >> 5 == 0);
        rd.add("Pressure", (m[5] as f64 - 40.0) * 2.48, "kPa", 1);
        rd.add("Temperature", m[7] as f64 - 40.0, "C", 0);
        out.push(rd);
        return;
    }
}

/// The VDO / Continental family: inverted bits, preamble ...aaa9, Manchester.
fn vdo_family(
    b: &mut Bits,
    pre: &[u8],
    plen: usize,
    need: usize,
    step: usize,
    max_bits: usize,
    all_rows: bool,
    mut f: impl FnMut(&Bits) -> bool,
) {
    b.invert();
    let rows = if all_rows { b.rows() } else { 1 };
    for r in 0..rows {
        let mut pos = 0;
        loop {
            pos = b.search(r, pos, pre, plen);
            if pos + need > b.n[r] {
                break;
            }
            let mut pk = Bits::new();
            manchester(b, r, pos + plen, &mut pk, max_bits);
            if f(&pk) {
                return;
            }
            pos += step;
        }
    }
}

fn be32(m: &[u8]) -> u64 {
    ((m[0] as u64) << 24) | ((m[1] as u64) << 16) | ((m[2] as u64) << 8) | m[3] as u64
}

/// tpms_citroen.c: Citroen / Peugeot / Fiat / Mitsubishi VDO (FSK Manchester, XOR of bytes 1 to 9).
pub fn citroen(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    vdo_family(b, &[0xaa, 0xa9], 16, 178, 2, 88, false, |pk| {
        if pk.n[0] < 80 {
            return false;
        }
        let m = pk.row(0);
        if m[6] == 0 || m[7] == 0 || xor_bytes(&m[1..10]) != 0 {
            return false;
        }
        let mut rd = Reading::new("Citroen", "TPMS", hex_lower(be32(&m[1..]), 8), "CHECKSUM");
        rd.add("Pressure", m[6] as f64 * 1.364, "kPa", 0);
        rd.add("Temperature", m[7] as f64 - 50.0, "C", 0);
        rd.add("Repeat", (m[5] & 0x0f) as f64, "", 0);
        rd.add("Flags", (m[5] >> 4) as f64, "", 0);
        out.push(rd);
        true
    });
}

/// tpms_renault.c: Renault Clio / Captur / Zoe, Dacia (FSK Manchester, CRC-8 poly 0x07).
pub fn renault(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    vdo_family(b, &[0xaa, 0xa9], 16, 160, 15, 160, true, |pk| {
        if pk.n[0] < 72 {
            return false;
        }
        let m = pk.row(0);
        if crc8(&m[..8], 0x07, 0x00) != m[8] {
            return false;
        }
        let id = ((m[5] as u64) << 16) | ((m[4] as u64) << 8) | m[3] as u64;
        let mut rd = Reading::new("Renault", "TPMS", hex_lower(id, 6), "CRC");
        rd.add(
            "Pressure",
            ((((m[0] & 0x03) as i32) << 8) | m[1] as i32) as f64 * 0.75,
            "kPa",
            1,
        );
        rd.add("Temperature", m[2] as f64 - 30.0, "C", 0);
        rd.add_text("Flags", hex_lower((m[0] >> 2) as u64, 2));
        out.push(rd);
        true
    });
}

/// tpms_ford.c: Ford Fiesta / Focus / Kuga / Transit, VDO S180084730Z (FSK Manchester, add checksum, known flag patterns only).
pub fn ford(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    vdo_family(b, &[0xaa, 0xa9], 16, 144, 15, 160, true, |pk| {
        if pk.n[0] < 64 {
            return false;
        }
        let m = pk.row(0);
        if add_bytes(&m[..7]) & 0xff != m[7] as u32 {
            return false;
        }
        let (mut learn, mut moving, mut unknown) = (0, 0, 0);
        match m[6] & 0x4c {
            0x8 => learn = 1,
            0x4 => {}
            0x44 => moving = 1,
            x => unknown = x,
        }
        unknown |= m[6] & 0x90;
        if unknown != 0 {
            return false;
        }
        let mut rd = Reading::new("Ford", "TPMS", hex_lower(be32(&m), 8), "CHECKSUM");
        rd.add(
            "Pressure",
            ((((m[6] & 0x20) as i32) << 3) | m[4] as i32) as f64 * 0.25,
            "PSI",
            2,
        );
        if m[5] & 0x80 == 0 {
            rd.add("Temperature", (m[5] & 0x7f) as f64 - 56.0, "C", 0);
        }
        rd.add("Moving", moving as f64, "", 0);
        rd.add("Learn", learn as f64, "", 0);
        out.push(rd);
        true
    });
}

/// tpms_hyundai_vdo.c: Hyundai / Kia VDO TG1C (FSK Manchester, CRC-8 poly 0x07 init 0xaa).
pub fn hyundai(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    vdo_family(b, &[0xaa, 0xaa, 0xaa, 0xa9], 32, 80, 2, 80, false, |pk| {
        if pk.n[0] < 80 {
            return false;
        }
        let m = pk.row(0);
        if crc8(&m[..9], 0x07, 0xaa) != m[9] {
            return false;
        }
        let mut rd = Reading::new("Hyundai-VDO", "TPMS", hex_lower(be32(&m[1..]), 8), "CRC");
        rd.add("Pressure", m[6] as f64 * 1.375, "kPa", 0);
        rd.add("Temperature", m[7] as f64 - 50.0, "C", 0);
        rd.add("Repeat", (m[5] & 0x0f) as f64, "", 0);
        rd.add("State", m[0] as f64, "", 0);
        out.push(rd);
        true
    });
}

/// tpms_abarth124.c: Abarth 124 Spider / Fiat 124 / Mazda MX-5 ND, VDO TG1C (FSK Manchester, XOR of 9 bytes, temperature range).
pub fn abarth(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let nb = b.n[0];
    if !(nb > 150 && nb < 210) {
        return;
    }
    vdo_family(b, &[0xaa, 0xaa, 0xa9], 24, 80, 2, 72, false, |pk| {
        if pk.n[0] < 72 {
            return false;
        }
        let m = pk.row(0);
        if xor_bytes(&m[..9]) != 0 {
            return false;
        }
        let tc = m[6] as f64 - 50.0;
        if !(-50.0..=125.0).contains(&tc) {
            return false;
        }
        let mut rd = Reading::new(
            "Abarth-124Spider",
            "TPMS",
            hex_lower(be32(&m), 8),
            "CHECKSUM",
        );
        rd.add("Pressure", m[5] as f64 * 1.38, "kPa", 0);
        rd.add("Temperature", tc, "C", 0);
        rd.add("Status", m[7] as f64, "", 0);
        out.push(rd);
        true
    });
}
