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

mod bresser;
mod tyres;
pub use bresser::*;
pub use tyres::*;
