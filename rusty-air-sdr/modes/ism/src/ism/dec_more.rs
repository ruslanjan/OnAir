// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Device decoders for more thermometers, door sensors and utility meters.
//!
//! Written from the protocol descriptions in rtl_433 (GPL-2.0-or-later) src/devices/: acurite.c (606TX, 609TXC), prologue.c,
//! kedsum.c, gt_wt_02.c, bresser_3ch.c, fineoffset.c (WH2), thermopro_tp11.c, thermopro_tp12.c, ft004b.c, ert_scm.c, ert_idm.c,
//! solight_te44.c, kerui.c, springfield.c, honeywell.c. The formats, checks and constants are theirs.
//! Port of core/src/ism/ism_dec_more.cpp.

use super::bits::*;
use super::proto::{Ctx, Out, Reading};

fn i16s(v: u32) -> i32 {
    (v as u16 as i16) as i32
}

/// acurite.c: Acurite 606TX / Technoline TX960 (PPM, 4 repeats of 32 bits, LFSR digest 0x98 / 0xf1).
pub fn acurite606(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let Some(r) = b.find_repeated_row(3, 32) else {
        return;
    };
    if b.n[r] > 33 {
        return;
    }
    let m = b.row(r);
    if m[..4].iter().all(|&x| x == 0) || lfsr_digest8(&m[..3], 0x98, 0xf1) != m[3] {
        return;
    }
    let traw = i16s(((m[1] as u32) << 12) | ((m[2] as u32) << 4));
    let mut rd = Reading::new("Acurite-606TX", "Weather", m[0].to_string(), "CHECKSUM");
    rd.channel = (((m[1] & 0x30) >> 4) + 1) as i32;
    rd.battery = i32::from(m[1] & 0x80 != 0);
    rd.add("Temperature", (traw >> 4) as f64 * 0.1, "C", 1);
    out.push(rd);
}

/// acurite.c: Acurite 609TXC (40 bits: id, status and temperature, temperature, humidity, sum).
pub fn acurite609(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    for row in 0..b.rows() {
        if b.n[row] != 40 {
            continue;
        }
        let m = b.row(row);
        let sum = add_bytes(&m[..4]);
        if sum == 0 || sum & 0xff != m[4] as u32 || m[3] > 100 {
            continue;
        }
        let traw = i16s((((m[1] & 0x0f) as u32) << 12) | ((m[2] as u32) << 4));
        let mut rd = Reading::new("Acurite-609TXC", "Weather", m[0].to_string(), "CHECKSUM");
        rd.battery = i32::from(m[1] & 0x80 == 0);
        rd.add("Temperature", (traw >> 4) as f64 * 0.1, "C", 1);
        rd.add("Humidity", m[3] as f64, "%", 0);
        out.push(rd);
        return;
    }
}

/// prologue.c: Prologue, FreeTec NC-7104 (36 bits PPM, a row repeated 4 times, no check; type nibble 9 or 5).
pub fn prologue(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() < 1 || (b.n[0] != 0 && b.n[0] <= 8) {
        return;
    }
    let Some(r) = b.find_repeated_row(4, 36) else {
        return;
    };
    if b.n[r] > 37 {
        return;
    }
    let m = b.row(r);
    let ty = m[0] >> 4;
    if ty != 9 && ty != 5 {
        return;
    }
    let hum = (((m[3] & 0x0f) as i32) << 4) | (m[4] >> 4) as i32;
    let traw = i16s(((m[2] as u32) << 8) | (m[3] & 0xf0) as u32) >> 4;
    let mut rd = Reading::new(
        "Prologue-TH",
        "Weather",
        ((((m[0] & 0x0f) as u32) << 4) | (m[1] >> 4) as u32).to_string(),
        "REPEAT",
    );
    rd.channel = ((m[1] & 3) + 1) as i32;
    rd.add("Temperature", traw as f64 * 0.1, "C", 1);
    if hum != 0xCC {
        rd.add("Humidity", hum as f64, "%", 0);
    }
    out.push(rd);
}

/// kedsum.c: Kedsum-TH, Pearl NC-7415 (at least 5 empty sync rows, then 42-bit rows repeated 4 times, CRC-4; Fahrenheit).
pub fn kedsum(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() < 5 || (0..5).any(|i| b.n[i] != 0) {
        return;
    }
    let Some(r) = b.find_repeated_row(4, 42) else {
        return;
    };
    if b.n[r] != 42 {
        return;
    }
    let mut m = [0u8; 5];
    b.extract(r, 2, &mut m, 40);
    if crc4(&m[..4], 0x3, 0) ^ (m[4] >> 4) != m[4] & 0xf {
        return;
    }
    let traw = (((m[2] & 0x0f) as i32) << 8) | (m[2] & 0xf0) as i32 | (m[1] & 0x0f) as i32;
    let hum = (((m[3] & 0x0f) as i32) << 4) | ((m[3] & 0xf0) >> 4) as i32;
    let mut rd = Reading::new("Kedsum-TH", "Weather", m[0].to_string(), "CRC");
    rd.channel = (((m[1] & 0x30) >> 4) + 1) as i32;
    rd.battery = i32::from(m[1] >> 6 == 2);
    rd.add(
        "Temperature",
        ((traw - 900) as f64 * 0.1 - 32.0) / 1.8,
        "C",
        1,
    );
    rd.add("Humidity", hum as f64, "%", 0);
    out.push(rd);
}

/// gt_wt_02.c: Globaltronics GT-WT-02 (37 bits, or 39 with two extra leading bits; nibble sum modulo 64).
pub fn gt_wt02(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() < 2 {
        return;
    }
    for row in 0..b.rows() {
        let mut m = [0u8; 5];
        match b.n[row] {
            39 => b.extract(row, 2, &mut m, 37),
            37 => b.extract(row, 0, &mut m, 37),
            _ => continue,
        }
        if m.iter().all(|&x| x == 0) {
            continue;
        }
        let sum: i32 = (m[0] >> 4) as i32
            + (m[0] & 0xF) as i32
            + (m[1] >> 4) as i32
            + (m[1] & 0xF) as i32
            + (m[2] >> 4) as i32
            + (m[2] & 0xF) as i32
            + (m[3] >> 4) as i32
            + (m[3] & 0xe) as i32;
        let chk = (((m[3] & 1) as i32) << 5) + (m[4] >> 3) as i32;
        if sum & 0x3F != chk {
            continue;
        }
        let channel = ((m[1] >> 4) & 3) as i32;
        let tc = (i16s((((m[1] & 0x0f) as u32) << 12) | ((m[2] as u32) << 4)) >> 4) as f64 * 0.1;
        if channel > 2 || !(-20.0..=60.0).contains(&tc) {
            continue;
        }
        let mut hum = (m[3] >> 1) as i32;
        if hum != 10 && hum != 110 && !(20..=90).contains(&hum) {
            continue;
        }
        if hum == 10 {
            hum = 0;
        } else if hum == 110 {
            hum = 100;
        }
        let mut rd = Reading::new("GT-WT02", "Weather", m[0].to_string(), "CHECKSUM");
        rd.channel = channel + 1;
        rd.battery = i32::from((m[1] >> 7) & 1 == 0);
        rd.add("Temperature", tc, "C", 1);
        rd.add("Humidity", hum as f64, "%", 0);
        out.push(rd);
        return;
    }
}

/// bresser_3ch.c: Bresser Thermo-/Hygro-Sensor 3CH (40 bits, inverted, sum check, Fahrenheit).
pub fn bresser3ch(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let Some(r) = b.find_repeated_row(3, 40) else {
        return;
    };
    if b.n[r] > 42 {
        return;
    }
    let row = b.row(r);
    let m: Vec<u8> = row[..5].iter().map(|x| !x).collect();
    if (m[0] as i32 + m[1] as i32 + m[2] as i32 + m[3] as i32 - m[4] as i32) & 0xFF != 0 {
        return;
    }
    let channel = ((m[1] & 0x30) >> 4) as i32;
    let hum = m[3];
    let traw = (((m[1] & 0x0F) as i32) << 8) + m[2] as i32;
    let tf = (traw - 900) as f64 * 0.1;
    if channel == 0 || hum > 100 || !(-20.0..=160.0).contains(&tf) {
        return;
    }
    let mut rd = Reading::new("Bresser-3CH", "Weather", m[0].to_string(), "CHECKSUM");
    rd.channel = channel;
    rd.battery = i32::from(m[1] & 0x80 == 0);
    rd.add("Temperature", (tf - 32.0) / 1.8, "C", 1);
    rd.add("Humidity", hum as f64, "%", 0);
    out.push(rd);
}

/// fineoffset.c: WH2 (48 bits, 0xFF preamble), WH2A (55, 0xFE), WH5 (47, 0xFE), Telldus Proove (49): CRC-8 poly 0x31.
pub fn wh2(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    #[derive(PartialEq)]
    enum M {
        Wh2,
        Wh2a,
        Wh5,
        Tp,
        Tfa,
    }
    if b.rows() < 1 {
        return;
    }
    let nb = b.n[0];
    let b0 = b.byte_at(0, 0);
    let mut m = [0u8; 6];
    let kind = if nb == 48 && b0 == 0xFF {
        b.extract(0, 8, &mut m, 40);
        M::Wh2
    } else if nb == 55 && b0 == 0xFE {
        b.extract(0, 7, &mut m, 48);
        if m[3] == 0xff { M::Tfa } else { M::Wh2a }
    } else if nb == 47 && b0 == 0xFE {
        b.extract(0, 7, &mut m, 40);
        M::Wh5
    } else if nb == 49 && b0 == 0xFF && b.byte_at(0, 1) & 0x80 != 0 {
        b.extract(0, 9, &mut m, 40);
        M::Tp
    } else {
        return;
    };
    if m[4] != crc8(&m[..4], 0x31, 0) {
        return;
    }
    if kind == M::Tfa && add_bytes(&m[..5]) & 0xff != m[5] as u32 {
        return;
    }
    if m[0] >> 4 != 4 {
        return;
    }
    let id = (((m[0] & 0x0F) as i32) << 4) | ((m[1] & 0xF0) >> 4) as i32;
    let mut temp = (((m[1] & 0x0F) as i32) << 8) | m[2] as i32;
    let mut low = false;
    if kind == M::Tfa {
        low = temp & 0x800 != 0;
        temp &= 0x7FF;
        temp -= 400;
    } else if kind == M::Wh5 {
        temp -= 400;
    } else if temp & 0x800 != 0 {
        temp = -(temp & 0x7FF);
    }
    let t = temp as f64 * 0.1;
    if kind == M::Wh5 && !(-40.0..=60.0).contains(&t) {
        return;
    }
    let name = match kind {
        M::Wh2 => "Fineoffset-WH2",
        M::Wh2a => "Fineoffset-WH2A",
        M::Wh5 => "Fineoffset-WH5",
        M::Tp => "Fineoffset-TelldusProove",
        M::Tfa => "TFA-303225",
    };
    let mut rd = Reading::new(name, "Weather", id.to_string(), "CRC");
    if kind == M::Tfa {
        rd.battery = i32::from(!low);
    }
    rd.add("Temperature", t, "C", 1);
    if m[3] != 0xff {
        rd.add("Humidity", m[3] as f64, "%", 0);
    }
    out.push(rd);
}

/// thermopro_tp11.c: ThermoPro TP11 (32 / 33 bits PPM, reflected LFSR digest 0x51 / 0x04).
pub fn tp11(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let Some(r) = b.find_repeated_row(2, 32) else {
        return;
    };
    if b.n[r] > 33 {
        return;
    }
    let m = b.row(r);
    if lfsr_digest8_reflect(&m[..3], 0x51, 0x04) != m[3] {
        return;
    }
    if m[..4].iter().all(|&x| x == 0) || m[..4].iter().all(|&x| x == 0xff) {
        return;
    }
    let dev = ((m[0] as i32) << 4) | (m[1] >> 4) as i32;
    let traw = (((m[1] & 0x0f) as i32) << 8) | m[2] as i32;
    let mut rd = Reading::new("Thermopro-TP11", "Weather", dev.to_string(), "CRC");
    rd.add("Temperature", (traw - 200) as f64 * 0.1, "C", 1);
    out.push(rd);
}

/// thermopro_tp12.c: ThermoPro TP08 / TP12 / TP20 (41 bits PPM, two probes, reflected LFSR digest 0x51 / 0x04).
pub fn tp12(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let need = if b.rows() > 5 { 5 } else { 2 };
    let mut found = None;
    for i in 0..b.rows() {
        if b.n[i] != 41 {
            continue;
        }
        let c = (0..b.rows())
            .filter(|&j| b.n[j] >= 40 && (0..40).all(|k| b.bit(i, k) == b.bit(j, k)))
            .count();
        if c >= need {
            found = Some(i);
            break;
        }
    }
    let Some(r) = found else { return };
    let m = b.row(r);
    if m[..4].iter().all(|&x| x == 0) || lfsr_digest8_reflect(&m[..4], 0x51, 0x04) != m[4] {
        return;
    }
    let raw1 = (((m[2] & 0xf0) as i32) << 4) | m[1] as i32;
    let raw2 = (((m[2] & 0x0f) as i32) << 8) | m[3] as i32;
    let mut rd = Reading::new("Thermopro-TP12", "Weather", m[0].to_string(), "CRC");
    rd.add("Temperature 1 (food)", (raw1 - 200) as f64 * 0.1, "C", 1);
    rd.add(
        "Temperature 2 (barbecue)",
        (raw2 - 200) as f64 * 0.1,
        "C",
        1,
    );
    out.push(rd);
}

/// ft004b.c: FT-004-B (a 46-bit frame sent three times without pauses, 137 / 138 bits; majority vote).
pub fn ft004b(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() < 1 || (b.n[0] != 137 && b.n[0] != 138) {
        return;
    }
    let mut m = [0u8; 6];
    for i in 0..46 {
        let (x, y, z) = (b.bit(0, i), b.bit(0, i + 46), b.bit(0, i + 92));
        if (x & y) | (y & z) | (x & z) != 0 {
            m[i >> 3] |= 0x80 >> (i & 7);
        }
    }
    for v in m.iter_mut() {
        *v = reverse8(*v);
    }
    if m[0] != 0xf4 {
        return;
    }
    let traw = (((m[4] & 0x7) as i32) << 8) | m[3] as i32;
    let mut rd = Reading::new("FT-004B", "Weather", "0", "REPEAT");
    rd.add("Temperature", traw as f64 * 0.05 - 40.0, "C", 1);
    out.push(rd);
}

mod meters_security;
pub use meters_security::*;
