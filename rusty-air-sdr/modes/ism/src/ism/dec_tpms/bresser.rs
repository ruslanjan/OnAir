// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Written from rtl_433 (GPL-2.0-or-later) src/devices/: bresser_5in1.c, bresser_6in1.c, bresser_7in1.c, tpms_toyota.c,
// tpms_pmv107j.c, tpms_citroen.c, tpms_renault.c, tpms_ford.c, tpms_hyundai_vdo.c, tpms_abarth124.c.
// Port of core/src/ism/ism_dec_tpms.cpp.

//! Bresser 5-in-1, 6-in-1 and 7-in-1 weather stations.

use super::*;

pub(super) fn ones(m: &[u8]) -> u32 {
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

pub(super) fn d2(x: u8) -> i32 {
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
