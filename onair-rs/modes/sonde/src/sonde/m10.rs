// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meteomodem M10 (Trimble GPS, type 0x9F) and M10+ (Gtop GPS, 0xAF), and the M20: frame bytes <-> fields and the symbol builders.
//!
//! Facts from rs1729/RS demod/mod/m10m20mod.c (frame layout, scales, serial number, checksum, thermistor, humidity, battery),
//! cross-checked for the M20 against oe5hpm/dxlAPRS src/sondeudp.c and dl9rdz/rdz_ttgo_sonde RX_FSK/src/M10M20.cpp.
//! M10: frame[0] = length (0x64), frame[1] = type, checksum over frame[0..len-2] big endian at the end. Trimble packet 0x8F-20:
//! velocity E, N, U (int16, 0.005 m/s), TOW ms, lat / lon (2^32/360 per degree), height mm, fix flags, sats, GPS-UTC, week.
//! M20: frame[0] = 0x45, frame[1] = 0x20; 0x04 temperature ADC, 0x08 height (int24, cm), 0x0B / 0x0D velocity E / N, 0x0F TOW (s),
//! 0x12 serial (3 bytes), 0x15 counter, 0x18 velocity U, 0x1A week, 0x1C / 0x20 lat / lon (1e-6 deg), 0x26 battery.

use super::bits::*;
use super::dm::*;

const M10_LEN: usize = 0x64;
const POS_SN: usize = 0x5D;
const POS_CNT: usize = 0x62;
const B60: f64 = 1073741824.0 / 90.0;
const LEAP: f64 = 18.0;

fn s16be(f: &[u8], i: usize) -> f64 {
    f64::from(u16be(f, i) as i16)
}

fn parse_m10_serial(s: &str) -> Option<[u8; 5]> {
    let b = s.as_bytes();
    if b.len() != 11 || b[3] != b'-' || b[5] != b'-' {
        return None;
    }
    let hex = |c: u8| (c as char).to_digit(16).map(|v| v as i32);
    let dec = |c: u8| (c as char).to_digit(10).map(|v| v as i32);
    let h = hex(b[0])?;
    let dd = dec(b[1])? * 10 + dec(b[2])?;
    let mid = hex(b[4])?;
    let c = dec(b[6])?;
    let mut n = 0;
    for &ch in &b[7..11] {
        n = n * 10 + dec(ch)?;
    }
    if c > 7 || dd > 15 || n > 8191 {
        return None;
    }
    let v = ((c as u32) << 13) | n as u32;
    Some([mid as u8, 0, ((h << 4) | dd) as u8, v as u8, (v >> 8) as u8])
}

fn m10_serial_raw(s: &str) -> [u8; 5] {
    parse_m10_serial(s).unwrap_or_else(|| {
        let h = fnv(s);
        let v = (1u32 << 13) | ((h >> 4) & 0x1FFF);
        [2, 0, (0x30 | (h & 0xF)) as u8, v as u8, (v >> 8) as u8]
    })
}

fn m10_serial_text(r: &[u8]) -> String {
    let n = u32::from(r[3]) | (u32::from(r[4]) << 8);
    format!(
        "{:1X}{:02}-{:1X}-{:1}{:04}",
        (r[2] >> 4) & 0xF,
        r[2] & 0xF,
        r[0] & 0xF,
        (n >> 13) & 7,
        n & 0x1FFF
    )
}

/// An M10 frame whose checksum is right, else None.
pub fn parse_m10(f: &[u8]) -> Option<Fix> {
    if f.len() < 4 || (f[1] != 0x9F && f[1] != 0xAF) {
        return None;
    }
    let flen = f[0] as usize;
    if flen < M10_LEN || f.len() < flen + 1 {
        return None;
    }
    if u16be(f, flen - 1) != m10_check(&f[..flen - 1]) {
        return None;
    }
    let gtop = f[1] == 0xAF;
    let mut o = Fix::new("M10");
    o.crc_ok = true;
    o.subtype = if gtop { "M10+" } else { "M10" }.into();
    if f.len() > POS_SN + 5 {
        o.serial = m10_serial_text(&f[POS_SN..POS_SN + 5]);
    }
    if !gtop && f[2] == 0x20 && f[0x1D] & 1 == 0 {
        let lat = f64::from(u32be(f, 0x0E) as i32) / B60;
        let lon = f64::from(u32be(f, 0x12) as i32) / B60;
        let alt = f64::from(u32be(f, 0x16) as i32) / 1000.0;
        let ofs = if f[0x1F] <= 40 {
            f64::from(f[0x1F])
        } else {
            LEAP
        };
        let week = fix_trimble_week(i32::from(u16be(f, 0x20)));
        let tow = u32be(f, 0x0A);
        if pos_ok(lat, lon, alt) {
            o.pos = Some((lat, lon, alt));
            o.sats = i32::from(f[0x1E]);
            let (ve, vn, vu) = (
                s16be(f, 4) / 200.0,
                s16be(f, 6) / 200.0,
                s16be(f, 8) / 200.0,
            );
            o.vel = Some((vu, ve.hypot(vn), heading(ve, vn)));
        }
        if week > 0 && tow < 604_800_000 {
            o.time = Some(gps_to_unix_leap(week, f64::from(tow) / 1000.0, ofs));
        }
    } else if gtop {
        let lat = f64::from(u32be(f, 4) as i32) / 1e6;
        let lon = f64::from(u32be(f, 8) as i32) / 1e6;
        let mut a = u24be(f, 0x0C) as i32;
        if a & 0x80_0000 != 0 {
            a -= 0x100_0000;
        }
        let alt = f64::from(a) / 100.0;
        if pos_ok(lat, lon, alt) {
            o.pos = Some((lat, lon, alt));
            let (ve, vn, vu) = (
                s16be(f, 0x0F) / 100.0,
                s16be(f, 0x11) / 100.0,
                s16be(f, 0x13) / 100.0,
            );
            o.vel = Some((vu, ve.hypot(vn), heading(ve, vn)));
        }
        let tm = u24be(f, 0x15) as i64;
        let dt = u24be(f, 0x18) as i64;
        let (hh, mi, ss) = (tm / 10000, tm % 10000 / 100, tm % 100);
        let (dd, mo, yy) = (dt / 10000, dt % 10000 / 100, 2000 + dt % 100);
        if hh < 24 && mi < 60 && ss < 61 && (1..=12).contains(&mo) && (1..=31).contains(&dd) {
            o.time = Some(super::geo::civil_to_unix(yy, mo, dd, hh, mi, ss as f64));
        }
    }
    if flen >= 0x46 {
        let sc = i32::from(f[0x3E]);
        let adc = i32::from(u16le(f, 0x3F).wrapping_sub(0xA000));
        if let Some(t) = m10_ntc_temp(sc, adc) {
            o.temp_c = Some(t);
            let r = f64::from(u24le(f, 0x32)) / 1000.0;
            let c = f64::from(u24le(f, 0x35)) / 1000.0;
            if r > 0.0 && c > 0.0 {
                let mut rh = (c / r - 0.8955) / 0.002;
                if t < 0.0 {
                    rh -= t / 5.5;
                }
                if t < -30.0 {
                    rh *= 1.0 + (-30.0 - t) / 75.0;
                }
                o.humidity = Some(rh.clamp(0.0, 100.0));
            }
        }
        let badc = u16le(f, 0x45);
        if badc > 0 && badc < 1100 {
            o.battery_v = Some(2.709 * f64::from(badc) * 2.5 / 1023.0);
        }
    }
    Some(o)
}

pub fn m10_frame(t: &Truth) -> Vec<u8> {
    let mut f = vec![0u8; M10_LEN + 1];
    f[0] = M10_LEN as u8;
    f[1] = 0x9F;
    f[2] = 0x20;
    let hd = t.heading_deg.to_radians();
    put_be(&mut f, 4, clamp16(t.h_speed * hd.sin() * 200.0).into(), 2);
    put_be(&mut f, 6, clamp16(t.h_speed * hd.cos() * 200.0).into(), 2);
    put_be(&mut f, 8, clamp16(t.v_speed * 200.0).into(), 2);
    let ut = if t.unix_time > 0.0 {
        t.unix_time
    } else {
        1767225600.0
    };
    let (week, tow) = unix_to_gps_leap(ut, LEAP);
    put_be(&mut f, 0x0A, (tow * 1000.0).round() as u64, 4);
    put_be(&mut f, 0x0E, (t.lat * B60).round() as i64 as u64, 4);
    put_be(&mut f, 0x12, (t.lon * B60).round() as i64 as u64, 4);
    put_be(&mut f, 0x16, (t.alt_m * 1000.0).round() as i64 as u64, 4);
    f[0x1C] = 1;
    f[0x1E] = t.sats.clamp(0, 255) as u8;
    f[0x1F] = LEAP as u8;
    put_be(&mut f, 0x20, week as u64, 2);
    if let Some((sc, adc)) = m10_ntc_adc(t.temp_c) {
        f[0x3E] = sc as u8;
        put_le(&mut f, 0x3F, (adc + 0xA000) as u64, 2);
        let tc = t.temp_c;
        let mut rh = t.humidity;
        if tc < -30.0 {
            rh /= 1.0 + (-30.0 - tc) / 75.0;
        }
        if tc < 0.0 {
            rh += tc / 5.5;
        }
        let r = 100000u64;
        let c = (r as f64 * (0.8955 + 0.002 * rh)).round() as u64;
        put_le(&mut f, 0x32, r, 3);
        put_le(&mut f, 0x35, c, 3);
    }
    put_le(
        &mut f,
        0x45,
        (t.battery_v * 1023.0 / (2.709 * 2.5)).round().max(0.0) as u64,
        2,
    );
    f[POS_SN..POS_SN + 5].copy_from_slice(&m10_serial_raw(&t.serial));
    f[POS_CNT] = t.frame as u8;
    let cs = m10_check(&f[..M10_LEN - 1]);
    put_be(&mut f, M10_LEN - 1, cs.into(), 2);
    f
}

pub fn dm_symbols(frame: &[u8]) -> Vec<u8> {
    let mut w = DmWriter::new();
    for _ in 0..32 {
        w.bit(0);
    }
    w.sync();
    for &b in frame {
        w.byte(b);
    }
    w.out
}

pub struct M10Spec;
impl DmSpec for M10Spec {
    const TYPE: &'static str = "M10";
    const RATE: f64 = 9615.0;
    fn frame_length(b0: u8, b1: u8) -> usize {
        if b1 != 0x9F && b1 != 0xAF {
            return 0;
        }
        if (b0 as usize) < M10_LEN || b0 as usize > M10_LEN + 64 {
            return 0;
        }
        b0 as usize + 1
    }
    fn parse(f: &[u8]) -> Option<Fix> {
        parse_m10(f)
    }
}

// ---------------------------------------------------------------- M20

const M20_LEN: usize = 0x45;

fn parse_m20_serial(s: &str) -> Option<u32> {
    let b = s.as_bytes();
    if b.len() != 11 || b[3] != b'-' || b[5] != b'-' {
        return None;
    }
    let dec = |c: u8| (c as char).to_digit(10);
    let y = dec(b[0])?;
    let m = dec(b[1])? * 10 + dec(b[2])?;
    let d = dec(b[4])?;
    let bit = dec(b[6])?;
    let mut n = 0;
    for &ch in &b[7..11] {
        n = n * 10 + dec(ch)?;
    }
    if !(1..=12).contains(&m) || !(1..=8).contains(&d) || bit > 1 || n > 8191 {
        return None;
    }
    Some((y * 12 + (m - 1)) | ((d - 1) << 7) | (n << 10) | (bit << 23))
}

fn m20_serial_text(sn: u32) -> String {
    let ym = sn & 0x7F;
    format!(
        "{}{:02}-{}-{}{:04}",
        ym / 12,
        ym % 12 + 1,
        ((sn >> 7) & 7) + 1,
        (sn >> 23) & 1,
        (sn >> 10) & 0x1FFF
    )
}

pub fn parse_m20(f: &[u8]) -> Option<Fix> {
    if f.len() < 4 || f[1] != 0x20 {
        return None;
    }
    let flen = f[0] as usize;
    if flen < 0x43 || f.len() < flen + 1 {
        return None;
    }
    if u16be(f, flen - 1) != m10_check(&f[..flen - 1]) {
        return None;
    }
    let mut o = Fix::new("M20");
    o.subtype = "M20".into();
    o.crc_ok = true;
    o.serial = m20_serial_text(u24le(f, 0x12));
    let lat = f64::from(u32be(f, 0x1C) as i32) / 1e6;
    let lon = f64::from(u32be(f, 0x20) as i32) / 1e6;
    let mut a = u24be(f, 0x08) as i32;
    if a & 0x80_0000 != 0 {
        a -= 0x100_0000;
    }
    let alt = f64::from(a) / 100.0;
    if pos_ok(lat, lon, alt) {
        o.pos = Some((lat, lon, alt));
        let (ve, vn, vu) = (
            s16be(f, 0x0B) / 100.0,
            s16be(f, 0x0D) / 100.0,
            s16be(f, 0x18) / 100.0,
        );
        o.vel = Some((vu, ve.hypot(vn), heading(ve, vn)));
        let week = fix_trimble_week(i32::from(u16be(f, 0x1A)));
        let tow = u24be(f, 0x0F);
        if week > 0 && tow < 604800 {
            o.time = Some(gps_to_unix_leap(week, f64::from(tow), LEAP));
        }
    }
    let mut adc = i32::from(u16le(f, 4));
    let mut sc = 0;
    if adc > 8191 {
        sc = 2;
        adc -= 8192;
    } else if adc > 4095 {
        sc = 1;
        adc -= 4096;
    }
    o.temp_c = m10_ntc_temp(sc, adc);
    if f[0x26] > 0 {
        o.battery_v = Some(f64::from(f[0x26]) * 3.3 / 255.0);
    }
    Some(o)
}

fn m20_serial(s: &str) -> u32 {
    parse_m20_serial(s).unwrap_or_else(|| {
        let h = fnv(s);
        ((h >> 3) % 120) | (((h >> 10) & 7) << 7) | (((h >> 13) & 0x1FFF) << 10)
    })
}

pub fn m20_frame(t: &Truth) -> Vec<u8> {
    let mut f = vec![0u8; M20_LEN + 1];
    f[0] = M20_LEN as u8;
    f[1] = 0x20;
    if let Some((sc, adc)) = m10_ntc_adc(t.temp_c) {
        put_le(&mut f, 4, (adc + 4096 * sc) as u64, 2);
    }
    f[2] = 0x20;
    f[3] = 0x4E;
    f[6] = 0xD0;
    f[7] = 0x07;
    let alt = (t.alt_m * 100.0).round().clamp(-8388608.0, 8388607.0) as i32;
    put_be(&mut f, 0x08, (alt as u32 & 0xFF_FFFF).into(), 3);
    let hd = t.heading_deg.to_radians();
    put_be(
        &mut f,
        0x0B,
        clamp16(t.h_speed * hd.sin() * 100.0).into(),
        2,
    );
    put_be(
        &mut f,
        0x0D,
        clamp16(t.h_speed * hd.cos() * 100.0).into(),
        2,
    );
    let ut = if t.unix_time > 0.0 {
        t.unix_time
    } else {
        1767225600.0
    };
    let (week, tow) = unix_to_gps_leap(ut, LEAP);
    put_be(&mut f, 0x0F, tow.round() as u64, 3);
    put_le(&mut f, 0x12, m20_serial(&t.serial).into(), 3);
    f[0x15] = t.frame as u8;
    put_be(&mut f, 0x18, clamp16(t.v_speed * 100.0).into(), 2);
    put_be(&mut f, 0x1A, week as u64, 2);
    put_be(&mut f, 0x1C, (t.lat * 1e6).round() as i64 as u64, 4);
    put_be(&mut f, 0x20, (t.lon * 1e6).round() as i64 as u64, 4);
    f[0x26] = (t.battery_v * 255.0 / 3.3).round().clamp(0.0, 255.0) as u8;
    f[0x43] = 0x06;
    let bc = m10_block_check(0x16, &f[2..]);
    put_be(&mut f, 0x16, bc.into(), 2);
    let cs = m10_check(&f[..M20_LEN - 1]);
    put_be(&mut f, M20_LEN - 1, cs.into(), 2);
    f
}

pub struct M20Spec;
impl DmSpec for M20Spec {
    const TYPE: &'static str = "M20";
    const RATE: f64 = 9600.0;
    fn frame_length(b0: u8, b1: u8) -> usize {
        if b1 != 0x20 || !(0x43..=0x6F).contains(&b0) {
            return 0;
        }
        b0 as usize + 1
    }
    fn parse(f: &[u8]) -> Option<Fix> {
        parse_m20(f)
    }
}

pub type M10 = DmDecoder<M10Spec>;
pub type M20 = DmDecoder<M20Spec>;

#[cfg(test)]
mod tests {
    use super::*;
    fn truth() -> Truth {
        Truth {
            serial: "310-2-11329".into(),
            frame: 5,
            lat: 48.1,
            lon: 11.5,
            alt_m: 8000.0,
            v_speed: 4.5,
            h_speed: 12.0,
            heading_deg: 200.0,
            unix_time: 1.8e9,
            temp_c: -30.0,
            humidity: 40.0,
            battery_v: 3.1,
            ..Truth::default()
        }
    }
    #[test]
    fn m10_roundtrip() {
        let t = truth();
        let mut d = M10::new();
        let mut out = Vec::new();
        let s = dm_symbols(&m10_frame(&t));
        d.push(&s, None, 0.0, &mut out);
        d.push(&s, None, 1.0, &mut out);
        assert_eq!(out.len(), 2, "{out:?}");
        let f = &out[0];
        assert!(f.crc_ok);
        assert_eq!(f.serial, "310-2-11329");
        let (la, lo, al) = f.pos.unwrap();
        assert!((la - 48.1).abs() < 1e-6 && (lo - 11.5).abs() < 1e-6 && (al - 8000.0).abs() < 0.01);
        assert!((f.temp_c.unwrap() + 30.0).abs() < 0.3);
        assert!((f.humidity.unwrap() - 40.0).abs() < 0.5);
        assert!((f.time.unwrap() - 1.8e9).abs() < 0.01);
        assert!((f.vel.unwrap().2 - 200.0).abs() < 0.5);
        // inverted
        let inv: Vec<u8> = s.iter().map(|b| b ^ 1).collect();
        let mut out = Vec::new();
        d.reset();
        d.push(&inv, None, 0.0, &mut out);
        assert_eq!(out.len(), 1);
        assert!(out[0].crc_ok);
    }
    #[test]
    fn m20_roundtrip() {
        let mut t = truth();
        t.serial = "211-4-01234".into();
        let mut d = M20::new();
        let mut out = Vec::new();
        d.push(&dm_symbols(&m20_frame(&t)), None, 0.0, &mut out);
        assert_eq!(out.len(), 1);
        let f = &out[0];
        assert!(f.crc_ok);
        assert_eq!(f.serial, "211-4-01234");
        assert!((f.pos.unwrap().2 - 8000.0).abs() < 0.01);
        assert!((f.temp_c.unwrap() + 30.0).abs() < 0.3);
        assert!((f.time.unwrap() - 1.8e9).abs() < 1.0);
    }
}
