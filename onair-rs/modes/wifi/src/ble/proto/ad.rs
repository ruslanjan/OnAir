// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Bluetooth LE advertising: the link-layer pieces of the advertising physical channel (Core spec vol 6 part B) and the advertising data
// structures (Core Specification Supplement part A), as scanner apps show them. Receive side only: a CONNECT_IND is shown as a
// connection request and never followed. Port of core/src/ble/ble_proto.cpp.

use super::*;

pub(super) fn add_beacon(o: &mut Adv, s: &str) {
    if !o.beacon.is_empty() {
        o.beacon += "; ";
    }
    o.beacon += s;
    o.beacon_decoded = true;
}

/// Undecoded bytes under a field, vendor or service name: they never replace a decoded beacon of the same device.
pub(super) fn add_raw(o: &mut Adv, s: &str) {
    if !o.beacon.is_empty() {
        o.beacon += "; ";
    }
    o.beacon += s;
}

// ----------------------------------------------------- sensor payloads in the clear

pub(super) struct BtHomeObj {
    pub(super) id: u8,
    pub(super) name: &'static str,
    pub(super) bytes: usize,
    pub(super) sgn: bool,
    pub(super) factor: f64,
    pub(super) unit: &'static str,
}

pub(super) const fn bth(
    id: u8,
    name: &'static str,
    bytes: usize,
    sgn: bool,
    factor: f64,
    unit: &'static str,
) -> BtHomeObj {
    BtHomeObj {
        id,
        name,
        bytes,
        sgn,
        factor,
        unit,
    }
}

/// bthome.io/format v2
pub(super) const BTHOME: &[BtHomeObj] = &[
    bth(0x51, "acceleration", 2, false, 0.001, "m/s2"),
    bth(0x01, "battery", 1, false, 1.0, "%"),
    bth(0x60, "channel", 1, false, 1.0, ""),
    bth(0x12, "CO2", 2, false, 1.0, "ppm"),
    bth(0x56, "conductivity", 2, false, 1.0, "uS/cm"),
    bth(0x09, "count", 1, false, 1.0, ""),
    bth(0x3D, "count", 2, false, 1.0, ""),
    bth(0x3E, "count", 4, false, 1.0, ""),
    bth(0x59, "count", 1, true, 1.0, ""),
    bth(0x5A, "count", 2, true, 1.0, ""),
    bth(0x5B, "count", 4, true, 1.0, ""),
    bth(0x43, "current", 2, false, 0.001, "A"),
    bth(0x5D, "current", 2, true, 0.001, "A"),
    bth(0x08, "dewpoint", 2, true, 0.01, "C"),
    bth(0x5E, "direction", 2, false, 0.01, "deg"),
    bth(0x40, "distance", 2, false, 1.0, "mm"),
    bth(0x41, "distance", 2, false, 0.1, "m"),
    bth(0x42, "duration", 3, false, 0.001, "s"),
    bth(0x4D, "energy", 4, false, 0.001, "kWh"),
    bth(0x0A, "energy", 3, false, 0.001, "kWh"),
    bth(0x4B, "gas", 3, false, 0.001, "m3"),
    bth(0x4C, "gas", 4, false, 0.001, "m3"),
    bth(0x52, "gyroscope", 2, false, 0.001, "deg/s"),
    bth(0x03, "humidity", 2, false, 0.01, "%"),
    bth(0x2E, "humidity", 1, false, 1.0, "%"),
    bth(0x05, "illuminance", 3, false, 0.01, "lx"),
    bth(0x64, "light level", 1, false, 1.0, ""),
    bth(0x06, "mass", 2, false, 0.01, "kg"),
    bth(0x07, "mass", 2, false, 0.01, "lb"),
    bth(0x14, "moisture", 2, false, 0.01, "%"),
    bth(0x2F, "moisture", 1, false, 1.0, "%"),
    bth(0x0D, "PM2.5", 2, false, 1.0, "ug/m3"),
    bth(0x0E, "PM10", 2, false, 1.0, "ug/m3"),
    bth(0x0B, "power", 3, false, 0.01, "W"),
    bth(0x5C, "power", 4, true, 0.01, "W"),
    bth(0x5F, "precipitation", 2, false, 0.1, "mm"),
    bth(0x04, "pressure", 3, false, 0.01, "hPa"),
    bth(0x3F, "rotation", 2, true, 0.1, "deg"),
    bth(0x61, "rotational speed", 2, false, 1.0, "rpm"),
    bth(0x44, "speed", 2, false, 0.01, "m/s"),
    bth(0x57, "temperature", 1, true, 1.0, "C"),
    bth(0x58, "temperature", 1, true, 0.35, "C"),
    bth(0x45, "temperature", 2, true, 0.1, "C"),
    bth(0x02, "temperature", 2, true, 0.01, "C"),
    bth(0x50, "timestamp", 4, false, 1.0, ""),
    bth(0x13, "TVOC", 2, false, 1.0, "ug/m3"),
    bth(0x0C, "voltage", 2, false, 0.001, "V"),
    bth(0x4A, "voltage", 2, false, 0.1, "V"),
    bth(0x4E, "volume", 4, false, 0.001, "L"),
    bth(0x47, "volume", 2, false, 0.1, "L"),
    bth(0x48, "volume", 2, false, 1.0, "mL"),
    bth(0x55, "volume storage", 4, false, 0.001, "L"),
    bth(0x49, "flow", 2, false, 0.001, "m3/h"),
    bth(0x46, "UV index", 1, false, 0.1, ""),
    bth(0x4F, "water", 4, false, 0.001, "L"),
];

pub(super) fn num_fmt(v: f64, unit: &str) -> String {
    let s = if (v - v.round()).abs() < 1e-6 {
        format!("{v:.0} {unit}")
    } else {
        format!("{v:.2} {unit}")
    };
    s.trim_end().to_string()
}

pub(super) fn bt_home(d: &[u8]) -> Option<String> {
    let &h = d.first()?;
    if h >> 5 != 2 {
        return None;
    }
    if h & 1 != 0 {
        return Some("BTHome (encrypted)".into());
    }
    let mut out = String::from("BTHome");
    let n = d.len();
    let mut i = 1;
    while i < n {
        let id = d[i];
        i += 1;
        if id == 0x53 || id == 0x54 {
            if i >= n {
                return Some(out);
            }
            let len = d[i] as usize;
            i += 1;
            if i + len > n {
                return Some(out);
            }
            if id == 0x53 {
                out += &format!(", text {}", String::from_utf8_lossy(&d[i..i + len]));
            }
            i += len;
            continue;
        }
        let Some(f) = BTHOME.iter().find(|k| k.id == id) else {
            return Some(out);
        };
        if i + f.bytes > n {
            return Some(out);
        }
        let mut raw = 0u32;
        for b in 0..f.bytes {
            raw |= u32::from(d[i + b]) << (8 * b);
        }
        i += f.bytes;
        let mut v = f64::from(raw);
        if f.sgn {
            let bit = 1u32 << (f.bytes * 8 - 1);
            v = f64::from((raw ^ bit).wrapping_sub(bit) as i32);
        }
        out += &format!(", {} {}", f.name, num_fmt(v * f.factor, f.unit));
    }
    Some(out)
}

pub(super) fn pvvx(d: &[u8]) -> Option<String> {
    if d.len() != 15 {
        return None;
    }
    let t = f64::from(i16::from_le_bytes([d[6], d[7]])) / 100.0;
    let h = f64::from(u16::from_le_bytes([d[8], d[9]])) / 100.0;
    let mv = u16::from_le_bytes([d[10], d[11]]);
    Some(format!(
        "ATC/pvvx sensor: {t:.2} C, {h:.2} %, battery {mv} mV ({} %)",
        d[12]
    ))
}

pub(super) fn ruuvi5(d: &[u8]) -> Option<String> {
    if d.len() < 18 || d[0] != 5 {
        return None;
    }
    let mut s = String::from("RuuviTag");
    let ti = i16::from_be_bytes([d[1], d[2]]);
    if ti as u16 != 0x8000 {
        s += &format!(", {:.2} C", f64::from(ti) * 0.005);
    }
    let hu = u16::from_be_bytes([d[3], d[4]]);
    if hu != 0xFFFF {
        s += &format!(", {:.2} %", f64::from(hu) * 0.0025);
    }
    let pr = u16::from_be_bytes([d[5], d[6]]);
    if pr != 0xFFFF {
        s += &format!(", {:.2} hPa", (f64::from(pr) + 50000.0) / 100.0);
    }
    let pw = u16::from_be_bytes([d[13], d[14]]);
    if pw >> 5 != 2047 {
        s += &format!(", battery {} mV", (pw >> 5) + 1600);
    }
    Some(s)
}

pub(super) fn uuid16_label(u: i32) -> String {
    match uuid16_name(u) {
        Some(n) => format!("service {n} (0x{u:04X})"),
        None => format!("service (0x{u:04X})"),
    }
}

pub(super) fn service_data(o: &mut Adv, u: i32, d: &[u8]) {
    let n = d.len();
    if u == 0xFCD2
        && let Some(s) = bt_home(d)
    {
        add_beacon(o, &s);
        return;
    }
    if u == 0x181A
        && let Some(s) = pvvx(d)
    {
        add_beacon(o, &s);
        return;
    }
    if u == 0xFEAA && n >= 1 {
        if d[0] == 0x00 && n >= 18 {
            let s = format!(
                "Eddystone UID {} / {}, {} dBm at 0 m",
                hex(&d[2..12]),
                hex(&d[12..18]),
                d[1] as i8
            );
            add_beacon(o, &s);
        } else if d[0] == 0x10 && n >= 3 {
            let s = format!(
                "Eddystone URL {}, {} dBm at 0 m",
                eddystone_url(&d[2..]),
                d[1] as i8
            );
            add_beacon(o, &s);
        } else if d[0] == 0x20 && n >= 14 && d[1] == 0 {
            let mv = u16::from_be_bytes([d[2], d[3]]);
            let t = f64::from(i16::from_be_bytes([d[4], d[5]])) / 256.0;
            let cnt = u32::from_be_bytes([d[6], d[7], d[8], d[9]]);
            let sec = u32::from_be_bytes([d[10], d[11], d[12], d[13]]);
            let s = format!(
                "Eddystone TLM {mv} mV, {t:.1} C, {cnt} adverts, up {:.0} s",
                f64::from(sec) / 10.0
            );
            add_beacon(o, &s);
        } else if d[0] == 0x30 {
            add_beacon(o, "Eddystone EID");
        } else {
            add_beacon(o, "Eddystone");
        }
    } else if u == 0xFD6F && n >= 16 {
        add_beacon(o, &format!("Exposure Notification, RPI {}", hex(&d[..16])));
    } else if n > 0 {
        let s = format!("{} data: {}", uuid16_label(u), hex(d));
        add_raw(o, &s);
    }
}

pub(super) fn manufacturer(o: &mut Adv, d: &[u8]) {
    let n = d.len();
    if n < 2 {
        return;
    }
    o.company = d[0] as i32 | (d[1] as i32) << 8;
    o.mfr = d[2..].to_vec();
    o.vendor = match company_name(o.company) {
        Some(c) => c.into(),
        None => format!("company 0x{:04X}", o.company),
    };
    let mut decoded = false;
    if o.company == 0x0499
        && let Some(s) = ruuvi5(&d[2..])
    {
        add_beacon(o, &s);
        decoded = true;
    }
    if o.company == 0x004C && n >= 3 {
        if d[2] == 0x02 && n >= 25 && d[3] == 0x15 {
            let s = format!(
                "iBeacon {} major {} minor {}, {} dBm at 1 m",
                uuid_be(&d[4..20]),
                u16::from_be_bytes([d[20], d[21]]),
                u16::from_be_bytes([d[22], d[23]]),
                d[24] as i8
            );
            add_beacon(o, &s);
            o.vendor = "Apple: iBeacon".into();
            decoded = true;
        } else if let Some(t) = apple_type_name(d[2]) {
            o.vendor = format!("Apple: {t}");
        }
    }
    if !decoded && !o.mfr.is_empty() {
        let s = format!("{} data: {}", o.vendor, hex(&d[2..]));
        add_raw(o, &s);
    }
}

pub(super) fn ad_type_label(t: u8) -> String {
    const TS: &[(u8, &str)] = &[
        (0x12, "Peripheral Connection Interval Range"),
        (0x14, "Solicitation 16-bit UUIDs"),
        (0x15, "Solicitation 128-bit UUIDs"),
        (0x17, "Public Target Address"),
        (0x18, "Random Target Address"),
        (0x1A, "Advertising Interval"),
        (0x1B, "LE Bluetooth Device Address"),
        (0x1F, "Solicitation 32-bit UUIDs"),
        (0x20, "Service Data 32-bit UUID"),
        (0x21, "Service Data 128-bit UUID"),
        (0x24, "URI"),
    ];
    match TS.iter().find(|x| x.0 == t) {
        Some(x) => format!("{} (0x{t:02X})", x.1),
        None => format!("AD type (0x{t:02X})"),
    }
}

/// The AD structures (length, type, data).
pub fn parse_ad(d: &[u8], o: &mut Adv) {
    let n = d.len();
    let mut i = 0;
    while i < n {
        let len = d[i] as usize;
        if len == 0 || i + 1 + len > n {
            break;
        }
        let typ = d[i + 1];
        let v = &d[i + 2..i + 1 + len];
        let m = v.len();
        match typ {
            0x01 if m >= 1 => o.flags = v[0] as i32,
            0x02 | 0x03 => {
                for k in (0..m / 2 * 2).step_by(2) {
                    o.services.push(svc16(v[k] as i32 | (v[k + 1] as i32) << 8));
                }
            }
            0x04 | 0x05 => {
                for k in (0..m / 4 * 4).step_by(4) {
                    o.services
                        .push(format!("0x{:08X}", crate::util::le32(&v[k..])));
                }
            }
            0x06 | 0x07 => {
                for k in (0..m / 16 * 16).step_by(16) {
                    o.services.push(uuid128(&v[k..]));
                }
            }
            0x08 | 0x09 => {
                if o.name.is_empty() || typ == 0x09 {
                    o.name = v
                        .iter()
                        .map(|&c| {
                            if c >= 0x20 && c != 0x7F {
                                c as char
                            } else {
                                '?'
                            }
                        })
                        .collect();
                    o.name_complete = typ == 0x09;
                }
            }
            0x0A if m >= 1 => o.tx_power = v[0] as i8 as i32,
            0x16 if m >= 2 => {
                let u = v[0] as i32 | (v[1] as i32) << 8;
                let s = svc16(u);
                if !o.services.contains(&s) {
                    o.services.push(s);
                }
                service_data(o, u, &v[2..]);
            }
            0x19 if m >= 2 => o.appearance = v[0] as i32 | (v[1] as i32) << 8,
            0x12 | 0x14 | 0x15 | 0x17 | 0x18 | 0x1A | 0x1B | 0x1F | 0x20 | 0x21 | 0x24
                if m >= 1 =>
            {
                let s = format!("{}: {}", ad_type_label(typ), hex(v));
                add_raw(o, &s);
            }
            0xFF => manufacturer(o, v),
            _ => {}
        }
        i += 1 + len;
    }
}
