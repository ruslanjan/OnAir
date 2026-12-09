// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth LE advertising: the link-layer pieces of the advertising physical channel (Core spec vol 6 part B) and the advertising data
//! structures (Core Specification Supplement part A), as scanner apps show them. Receive side only: a CONNECT_IND is shown as a
//! connection request and never followed. Port of core/src/ble/ble_proto.cpp.

use crate::util::hex;

pub const ADV_ACCESS: u32 = 0x8E89_BED6;
pub const ADV_CRC_INIT: u32 = 0x55_5555;
pub const DEV_HZ: f64 = 250e3;
pub const MAX_PDU: usize = 2 + 255;

pub const ADV_IND: i32 = 0;
pub const ADV_DIRECT_IND: i32 = 1;
pub const ADV_NONCONN_IND: i32 = 2;
pub const SCAN_REQ: i32 = 3;
pub const SCAN_RSP: i32 = 4;
pub const CONNECT_IND: i32 = 5;
pub const ADV_SCAN_IND: i32 = 6;
pub const ADV_EXT_IND: i32 = 7;

/// RF channel index 0..39 -> MHz.
pub fn channel_mhz(ch: i32) -> f64 {
    match ch {
        37 => 2402.0,
        38 => 2426.0,
        39 => 2480.0,
        0..=10 => 2404.0 + 2.0 * ch as f64,
        11..=36 => 2428.0 + 2.0 * (ch - 11) as f64,
        _ => 0.0,
    }
}

/// 37, 38 or 39 when `mhz` is within 0.1 MHz of one, else 0.
pub fn adv_channel_of(mhz: f64) -> i32 {
    (37..=39)
        .find(|&c| (mhz - channel_mhz(c)).abs() < 0.1)
        .unwrap_or(0)
}

/// CRC-24 of the bytes as sent (LSB first): the value's low byte is the first CRC byte on the air.
pub fn crc24(d: &[u8], init: u32) -> u32 {
    let mut s = 0u32;
    for i in 0..24 {
        if init >> i & 1 != 0 {
            s |= 1 << (23 - i);
        }
    }
    for &b in d {
        let mut c = b;
        for _ in 0..8 {
            let nb = (s ^ u32::from(c)) & 1;
            c >>= 1;
            s >>= 1;
            if nb != 0 {
                s |= 1 << 23;
                s ^= 0x5A_6000;
            }
        }
    }
    s
}

/// Data whitening for the RF channel index (0..39): the same call whitens and dewhitens.
pub fn whiten(d: &mut [u8], channel: i32) {
    let mut w = (channel as u8).reverse_bits() | 2;
    for v in d.iter_mut() {
        for k in 0..8 {
            if w & 0x80 != 0 {
                w ^= 0x11;
                *v ^= 1 << k;
            }
            w <<= 1;
        }
    }
}

pub fn pdu_type_name(t: i32) -> &'static str {
    const N: [&str; 8] = [
        "ADV_IND",
        "ADV_DIRECT_IND",
        "ADV_NONCONN_IND",
        "SCAN_REQ",
        "SCAN_RSP",
        "CONNECT_IND",
        "ADV_SCAN_IND",
        "ADV_EXT_IND",
    ];
    N.get(t as usize).copied().unwrap_or("reserved")
}

pub fn company_name(id: i32) -> Option<&'static str> {
    const T: &[(i32, &str)] = &[
        (0x0000, "Ericsson"),
        (0x0001, "Nokia"),
        (0x0002, "Intel"),
        (0x0003, "IBM"),
        (0x0004, "Toshiba"),
        (0x0006, "Microsoft"),
        (0x0008, "Motorola"),
        (0x000D, "Texas Instruments"),
        (0x000F, "Broadcom"),
        (0x001D, "Qualcomm"),
        (0x0030, "STMicroelectronics"),
        (0x004C, "Apple"),
        (0x0059, "Nordic Semiconductor"),
        (0x0075, "Samsung"),
        (0x0087, "Garmin"),
        (0x009E, "Bose"),
        (0x00C4, "LG Electronics"),
        (0x00E0, "Google"),
        (0x012D, "Sony"),
        (0x0171, "Amazon"),
        (0x027D, "Huawei"),
        (0x02E5, "Espressif"),
        (0x038F, "Xiaomi"),
        (0x0499, "Ruuvi Innovations"),
        (0xFFFF, "test / no company"),
    ];
    T.iter().find(|c| c.0 == id).map(|c| c.1)
}

pub fn uuid16_name(u: i32) -> Option<&'static str> {
    const T: &[(i32, &str)] = &[
        (0x1800, "Generic Access"),
        (0x1801, "Generic Attribute"),
        (0x1802, "Immediate Alert"),
        (0x1803, "Link Loss"),
        (0x1804, "Tx Power"),
        (0x1805, "Current Time"),
        (0x1808, "Glucose"),
        (0x1809, "Health Thermometer"),
        (0x180A, "Device Information"),
        (0x180D, "Heart Rate"),
        (0x180F, "Battery"),
        (0x1810, "Blood Pressure"),
        (0x1812, "Human Interface Device"),
        (0x1814, "Running Speed and Cadence"),
        (0x1816, "Cycling Speed and Cadence"),
        (0x1818, "Cycling Power"),
        (0x181A, "Environmental Sensing"),
        (0x181B, "Body Composition"),
        (0x181C, "User Data"),
        (0x181D, "Weight Scale"),
        (0x1826, "Fitness Machine"),
        (0xFD6F, "Exposure Notification"),
        (0xFE2C, "Google Fast Pair"),
        (0xFE95, "Xiaomi"),
        (0xFE9F, "Google"),
        (0xFEAA, "Eddystone"),
        (0xFEED, "Tile"),
    ];
    T.iter().find(|c| c.0 == u).map(|c| c.1)
}

pub fn apple_type_name(t: u8) -> Option<&'static str> {
    Some(match t {
        0x02 => "iBeacon",
        0x05 => "AirDrop",
        0x07 => "AirPods / Beats",
        0x09 => "AirPlay target",
        0x0C => "Handoff",
        0x0F => "Nearby Action",
        0x10 => "Nearby Info",
        0x12 => "Find My",
        _ => return None,
    })
}

/// 0 public, 1 random static, 2 resolvable private, 3 non-resolvable private, 4 random (reserved type).
pub fn addr_kind(random: bool, a: &[u8; 6]) -> i32 {
    if !random {
        return 0;
    }
    match a[5] >> 6 {
        3 => 1,
        1 => 2,
        0 => 3,
        _ => 4,
    }
}

pub fn addr_kind_name(k: i32) -> &'static str {
    const N: [&str; 5] = [
        "public",
        "random static",
        "resolvable private",
        "non-resolvable private",
        "random",
    ];
    N.get(k as usize).copied().unwrap_or("?")
}

/// "C0:FF:EE:12:34:56" (most significant byte first, as apps show it).
pub fn addr_text(a: &[u8; 6]) -> String {
    format!(
        "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        a[5], a[4], a[3], a[2], a[1], a[0]
    )
}

fn uuid128(d: &[u8]) -> String {
    let b: Vec<u8> = d[..16].iter().rev().copied().collect();
    uuid_be(&b)
}

fn uuid_be(d: &[u8]) -> String {
    format!(
        "{}-{}-{}-{}-{}",
        hex(&d[0..4]),
        hex(&d[4..6]),
        hex(&d[6..8]),
        hex(&d[8..10]),
        hex(&d[10..16])
    )
}

fn svc16(u: i32) -> String {
    match uuid16_name(u) {
        Some(n) => format!("{n} (0x{u:04X})"),
        None => format!("0x{u:04X}"),
    }
}

/// Scheme byte + encoded URL -> text.
pub fn eddystone_url(d: &[u8]) -> String {
    const SCHEME: [&str; 4] = ["http://www.", "https://www.", "http://", "https://"];
    const EXP: [&str; 14] = [
        ".com/", ".org/", ".edu/", ".net/", ".info/", ".biz/", ".gov/", ".com", ".org", ".edu",
        ".net", ".info", ".biz", ".gov",
    ];
    let Some(&s0) = d.first() else {
        return String::new();
    };
    let mut s = String::from(SCHEME.get(s0 as usize).copied().unwrap_or("?"));
    for &c in &d[1..] {
        if (c as usize) < EXP.len() {
            s += EXP[c as usize];
        } else if c > 0x20 && c < 0x7F {
            s.push(c as char);
        } else {
            s.push('?');
        }
    }
    s
}

/// One advertising channel PDU, decoded.
#[derive(Clone, Debug)]
pub struct Adv {
    pub typ: i32,
    pub ch_sel: bool,
    pub tx_random: bool,
    pub rx_random: bool,
    pub len: usize,
    pub has_adv: bool,
    pub has_peer: bool,
    pub adv: [u8; 6],
    pub peer: [u8; 6],
    pub data: Vec<u8>,
    pub name: String,
    pub name_complete: bool,
    pub flags: i32,
    pub tx_power: i32,
    pub appearance: i32,
    pub services: Vec<String>,
    pub company: i32,
    pub mfr: Vec<u8>,
    pub vendor: String,
    pub beacon: String,
    pub beacon_decoded: bool,
    pub conn_aa: u32,
    pub conn_interval: i32,
    pub adv_mode: i32,
    pub aux_channel: i32,
    pub aux_phy: i32,
    pub adi_sid: i32,
    pub adi_did: i32,
    pub summary: String,
}

impl Default for Adv {
    fn default() -> Self {
        Adv {
            typ: -1,
            ch_sel: false,
            tx_random: false,
            rx_random: false,
            len: 0,
            has_adv: false,
            has_peer: false,
            adv: [0; 6],
            peer: [0; 6],
            data: Vec::new(),
            name: String::new(),
            name_complete: false,
            flags: -1,
            tx_power: 127,
            appearance: -1,
            services: Vec::new(),
            company: -1,
            mfr: Vec::new(),
            vendor: String::new(),
            beacon: String::new(),
            beacon_decoded: false,
            conn_aa: 0,
            conn_interval: 0,
            adv_mode: -1,
            aux_channel: -1,
            aux_phy: -1,
            adi_sid: -1,
            adi_did: -1,
            summary: String::new(),
        }
    }
}

fn add_beacon(o: &mut Adv, s: &str) {
    if !o.beacon.is_empty() {
        o.beacon += "; ";
    }
    o.beacon += s;
    o.beacon_decoded = true;
}

/// Undecoded bytes under a field, vendor or service name: they never replace a decoded beacon of the same device.
fn add_raw(o: &mut Adv, s: &str) {
    if !o.beacon.is_empty() {
        o.beacon += "; ";
    }
    o.beacon += s;
}

// ----------------------------------------------------- sensor payloads in the clear

struct BtHomeObj {
    id: u8,
    name: &'static str,
    bytes: usize,
    sgn: bool,
    factor: f64,
    unit: &'static str,
}

const fn bth(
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
const BTHOME: &[BtHomeObj] = &[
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

fn num_fmt(v: f64, unit: &str) -> String {
    let s = if (v - v.round()).abs() < 1e-6 {
        format!("{v:.0} {unit}")
    } else {
        format!("{v:.2} {unit}")
    };
    s.trim_end().to_string()
}

fn bt_home(d: &[u8]) -> Option<String> {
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

fn pvvx(d: &[u8]) -> Option<String> {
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

fn ruuvi5(d: &[u8]) -> Option<String> {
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

fn uuid16_label(u: i32) -> String {
    match uuid16_name(u) {
        Some(n) => format!("service {n} (0x{u:04X})"),
        None => format!("service (0x{u:04X})"),
    }
}

fn service_data(o: &mut Adv, u: i32, d: &[u8]) {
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

fn manufacturer(o: &mut Adv, d: &[u8]) {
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

fn ad_type_label(t: u8) -> String {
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

fn put6(q: &[u8]) -> [u8; 6] {
    let mut a = [0u8; 6];
    a.copy_from_slice(&q[..6]);
    a
}

/// One advertising-channel PDU (header + payload). None when malformed.
pub fn parse_pdu(p: &[u8]) -> Option<Adv> {
    if p.len() < 2 {
        return None;
    }
    let mut o = Adv {
        typ: (p[0] & 0x0F) as i32,
        ch_sel: p[0] >> 5 & 1 != 0,
        tx_random: p[0] >> 6 & 1 != 0,
        rx_random: p[0] >> 7 & 1 != 0,
        len: p[1] as usize,
        ..Adv::default()
    };
    if o.len + 2 > p.len() {
        return None;
    }
    let q = &p[2..2 + o.len];
    let l = o.len;
    match o.typ {
        ADV_IND | ADV_NONCONN_IND | ADV_SCAN_IND | SCAN_RSP => {
            if !(6..=37).contains(&l) {
                return None;
            }
            o.adv = put6(q);
            o.has_adv = true;
            o.data = q[6..].to_vec();
            let d = o.data.clone();
            parse_ad(&d, &mut o);
        }
        ADV_DIRECT_IND => {
            if l != 12 {
                return None;
            }
            o.adv = put6(q);
            o.peer = put6(&q[6..]);
            o.has_adv = true;
            o.has_peer = true;
        }
        SCAN_REQ => {
            if l != 12 {
                return None;
            }
            o.peer = put6(q);
            o.adv = put6(&q[6..]);
            o.has_adv = true;
            o.has_peer = true;
        }
        CONNECT_IND => {
            if l != 34 {
                return None;
            }
            o.peer = put6(q);
            o.adv = put6(&q[6..]);
            o.has_adv = true;
            o.has_peer = true;
            o.conn_aa = crate::util::le32(&q[12..]);
            o.conn_interval = q[22] as i32 | (q[23] as i32) << 8;
        }
        ADV_EXT_IND => {
            if l < 1 {
                return None;
            }
            let hl = (q[0] & 0x3F) as usize;
            o.adv_mode = (q[0] >> 6) as i32;
            if hl + 1 > l {
                return None;
            }
            if hl > 0 {
                let fl = q[1];
                let mut k = 2;
                let end = 1 + hl;
                let room = |k: usize, m: usize| k + m <= end;
                if fl & 0x01 != 0 {
                    if !room(k, 6) {
                        return None;
                    }
                    o.adv = put6(&q[k..]);
                    o.has_adv = true;
                    k += 6;
                }
                if fl & 0x02 != 0 {
                    if !room(k, 6) {
                        return None;
                    }
                    o.peer = put6(&q[k..]);
                    o.has_peer = true;
                    k += 6;
                }
                if fl & 0x04 != 0 {
                    if !room(k, 1) {
                        return None;
                    }
                    k += 1;
                }
                if fl & 0x08 != 0 {
                    if !room(k, 2) {
                        return None;
                    }
                    let adi = q[k] as i32 | (q[k + 1] as i32) << 8;
                    o.adi_did = adi & 0x0FFF;
                    o.adi_sid = adi >> 12;
                    k += 2;
                }
                if fl & 0x10 != 0 {
                    if !room(k, 3) {
                        return None;
                    }
                    o.aux_channel = (q[k] & 0x3F) as i32;
                    o.aux_phy = ((q[k + 2] >> 5) & 7) as i32;
                    k += 3;
                }
                if fl & 0x20 != 0 {
                    if !room(k, 18) {
                        return None;
                    }
                    k += 18;
                }
                if fl & 0x40 != 0 {
                    if !room(k, 1) {
                        return None;
                    }
                    o.tx_power = q[k] as i8 as i32;
                }
            }
            o.data = q[1 + hl..].to_vec();
            let d = o.data.clone();
            parse_ad(&d, &mut o);
        }
        _ => return None,
    }
    let mut s = String::new();
    match o.typ {
        SCAN_REQ => s = format!("scan request from {}", addr_text(&o.peer)),
        CONNECT_IND => {
            s = format!(
                "connection request from {} (not followed)",
                addr_text(&o.peer)
            )
        }
        ADV_DIRECT_IND => s = format!("directed to {}", addr_text(&o.peer)),
        ADV_EXT_IND => {
            const PHY: [&str; 8] = ["1M", "2M", "Coded", "?", "?", "?", "?", "?"];
            s = "extended".into();
            if o.aux_channel >= 0 {
                s += &format!(
                    ", data on channel {} ({} PHY, not followed)",
                    o.aux_channel,
                    PHY[(o.aux_phy & 7) as usize]
                );
            }
            if o.adi_sid >= 0 {
                s += &format!(", set {}", o.adi_sid);
            }
        }
        _ => {}
    }
    let mut add = |x: &str| {
        if x.is_empty() {
            return;
        }
        if !s.is_empty() {
            s += ", ";
        }
        s += x;
    };
    if !o.name.is_empty() {
        add(&format!("\"{}\"", o.name));
    }
    add(&o.vendor.clone());
    add(&o.beacon.clone());
    if o.tx_power != 127 {
        add(&format!("tx {} dBm", o.tx_power));
    }
    for sv in o.services.iter().take(3) {
        add(sv);
    }
    o.summary = s;
    Some(o)
}

// ---------------------------------------------------------------- building

/// Builder of advertising data (the test signal).
#[derive(Default, Clone)]
pub struct AdBuilder {
    pub b: Vec<u8>,
}

impl AdBuilder {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn add(mut self, typ: u8, v: &[u8]) -> Self {
        self.b.push(v.len() as u8 + 1);
        self.b.push(typ);
        self.b.extend_from_slice(v);
        self
    }
    pub fn flags(self, f: u8) -> Self {
        self.add(0x01, &[f])
    }
    pub fn name(self, s: &str) -> Self {
        self.add(0x09, s.as_bytes())
    }
    pub fn tx_power(self, dbm: i8) -> Self {
        self.add(0x0A, &[dbm as u8])
    }
    pub fn uuid16(self, u: &[u16]) -> Self {
        let v: Vec<u8> = u.iter().flat_map(|x| x.to_le_bytes()).collect();
        self.add(0x03, &v)
    }
    pub fn mfr(self, company: u16, v: &[u8]) -> Self {
        let mut w = company.to_le_bytes().to_vec();
        w.extend_from_slice(v);
        self.add(0xFF, &w)
    }
    pub fn service_data16(self, uuid: u16, v: &[u8]) -> Self {
        let mut w = uuid.to_le_bytes().to_vec();
        w.extend_from_slice(v);
        self.add(0x16, &w)
    }
    pub fn ibeacon(self, uuid: &[u8; 16], major: u16, minor: u16, power: i8) -> Self {
        let mut v = vec![0x02, 0x15];
        v.extend_from_slice(uuid);
        v.extend_from_slice(&major.to_be_bytes());
        v.extend_from_slice(&minor.to_be_bytes());
        v.push(power as u8);
        self.mfr(0x004C, &v)
    }
    pub fn eddystone_url(self, power: i8, scheme: u8, encoded: &[u8]) -> Self {
        let mut v = vec![0x10, power as u8, scheme];
        v.extend_from_slice(encoded);
        self.uuid16(&[0xFEAA]).service_data16(0xFEAA, &v)
    }
    pub fn eddystone_uid(self, power: i8, ns: &[u8; 10], inst: &[u8; 6]) -> Self {
        let mut v = vec![0x00, power as u8];
        v.extend_from_slice(ns);
        v.extend_from_slice(inst);
        v.extend_from_slice(&[0, 0]);
        self.uuid16(&[0xFEAA]).service_data16(0xFEAA, &v)
    }
    pub fn eddystone_tlm(self, mv: u16, temp_c: f64, adv_count: u32, sec_tenths: u32) -> Self {
        let t = (temp_c * 256.0).round() as i16;
        let mut v = vec![0x20, 0x00];
        v.extend_from_slice(&mv.to_be_bytes());
        v.extend_from_slice(&t.to_be_bytes());
        v.extend_from_slice(&adv_count.to_be_bytes());
        v.extend_from_slice(&sec_tenths.to_be_bytes());
        self.uuid16(&[0xFEAA]).service_data16(0xFEAA, &v)
    }
    pub fn exposure(self, rpi: &[u8; 16], meta: &[u8; 4]) -> Self {
        let mut v = rpi.to_vec();
        v.extend_from_slice(meta);
        self.flags(0x1A)
            .uuid16(&[0xFD6F])
            .service_data16(0xFD6F, &v)
    }
}

/// Header + payload: the PDU before whitening; payload already holds AdvA and the rest.
pub fn make_pdu(typ: i32, tx_random: bool, payload: &[u8], rx_random: bool) -> Vec<u8> {
    let mut p = vec![
        (typ as u8 & 0x0F) | if tx_random { 0x40 } else { 0 } | if rx_random { 0x80 } else { 0 },
        payload.len() as u8,
    ];
    p.extend_from_slice(payload);
    p
}

/// AdvA + data.
pub fn adv_payload(adv: &[u8; 6], data: &[u8]) -> Vec<u8> {
    let mut v = adv.to_vec();
    v.extend_from_slice(data);
    v
}

/// The bits on the air, LSB first: preamble, access address, whitened PDU and CRC.
pub fn packet_bits(pdu: &[u8], channel: i32) -> Vec<u8> {
    packet_bits_aa(pdu, channel, ADV_ACCESS, ADV_CRC_INIT)
}

/// The same with any access address and CRC init (the periodic and isochronous channels).
pub fn packet_bits_aa(pdu: &[u8], channel: i32, aa: u32, crc_init: u32) -> Vec<u8> {
    let mut air = pdu.to_vec();
    let c = crc24(pdu, crc_init);
    air.extend_from_slice(&[c as u8, (c >> 8) as u8, (c >> 16) as u8]);
    whiten(&mut air, channel);
    let pre: u8 = if aa & 1 != 0 { 0x55 } else { 0xAA };
    let mut bits = Vec::with_capacity(40 + air.len() * 8);
    bits.extend((0..8).map(|i| pre >> i & 1));
    bits.extend((0..32).map(|i| (aa >> i & 1) as u8));
    for v in air {
        bits.extend((0..8).map(|i| v >> i & 1));
    }
    bits
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whitening_and_crc() {
        // whitening is an involution and depends on the channel
        let mut a = [1u8, 2, 3, 4, 5];
        whiten(&mut a, 37);
        let w37 = a;
        whiten(&mut a, 37);
        assert_eq!(a, [1, 2, 3, 4, 5]);
        whiten(&mut a, 38);
        assert_ne!(a, w37);
        // a known advertising packet: CRC of an empty-ish PDU is deterministic
        let pdu = make_pdu(ADV_NONCONN_IND, true, &[1, 2, 3, 4, 5, 6], false);
        assert_eq!(crc24(&pdu, ADV_CRC_INIT) >> 24, 0);
        assert_eq!(channel_mhz(37), 2402.0);
        assert_eq!(adv_channel_of(2480.05), 39);
    }

    #[test]
    fn parse_beacons() {
        let uuid = [7u8; 16];
        let d = AdBuilder::new().flags(6).ibeacon(&uuid, 100, 7, -59).b;
        let p = make_pdu(
            ADV_IND,
            true,
            &adv_payload(&[1, 2, 3, 4, 5, 0xC0], &d),
            false,
        );
        let a = parse_pdu(&p).unwrap();
        assert!(a.beacon.contains("major 100 minor 7"), "{}", a.beacon);
        assert_eq!(addr_text(&a.adv), "C0:05:04:03:02:01");
        assert!(parse_pdu(&[0, 40, 1]).is_none());
        let e = AdBuilder::new().eddystone_url(-20, 3, b"example\x07").b;
        let p = make_pdu(ADV_NONCONN_IND, true, &adv_payload(&[0; 6], &e), false);
        assert!(
            parse_pdu(&p)
                .unwrap()
                .beacon
                .contains("https://example.com")
        );
        let b = AdBuilder::new()
            .service_data16(0xFCD2, &[0x40, 0x02, 0xCA, 0x09, 0x01, 0x5D])
            .b;
        let p = make_pdu(ADV_NONCONN_IND, true, &adv_payload(&[0; 6], &b), false);
        let a = parse_pdu(&p).unwrap();
        assert!(
            a.beacon.contains("temperature 25.06 C") && a.beacon.contains("battery 93 %"),
            "{}",
            a.beacon
        );
    }
}
