// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Wireless M-Bus link layer and data records (EN 13757-3 / -4, written from the public descriptions), and the structure of
//! Wize LAN v1.x frames. Port of core/src/wmbus/wmbus_proto.cpp without the AES decryption (it needs the key store).

#[derive(Clone, Copy, PartialEq, Eq, Debug, PartialOrd, Ord, Hash)]
pub enum Phy {
    S1,
    T1,
    C1A,
    C1B,
    R2,
    N1,
    N24,
}

pub const ALL_PHYS: [Phy; 7] = [
    Phy::S1,
    Phy::T1,
    Phy::C1A,
    Phy::C1B,
    Phy::R2,
    Phy::N1,
    Phy::N24,
];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Coding {
    Manchester,
    ThreeOfSix,
    Nrz,
}

#[derive(Clone, Copy, Debug)]
pub struct PhySpec {
    pub chip_rate: f64,
    pub dev_hz: f64,
    pub coding: Coding,
    pub sync: u16,
}

/// Mode N format B (Wize) sync word; format A uses 0xF68D.
pub const SYNC_N_FORMAT_B: u16 = 0xF672;

pub fn phy_name(p: Phy) -> &'static str {
    match p {
        Phy::S1 => "S1",
        Phy::T1 => "T1",
        Phy::C1A => "C1 (A)",
        Phy::C1B => "C1 (B)",
        Phy::R2 => "R2",
        Phy::N1 => "N1",
        Phy::N24 => "N 2.4k",
    }
}

pub fn phy_spec(p: Phy) -> PhySpec {
    let s = |chip_rate, dev_hz, coding, sync| PhySpec {
        chip_rate,
        dev_hz,
        coding,
        sync,
    };
    match p {
        Phy::S1 => s(32768.0, 50e3, Coding::Manchester, 0x7696),
        Phy::T1 => s(100e3, 50e3, Coding::ThreeOfSix, 0x543D),
        Phy::C1A | Phy::C1B => s(100e3, 50e3, Coding::Nrz, 0x543D),
        Phy::R2 => s(4800.0, 6e3, Coding::Manchester, 0x7696),
        Phy::N1 => s(4800.0, 2400.0, Coding::Nrz, 0xF68D),
        // Wize Regional Parameters v1.2: WM2400 GFSK +-2.4 kHz
        Phy::N24 => s(2400.0, 2400.0, Coding::Nrz, 0xF68D),
    }
}

/// CRC-16/EN-13757: polynomial 0x3D65, initial 0, inverted.
pub fn crc16(d: &[u8]) -> u16 {
    let mut c: u16 = 0;
    for &b in d {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x3D65
            } else {
                c << 1
            };
        }
    }
    !c
}

/// The EN 13757-4 3-out-of-6 table.
const T36: [u8; 16] = [
    0x16, 0x0D, 0x0E, 0x0B, 0x1C, 0x19, 0x1A, 0x13, 0x2C, 0x25, 0x26, 0x23, 0x34, 0x31, 0x32, 0x29,
];

pub fn encode36(n: u8) -> u8 {
    T36[(n & 15) as usize]
}

pub fn decode36(six: u32) -> Option<u8> {
    T36.iter()
        .position(|&t| t as u32 == six & 63)
        .map(|i| i as u8)
}

/// Bytes on air for the L field `l` (with the block CRCs).
pub fn air_length(l: u8, format_b: bool) -> usize {
    let n = l as usize + 1;
    if format_b {
        n
    } else if n <= 10 {
        n + 2
    } else {
        n + 2 + 2 * (n - 10).div_ceil(16)
    }
}

/// L field, the body and the block CRCs.
pub fn build_frame(body: &[u8], format_b: bool) -> Vec<u8> {
    let mut out = Vec::new();
    let mut put_crc = |p: &[u8]| {
        let c = crc16(p);
        out.extend_from_slice(p);
        out.push((c >> 8) as u8);
        out.push(c as u8);
    };
    let mut plain = Vec::with_capacity(body.len() + 1);
    if !format_b {
        plain.push(body.len() as u8);
        plain.extend_from_slice(body);
        let first = plain.len().min(10);
        put_crc(&plain[..first]);
        for blk in plain[first..].chunks(16) {
            put_crc(blk);
        }
    } else {
        let ncrc = if 1 + body.len() + 2 <= 128 { 1 } else { 2 };
        plain.push((body.len() + ncrc * 2) as u8);
        plain.extend_from_slice(body);
        if ncrc == 1 {
            put_crc(&plain);
        } else {
            put_crc(&plain[..126]);
            put_crc(&plain[126..]);
        }
    }
    out
}

pub fn mfr_to_string(m: u16) -> String {
    [(m >> 10) & 31, (m >> 5) & 31, m & 31]
        .iter()
        .map(|&v| (v as u8 + 64) as char)
        .collect()
}

pub fn mfr_code(t: &str) -> u16 {
    let b = t.as_bytes();
    let g = |i: usize| (b.get(i).copied().unwrap_or(64).wrapping_sub(64) & 31) as u16;
    (g(0) << 10) | (g(1) << 5) | g(2)
}

pub fn device_type_name(t: u8) -> &'static str {
    match t {
        0x00 => "other",
        0x01 => "oil",
        0x02 => "electricity",
        0x03 => "gas",
        0x04 => "heat (outlet)",
        0x05 => "steam",
        0x06 => "warm water",
        0x07 => "water",
        0x08 => "heat cost allocator",
        0x09 => "compressed air",
        0x0A => "cooling (outlet)",
        0x0B => "cooling (inlet)",
        0x0C => "heat (inlet)",
        0x0D => "heat / cooling",
        0x0E => "bus / system",
        0x0F => "unknown",
        0x15 => "hot water",
        0x16 => "cold water",
        0x17 => "dual water",
        0x18 => "pressure",
        0x19 => "A/D converter",
        0x1A => "smoke detector",
        0x1B => "room sensor",
        0x1C => "gas detector",
        0x20 => "breaker (electricity)",
        0x21 => "valve (gas or water)",
        0x25 => "customer unit",
        0x28 => "waste water",
        0x29 => "garbage",
        0x2A => "carbon dioxide",
        0x31 => "communication controller",
        0x32 => "unidirectional repeater",
        0x33 => "bidirectional repeater",
        0x36 => "radio converter (system)",
        0x37 => "radio converter (meter)",
        _ => "reserved",
    }
}

/// The 8-digit BCD address (bytes in little-endian order).
pub fn bcd_id(b: &[u8]) -> String {
    let mut s = String::with_capacity(8);
    for i in 0..4 {
        let v = b[3 - i];
        s.push((b'0' + ((v >> 4) & 15) % 10) as char);
        s.push((b'0' + (v & 15) % 10) as char);
    }
    s
}

pub fn c_name(c: u8) -> &'static str {
    match c {
        0x44 => "SND-NR (send, no reply)",
        0x46 => "SND-IR (installation)",
        0x47 => "ACC-NR (access)",
        0x48 => "ACC-DMD (demand)",
        0x08 => "RSP-UD (response)",
        0x40 => "SND-NKE",
        0x43 | 0x53 | 0x73 => "SND-UD (send user data)",
        0x5A | 0x7A => "REQ-UD1",
        0x5B | 0x7B => "REQ-UD2",
        _ => "other",
    }
}

pub fn ci_name(ci: u8) -> &'static str {
    match ci {
        0x72 => "long header, variable data",
        0x7A => "short header, variable data",
        0x78 => "variable data, no header",
        0x7B => "compact data, short header",
        0x79 => "compact data, no header",
        0x8C => "extended link layer (short)",
        0x8D => "extended link layer (with payload CRC)",
        0x51 => "data send",
        0x52 => "selection of slaves",
        0x70 => "application error",
        0x71 => "alarm",
        0x69..=0x6B => "reduced format",
        0x90 => "authentication / fragmentation",
        0xA0..=0xB7 => "manufacturer specific",
        _ => "other",
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Vif {
    name: &'static str,
    unit: &'static str,
    exp: i32,
}

const TIME_UNITS: [&str; 4] = ["s", "min", "h", "d"];

fn vif_lookup(v: u8) -> Option<Vif> {
    let v = v & 0x7F;
    let n = (v & 7) as i32;
    let q = (v & 3) as i32;
    let o = |name, unit, exp| Some(Vif { name, unit, exp });
    match v {
        0x00..=0x07 => o("Energy", "Wh", n - 3),
        0x08..=0x0F => o("Energy", "J", n),
        0x10..=0x17 => o("Volume", "m3", n - 6),
        0x18..=0x1F => o("Mass", "kg", n - 3),
        0x20..=0x23 => o("On time", TIME_UNITS[q as usize], 0),
        0x24..=0x27 => o("Operating time", TIME_UNITS[q as usize], 0),
        0x28..=0x2F => o("Power", "W", n - 3),
        0x30..=0x37 => o("Power", "J/h", n),
        0x38..=0x3F => o("Volume flow", "m3/h", n - 6),
        0x40..=0x47 => o("Volume flow", "m3/min", n - 7),
        0x48..=0x4F => o("Volume flow", "m3/s", n - 9),
        0x50..=0x57 => o("Mass flow", "kg/h", n - 3),
        0x58..=0x5B => o("Flow temperature", "C", q - 3),
        0x5C..=0x5F => o("Return temperature", "C", q - 3),
        0x60..=0x63 => o("Temperature difference", "K", q - 3),
        0x64..=0x67 => o("External temperature", "C", q - 3),
        0x68..=0x6B => o("Pressure", "bar", q - 3),
        0x6C => o("Date", "", 0),
        0x6D => o("Date and time", "", 0),
        0x6E => o("Units for heat cost allocators", "", 0),
        0x70..=0x73 => o("Averaging duration", TIME_UNITS[q as usize], 0),
        0x74..=0x77 => o("Actuality duration", TIME_UNITS[q as usize], 0),
        0x78 => o("Fabrication number", "", 0),
        0x79 => o("Enhanced identification", "", 0),
        0x7A => o("Bus address", "", 0),
        _ => None,
    }
}

fn fd_name(c: u8) -> Option<&'static str> {
    Some(match c & 0x7F {
        0x08 => "Access number",
        0x09 => "Medium",
        0x0A => "Manufacturer",
        0x0B => "Parameter set identification",
        0x0C => "Model / version",
        0x0D => "Hardware version",
        0x0E => "Firmware version",
        0x0F => "Software version",
        0x10 => "Customer location",
        0x11 => "Customer",
        0x17 => "Error flags",
        0x74 => "Remaining battery life (days)",
        _ => return None,
    })
}

fn data_len(code: u8) -> i32 {
    const LEN: [i32; 16] = [0, 1, 2, 3, 4, 4, 6, 8, 0, 1, 2, 3, 4, -1, 6, 0];
    LEN[(code & 15) as usize]
}

fn fmt_num(v: f64, exp: i32) -> String {
    let s = v * 10f64.powi(exp);
    if exp < 0 {
        format!("{:.*}", (-exp).min(9) as usize, s)
    } else {
        format!("{s:.0}")
    }
}

/// One data record.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Record {
    pub dif: u8,
    pub func: u8,
    pub storage: i64,
    pub tariff: i32,
    pub subunit: i32,
    pub quantity: String,
    pub value: String,
    pub note: String,
    pub number: Option<f64>,
}

/// The data records of `d`. Returns false when a record is cut off; `mfr_data` is set when manufacturer data follows.
pub fn parse_records(d: &[u8], out: &mut Vec<Record>, mfr_data: &mut bool) -> bool {
    let n = d.len();
    let mut i = 0;
    *mfr_data = false;
    while i < n {
        let dif = d[i];
        i += 1;
        if dif == 0x2F {
            continue; // idle filler
        }
        if dif == 0x0F || dif == 0x1F || dif == 0x7F {
            *mfr_data = true;
            return true;
        }
        let mut r = Record {
            dif,
            func: (dif >> 4) & 3,
            storage: ((dif >> 6) & 1) as i64,
            ..Default::default()
        };
        let mut sh = 1;
        let mut ext = dif & 0x80 != 0;
        let mut k = 0;
        while ext && k < 10 {
            if i >= n {
                return false;
            }
            let e = d[i];
            i += 1;
            r.storage |= ((e & 15) as i64) << sh;
            sh += 4;
            r.tariff |= (((e >> 4) & 3) as i32) << (2 * k);
            r.subunit |= (((e >> 6) & 1) as i32) << k;
            ext = e & 0x80 != 0;
            k += 1;
        }
        if i >= n {
            return false;
        }
        let vif = d[i];
        i += 1;
        let mut vi = Vif::default();
        let known;
        let qty;
        if vif == 0xFD || vif == 0xFB {
            if i >= n {
                return false;
            }
            let c = d[i];
            i += 1;
            let nm = if vif == 0xFD { fd_name(c) } else { None };
            qty = nm.map_or_else(|| format!("VIF {vif:02X} {c:02X}"), str::to_string);
            known = nm.is_some();
            ext = c & 0x80 != 0;
        } else if vif == 0x7C {
            if i >= n {
                return false;
            }
            let l = d[i] as usize;
            i += 1;
            if i + l > n {
                return false;
            }
            qty = d[i..i + l].iter().rev().map(|&c| c as char).collect();
            i += l;
            known = true;
            ext = false;
        } else {
            match vif_lookup(vif) {
                Some(v) => {
                    vi = v;
                    qty = if vif & 0x7F == 0x7F {
                        "manufacturer specific".to_string()
                    } else {
                        v.name.to_string()
                    };
                    known = true;
                }
                None => {
                    if vif & 0x7F == 0x7F {
                        qty = "manufacturer specific".to_string();
                        known = true;
                    } else {
                        qty = format!("VIF {:02X}", vif & 0x7F);
                        known = false;
                    }
                }
            }
            ext = vif & 0x80 != 0;
        }
        let mut k = 0;
        while ext && k < 10 {
            // VIFE: combinable extensions, skipped
            if i >= n {
                return false;
            }
            ext = d[i] & 0x80 != 0;
            i += 1;
            k += 1;
        }
        r.quantity = qty;
        let mut len = data_len(dif);
        let mut code = dif & 15;
        if len < 0 {
            if i >= n {
                return false;
            }
            let lv = d[i];
            i += 1;
            if lv < 0xC0 {
                len = lv as i32;
                code = 13;
            } else {
                *mfr_data = true;
                return true;
            }
        }
        let len = len as usize;
        if i + len > n {
            return false;
        }
        let p = &d[i..i + len];
        i += len;
        match code {
            0 | 8 | 15 => r.value = "-".into(),
            13 => {
                r.value = p
                    .iter()
                    .rev()
                    .map(|&c| {
                        if (32..127).contains(&c) {
                            c as char
                        } else {
                            '.'
                        }
                    })
                    .collect()
            }
            5 => {
                let f = f32::from_le_bytes([p[0], p[1], p[2], p[3]]) as f64;
                r.number = Some(f);
                r.value = fmt_num(f, vi.exp);
            }
            9..=12 | 14 => {
                let mut v = 0f64;
                let mut neg = false;
                for k in (0..len).rev() {
                    let (mut hi, lo) = ((p[k] >> 4) as f64, (p[k] & 15) as f64);
                    if k == len - 1 && p[k] >> 4 == 0xF {
                        neg = true;
                        hi = 0.0;
                    }
                    v = v * 100.0 + hi * 10.0 + lo;
                }
                if neg {
                    v = -v;
                }
                r.number = Some(v);
                r.value = fmt_num(v, vi.exp);
            }
            _ => {
                // 1..4, 6, 7: two's complement integer
                let mut u: u64 = 0;
                for k in (0..len).rev() {
                    u = (u << 8) | p[k] as u64;
                }
                let mut sv = u as i64;
                if len < 8 && (u >> (8 * len - 1)) & 1 != 0 {
                    sv = u.wrapping_sub(1u64 << (8 * len)) as i64;
                }
                let vc = vif & 0x7F;
                if vif == 0x6C && len == 2 {
                    r.value = format!(
                        "{:04}-{:02}-{:02}",
                        2000 + (((p[0] & 0xE0) >> 5) | ((p[1] & 0xF0) >> 1)) as i32,
                        p[1] & 15,
                        p[0] & 31
                    );
                } else if vif == 0x6D && len == 4 {
                    r.value = format!(
                        "{:04}-{:02}-{:02} {:02}:{:02}",
                        2000 + (((p[2] & 0xE0) >> 5) | ((p[3] & 0xF0) >> 1)) as i32,
                        p[3] & 15,
                        p[2] & 31,
                        p[1] & 31,
                        p[0] & 63
                    );
                } else if known && vc != 0x7F && vc != 0x7C {
                    r.number = Some(sv as f64);
                    r.value = fmt_num(sv as f64, vi.exp);
                } else {
                    r.number = Some(sv as f64);
                    r.value = sv.to_string();
                }
            }
        }
        if !vi.unit.is_empty() && r.value != "-" {
            r.value.push(' ');
            r.value.push_str(vi.unit);
        }
        const FN: [&str; 4] = ["", "max", "min", "error"];
        let mut note = String::new();
        if r.storage != 0 {
            note = format!("storage {}", r.storage);
        }
        if r.tariff != 0 {
            note += &format!(
                "{}tariff {}",
                if note.is_empty() { "" } else { ", " },
                r.tariff
            );
        }
        if r.subunit != 0 {
            note += &format!(
                "{}subunit {}",
                if note.is_empty() { "" } else { ", " },
                r.subunit
            );
        }
        if r.func != 0 {
            note += &format!(
                "{}{}",
                if note.is_empty() { "" } else { ", " },
                FN[r.func as usize]
            );
        }
        r.note = note;
        out.push(r);
    }
    true
}

/// Wize LAN v1.x PRES-EXCHANGE layer (CI 0x20): the structure only.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Wize {
    pub vers: u8,
    pub key_sel: u8,
    pub netw_id: u8,
    pub cpt: u16,
    pub app: u8,
    pub l7: Vec<u8>,
    pub hash_kenc: u32,
    pub tstamp: u16,
    pub hash_kmac: u16,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Frame {
    pub crc_ok: bool,
    pub format_b: bool,
    pub l: u8,
    pub c: u8,
    pub ci: u8,
    pub version: u8,
    pub typ: u8,
    pub mfr_code: u16,
    pub mfr: String,
    pub id: String,
    pub type_name: &'static str,
    pub c_name: &'static str,
    pub ci_name: &'static str,
    pub short_header: bool,
    pub long_header: bool,
    pub acc: u8,
    pub status: u8,
    pub config: u16,
    pub encrypted: bool,
    pub status_text: String,
    /// L C M A CI ... without the CRCs.
    pub data: Vec<u8>,
    /// After the CI and the header.
    pub payload: Vec<u8>,
    pub records: Vec<Record>,
    pub has_mfr_data: bool,
    pub error: String,
    pub wize: Option<Wize>,
}

impl Frame {
    pub fn hex(&self) -> String {
        self.data.iter().map(|b| format!("{b:02X}")).collect()
    }
}

/// Check the block CRCs of the air bytes `b` and read the link layer, the transport header and the records. Returns the
/// frame and whether every CRC passed (and the frame is long enough).
pub fn parse_frame(b: &[u8], format_b: bool) -> (Frame, bool) {
    let mut f = Frame {
        format_b,
        ..Default::default()
    };
    if b.len() < 3 {
        f.error = "too short".into();
        return (f, false);
    }
    f.l = b[0];
    if b.len() < air_length(f.l, format_b) {
        f.error = "incomplete".into();
        return (f, false);
    }
    let mut pos = 0;
    let mut ok = true;
    let mut block = |f: &mut Frame, n: usize| {
        let c = crc16(&b[pos..pos + n]);
        let g = ((b[pos + n] as u16) << 8) | b[pos + n + 1] as u16;
        if c != g {
            ok = false;
        }
        f.data.extend_from_slice(&b[pos..pos + n]);
        pos += n + 2;
    };
    let total = f.l as usize + 1;
    if !format_b {
        let mut left = total;
        let first = left.min(10);
        block(&mut f, first);
        left -= first;
        while left > 0 {
            let blk = left.min(16);
            block(&mut f, blk);
            left -= blk;
        }
    } else {
        if total < 3 || (total > 128 && total < 131) {
            f.error = "bad length".into();
            return (f, false);
        }
        if total <= 128 {
            block(&mut f, total - 2);
        } else {
            block(&mut f, 126);
            block(&mut f, total - 128 - 2);
        }
    }
    f.crc_ok = ok;
    if f.data.len() < 11 {
        f.error = "too short for a link layer".into();
        return (f, false);
    }
    let d = f.data.clone();
    f.c = d[1];
    f.c_name = c_name(f.c);
    f.mfr_code = d[2] as u16 | (d[3] as u16) << 8;
    f.mfr = mfr_to_string(f.mfr_code);
    f.id = bcd_id(&d[4..8]);
    f.version = d[8];
    f.typ = d[9];
    f.type_name = device_type_name(f.typ);
    f.ci = d[10];
    f.ci_name = ci_name(f.ci);
    let mut p = 11;
    let mut ci = f.ci;
    let sz = d.len();
    if ci == 0x20 {
        // L6Ctrl (Vers 3, reserved 1, KeySel 4), L6NetwId, L6Cpt (2), L6App, L7Ciph, L6HashKenc (4), L6TStamp (2), L6HashKmac (2)
        f.ci_name = "Wize";
        if sz < p + 13 {
            f.error = "Wize frame too short".into();
            return (f, false);
        }
        let t = sz - 8;
        let w = Wize {
            vers: d[p] >> 5,
            key_sel: d[p] & 15,
            netw_id: d[p + 1],
            cpt: (d[p + 2] as u16) << 8 | d[p + 3] as u16,
            app: d[p + 4],
            l7: d[p + 5..t].to_vec(),
            hash_kenc: u32::from_be_bytes([d[t], d[t + 1], d[t + 2], d[t + 3]]),
            tstamp: (d[t + 4] as u16) << 8 | d[t + 5] as u16,
            hash_kmac: (d[t + 6] as u16) << 8 | d[t + 7] as u16,
        };
        f.encrypted = w.key_sel != 0;
        f.payload = w.l7.clone();
        f.wize = Some(w);
        return (f, ok);
    }
    if ci == 0x8C {
        if p + 3 > sz {
            return (f, ok);
        }
        p += 2;
        ci = d[p];
        p += 1;
    } else if ci == 0x8D {
        if p + 9 > sz {
            return (f, ok);
        }
        // the session number is 4 bytes little-endian after CC and ACC; ENC is its bits 29-31
        if (d[p + 5] >> 5) & 7 != 0 {
            f.encrypted = true;
            f.payload = d[p..].to_vec();
            return (f, ok);
        }
        p += 8;
        ci = d[p];
        p += 1;
    }
    if ci == 0x7A || ci == 0x72 || ci == 0x7B {
        let hl = if ci == 0x72 { 12 } else { 4 };
        if p + hl > sz {
            return (f, ok);
        }
        if ci == 0x72 {
            f.long_header = true;
            p += 8;
        } else {
            f.short_header = true;
        }
        f.acc = d[p];
        f.status = d[p + 1];
        f.config = d[p + 2] as u16 | (d[p + 3] as u16) << 8;
        p += 4;
        f.status_text = match f.status & 3 {
            0 => "ok",
            1 => "busy",
            2 => "application error",
            _ => "alarm",
        }
        .to_string();
        if f.status & 4 != 0 {
            f.status_text += ", low power";
        }
        if f.status & 8 != 0 {
            f.status_text += ", permanent error";
        }
        if f.status & 16 != 0 {
            f.status_text += ", temporary error";
        }
        if (f.config >> 8) & 0x1F != 0 {
            f.encrypted = true;
        }
    }
    f.payload = d[p..].to_vec();
    if !f.encrypted && (ci == 0x7A || ci == 0x72 || ci == 0x78) {
        let mut recs = Vec::new();
        let mut m = false;
        if !parse_records(&f.payload, &mut recs, &mut m) {
            f.error = "record cut off".into();
        }
        f.records = recs;
        f.has_mfr_data = m;
    }
    (f, ok)
}

/// Preamble (`pre` pairs of 0 1), sync word, the coded air bytes and a short tail, as chips. `sync` 0 takes the mode's own.
pub fn encode_chips(p: Phy, air: &[u8], pre: usize, sync: u16) -> Vec<u8> {
    let sp = phy_spec(p);
    let sync = if sync == 0 { sp.sync } else { sync };
    let mut c = Vec::with_capacity(2 * pre + 32 + air.len() * 16 + 8);
    for _ in 0..pre {
        c.push(0);
        c.push(1);
    }
    let nrz = |c: &mut Vec<u8>, v: u32, bits: u32| {
        for i in (0..bits).rev() {
            c.push(((v >> i) & 1) as u8);
        }
    };
    nrz(&mut c, sync as u32, 16);
    if p == Phy::C1A {
        nrz(&mut c, 0x54CD, 16); // mode C sends 0x54 then the frame-format byte
    }
    if p == Phy::C1B {
        nrz(&mut c, 0x543D, 16);
    }
    for &b in air {
        match sp.coding {
            Coding::Manchester => {
                for i in (0..8).rev() {
                    let bit = (b >> i) & 1;
                    c.push(bit);
                    c.push(bit ^ 1);
                }
            }
            Coding::ThreeOfSix => {
                nrz(&mut c, encode36(b >> 4) as u32, 6);
                nrz(&mut c, encode36(b & 15) as u32, 6);
            }
            Coding::Nrz => nrz(&mut c, b as u32, 8),
        }
    }
    for _ in 0..4 {
        c.push(0);
        c.push(1);
    }
    c
}

#[derive(Clone, Debug)]
pub struct ChannelDef {
    pub freq_hz: f64,
    /// 100 / 32.8 kchip/s channels (400 kHz working rate) against the narrow ones (48 kHz).
    pub wide: bool,
    pub fs_out: f64,
    pub lpf_hz: f64,
    pub phys: Vec<Phy>,
}

/// The channels that fit in `rate` around `centre` (169 MHz plan below 300 MHz, else 868 MHz).
pub fn channel_plan(centre: f64, rate: f64) -> Vec<ChannelDef> {
    let mut all = Vec::new();
    let ch = |freq_hz, wide, fs_out, lpf_hz, phys: &[Phy]| ChannelDef {
        freq_hz,
        wide,
        fs_out,
        lpf_hz,
        phys: phys.to_vec(),
    };
    let centre = if centre > 0.0 { centre } else { 868.625e6 };
    if centre < 300e6 {
        for i in 0..6 {
            all.push(ch(
                169.40625e6 + 12.5e3 * i as f64,
                false,
                48e3,
                5500.0,
                &[Phy::N1, Phy::N24],
            ));
        }
    } else {
        // 84 kHz channel filter: +-50 kHz deviation and a 17 kHz (20 ppm) carrier error still pass
        all.push(ch(868.300e6, true, 400e3, 84e3, &[Phy::S1]));
        all.push(ch(868.950e6, true, 400e3, 84e3, &[Phy::T1, Phy::C1A]));
        for f in [868.030e6, 868.090e6, 868.150e6] {
            all.push(ch(f, false, 48e3, 20e3, &[Phy::R2]));
        }
    }
    all.into_iter()
        .filter(|c| (c.freq_hz - centre).abs() + if c.wide { 150e3 } else { 12e3 } <= 0.46 * rate)
        .collect()
}

/// A Wize DATA message body (C, M, A, CI 0x20, the PRES-EXCHANGE header, L7 and the trailer).
#[allow(clippy::too_many_arguments)]
pub fn wize_body(
    mfr: u16,
    id4: [u8; 4],
    version: u8,
    typ: u8,
    c: u8,
    key_sel: u8,
    netw_id: u8,
    cpt: u16,
    app: u8,
    l7: &[u8],
    hash_kenc: u32,
    tstamp: u16,
    hash_kmac: u16,
) -> Vec<u8> {
    let mut b = vec![
        c,
        mfr as u8,
        (mfr >> 8) as u8,
        id4[0],
        id4[1],
        id4[2],
        id4[3],
        version,
        typ,
        0x20,
        (1 << 5) | (key_sel & 15),
        netw_id,
        (cpt >> 8) as u8,
        cpt as u8,
        app,
    ];
    b.extend_from_slice(l7);
    b.extend_from_slice(&hash_kenc.to_be_bytes());
    b.extend_from_slice(&tstamp.to_be_bytes());
    b.extend_from_slice(&hash_kmac.to_be_bytes());
    b
}
