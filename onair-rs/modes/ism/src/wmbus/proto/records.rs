// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The data records: VIF / VIFE and DIF decoding.

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Vif {
    pub(super) name: &'static str,
    pub(super) unit: &'static str,
    pub(super) exp: i32,
}

pub(super) const TIME_UNITS: [&str; 4] = ["s", "min", "h", "d"];

pub(super) fn vif_lookup(v: u8) -> Option<Vif> {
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

pub(super) fn fd_name(c: u8) -> Option<&'static str> {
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

pub(super) fn data_len(code: u8) -> i32 {
    const LEN: [i32; 16] = [0, 1, 2, 3, 4, 4, 6, 8, 0, 1, 2, 3, 4, -1, 6, 0];
    LEN[(code & 15) as usize]
}

pub(super) fn fmt_num(v: f64, exp: i32) -> String {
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
