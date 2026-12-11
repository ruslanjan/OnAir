// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Port of core/src/ism/ism_dec_energy.cpp.

//! Z-Wave (not an rtl_433 decoder: it follows ITU-T G.9959): command classes, values and the three rates.

use super::*;

// ---------------------------------------------------------------- Z-Wave (ITU-T G.9959), passive and never decrypted
// R1: 9.6 kbit/s Manchester FSK, R2: 40 kbit/s NRZ FSK, R3: 100 kbit/s GFSK (NRZ). A frame is a 0x55 preamble, the start of
// frame 0xF0, then HomeID(4) Src(1) FC(2) Len(1) Dst(1) payload and the check: 0xFF ^ XOR of the bytes (R1, R2) or CRC-16 CCITT,
// init 0x1D0F (R3). Len counts the whole MPDU. Both line polarities and (R1) both Manchester phases are tried; the check decides.

pub fn zw_class_name(c: u8) -> &'static str {
    match c {
        0x00 => "No Operation",
        0x01 => "Z-Wave Protocol",
        0x20 => "Basic",
        0x25 => "Switch Binary",
        0x26 => "Switch Multilevel",
        0x30 => "Sensor Binary",
        0x31 => "Sensor Multilevel",
        0x32 => "Meter",
        0x56 => "CRC-16 Encap",
        0x59 => "Association Group Info",
        0x5E => "Z-Wave Plus Info",
        0x60 => "Multi Channel",
        0x70 => "Configuration",
        0x71 => "Notification",
        0x72 => "Manufacturer Specific",
        0x73 => "Powerlevel",
        0x7A => "Firmware Update",
        0x80 => "Battery",
        0x84 => "Wake Up",
        0x85 => "Association",
        0x86 => "Version",
        0x8E => "Multi Channel Association",
        0x98 => "Security S0",
        0x9F => "Security S2",
        _ => "",
    }
}

pub fn zw_command(c: u8, k: u8) -> &'static str {
    let pick = |l: &[(u8, &'static str)]| l.iter().find(|e| e.0 == k).map_or("", |e| e.1);
    match c {
        0x20 | 0x25 => pick(&[(1, "Set"), (2, "Get"), (3, "Report")]),
        0x26 => pick(&[
            (1, "Set"),
            (2, "Get"),
            (3, "Report"),
            (4, "Start Level Change"),
            (5, "Stop Level Change"),
        ]),
        0x30 => pick(&[(2, "Get"), (3, "Report")]),
        0x31 => pick(&[
            (1, "Supported Get"),
            (2, "Supported Report"),
            (4, "Get"),
            (5, "Report"),
        ]),
        0x32 => pick(&[
            (1, "Get"),
            (2, "Report"),
            (3, "Supported Get"),
            (4, "Supported Report"),
            (5, "Reset"),
        ]),
        0x71 => pick(&[
            (4, "Get"),
            (5, "Report"),
            (7, "Supported Get"),
            (8, "Supported Report"),
        ]),
        0x80 => pick(&[(2, "Get"), (3, "Report")]),
        0x84 => pick(&[
            (4, "Interval Set"),
            (5, "Notification"),
            (6, "Interval Get"),
            (7, "Interval Report"),
            (8, "No More Information"),
        ]),
        0x00 => "NOP",
        0x01 => pick(&[
            (1, "Node Info"),
            (2, "Request Node Info"),
            (4, "Assign IDs"),
            (0x0C, "Find Nodes In Range"),
            (0x0D, "Get Nodes In Range"),
        ]),
        _ => "",
    }
}

pub(super) fn zw_value(p: &[u8], size: usize) -> Option<f64> {
    if !matches!(size, 1 | 2 | 4) || p.len() < size {
        return None;
    }
    let mut v: u32 = 0;
    for &x in &p[..size] {
        v = (v << 8) | x as u32;
    }
    Some(match size {
        1 => v as u8 as i8 as f64,
        2 => v as u16 as i16 as f64,
        _ => v as i32 as f64,
    })
}

/// The application payload (command class, command, the common reports). Security S0 / S2 payloads are not decrypted.
pub fn zw_payload(rd: &mut Reading, p: &[u8]) {
    let n = p.len();
    if n == 0 {
        return;
    }
    let cc = p[0];
    let cmd = if n > 1 { p[1] } else { 0 };
    let cn = zw_class_name(cc);
    rd.add_both(
        "Command Class",
        cc as f64,
        if cn.is_empty() {
            format!("0x{}", hex_upper(cc as u64, 2))
        } else {
            cn.to_owned()
        },
    );
    if cc == 0x98 || cc == 0x9F {
        rd.add_text("Command", "encrypted");
        return;
    }
    if n < 2 {
        return;
    }
    let cs = zw_command(cc, cmd);
    rd.add_text(
        "Command",
        if cs.is_empty() {
            format!("0x{}", hex_upper(cmd as u64, 2))
        } else {
            cs.to_owned()
        },
    );
    if matches!(cc, 0x20 | 0x25 | 0x26) && (cmd == 1 || cmd == 3) && n >= 3 {
        if cc == 0x25 {
            rd.add_text(
                "Value",
                match p[2] {
                    0 => "off".to_owned(),
                    0xFF => "on".to_owned(),
                    v => v.to_string(),
                },
            );
        } else {
            rd.add("Level", p[2] as f64, if p[2] <= 99 { "%" } else { "" }, 0);
        }
    } else if cc == 0x30 && cmd == 3 && n >= 3 {
        rd.add_text("State", if p[2] != 0 { "triggered" } else { "idle" });
    } else if cc == 0x80 && cmd == 3 && n >= 3 {
        if p[2] == 0xFF {
            rd.add_text("Battery level", "low");
        } else {
            rd.add("Battery level", p[2] as f64, "%", 0);
        }
    } else if cc == 0x84 && cmd == 7 && n >= 5 {
        rd.add(
            "Wake up interval",
            (((p[2] as u32) << 16) | ((p[3] as u32) << 8) | p[4] as u32) as f64,
            "s",
            0,
        );
    } else if cc == 0x71 && cmd == 5 && n >= 4 {
        rd.add("Alarm type", p[2] as f64, "", 0);
        rd.add("Alarm level", p[3] as f64, "", 0);
    } else if (cc == 0x31 && cmd == 5 && n >= 4) || (cc == 0x32 && cmd == 2 && n >= 4) {
        let sensor = cc == 0x31;
        let (ty, fmt) = (p[2], p[3]);
        let size = (fmt & 7) as usize;
        let scale = ((fmt >> 3) & 3) as usize;
        let prec = (fmt >> 5) as usize;
        if n < 4 + size {
            return;
        }
        let Some(raw) = zw_value(&p[4..], size) else {
            return;
        };
        let v = raw / 10f64.powi(prec as i32);
        let (name, unit): (&str, &'static str) = if sensor {
            let s = scale != 0;
            match ty {
                1 => ("Temperature", if s { "F" } else { "C" }),
                2 => ("General", if s { "" } else { "%" }),
                3 => ("Luminance", if s { "lux" } else { "%" }),
                4 => ("Power", if s { "BTU/h" } else { "W" }),
                5 => ("Humidity", if s { "g/m3" } else { "%" }),
                8 => ("Pressure", if s { "inHg" } else { "kPa" }),
                0x0F => ("Voltage", if s { "mV" } else { "V" }),
                0x10 => ("Current", if s { "mA" } else { "A" }),
                0x11 => ("CO2", "ppm"),
                0x1B => ("UV index", ""),
                _ => ("Sensor", ""),
            }
        } else {
            const EL: [&str; 4] = ["kWh", "kVAh", "W", "pulses"];
            const GAS: [&str; 4] = ["m3", "ft3", "", "pulses"];
            const WAT: [&str; 4] = ["m3", "ft3", "gal", "pulses"];
            match ty & 0x1F {
                1 => (if scale == 2 { "Power" } else { "Energy" }, EL[scale]),
                2 => ("Gas", GAS[scale]),
                3 => ("Water", WAT[scale]),
                _ => ("Meter", ""),
            }
        };
        rd.add(name, v, unit, prec);
    }
}

/// The Z-Wave MPDU fields shared by the ISM decoder and the Z-Wave mode: `m` is the whole checked MPDU.
pub fn zw_reading(model: &str, m: &[u8], crc: bool) -> Reading {
    let home = ((m[0] as u32) << 24) | ((m[1] as u32) << 16) | ((m[2] as u32) << 8) | m[3] as u32;
    let (src, dst) = (m[4], m[8]);
    let mut rd = Reading::new(
        model,
        "Z-Wave",
        format!("{home:08X}:{src}"),
        if crc { "CRC" } else { "CHECKSUM" },
    );
    rd.add_text("Home ID", hex_upper(home as u64, 8));
    rd.add_both("Source", src as f64, "");
    rd.add_both(
        "Destination",
        dst as f64,
        if dst == 0xFF { "broadcast" } else { "" },
    );
    let ht = m[5] & 0x0F;
    rd.add_text(
        "Frame",
        match ht {
            1 => "Singlecast".to_owned(),
            2 => "Multicast".to_owned(),
            3 => "Ack".to_owned(),
            8 => "Routed".to_owned(),
            _ => format!("Type {ht}"),
        },
    );
    rd.add("Sequence", (m[6] & 0x0F) as f64, "", 0);
    if m[5] & 0x40 != 0 {
        rd.add_text("Ack requested", "yes");
    }
    zw_payload(&mut rd, &m[9..m.len() - if crc { 2 } else { 1 }]);
    rd
}

pub(super) fn zwave(b: &mut Bits, out: &mut Out, rate: i32) {
    const PRE: [u8; 2] = [0x55, 0xF0];
    let mc = rate == 1;
    let crc = rate == 3;
    let n0 = out.len();
    for row in 0..b.rows() {
        for inv in 0..2u8 {
            for ph in 0..(if mc { 2 } else { 1 }) {
                let mut s = Bits::new();
                if mc {
                    let mut src = b.clone();
                    if inv != 0 {
                        src.invert();
                    }
                    manchester(&src, row, ph, &mut s, 0);
                } else {
                    for i in 0..b.n[row] {
                        s.add_bit(b.bit(row, i) ^ inv != 0);
                    }
                }
                let mut pos = 0;
                while pos < s.n[0] {
                    pos = s.search(0, pos, &PRE, 16);
                    if pos >= s.n[0] {
                        break;
                    }
                    let start = pos + 16;
                    pos += 1;
                    if start + 9 * 8 > s.n[0] {
                        continue;
                    }
                    let mut h = [0u8; 9];
                    s.extract(0, start, &mut h, 72);
                    let l = h[7] as usize;
                    if l < (if crc { 11 } else { 10 })
                        || l > (if crc { 170 } else { 64 })
                        || start + l * 8 > s.n[0]
                    {
                        continue;
                    }
                    let mut m = vec![0u8; l];
                    s.extract(0, start, &mut m, l * 8);
                    if crc {
                        if crc16(&m[..l - 2], 0x1021, 0x1D0F)
                            != ((m[l - 2] as u16) << 8 | m[l - 1] as u16)
                        {
                            continue;
                        }
                    } else if 0xFF ^ xor_bytes(&m[..l - 1]) != m[l - 1] {
                        continue;
                    }
                    let model = match rate {
                        1 => "Z-Wave-R1",
                        2 => "Z-Wave-R2",
                        _ => "Z-Wave-R3",
                    };
                    out.push(zw_reading(model, &m, crc));
                    break;
                }
                if out.len() > n0 {
                    return;
                }
            }
        }
    }
}

pub fn zwave_r1(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    zwave(b, out, 1)
}
pub fn zwave_r2(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    zwave(b, out, 2)
}
pub fn zwave_r3(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    zwave(b, out, 3)
}
