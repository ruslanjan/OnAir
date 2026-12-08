// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Device decoders for energy meters, the wireless M-Bus link header and Z-Wave (passive).
//!
//! Efergy, CurrentCost and the M-Bus header are written from rtl_433 (GPL-2.0-or-later) src/devices/: efergy_e2_classic.c,
//! current_cost.c, m_bus.c. Z-Wave is not an rtl_433 decoder: it follows ITU-T G.9959.
//! Port of core/src/ism/ism_dec_energy.cpp.

use super::bits::*;
use super::proto::{Ctx, Out, Reading};

/// efergy_e2_classic.c: Efergy e2 classic (64 / 65 bits PWM, add checksum).
pub fn efergy(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    if b.rows() != 1 {
        return;
    }
    let nb = b.n[0];
    if !(64..=65).contains(&nb) {
        return;
    }
    let mut by = [0u8; 8];
    for (i, v) in by.iter_mut().enumerate() {
        *v = b.byte_at(0, i);
    }
    if by[0] & 0xf0 != 0xf0 && by[0] & 0xf0 != 0x00 {
        return;
    }
    if by[0] & 0xf0 != 0 {
        for v in by.iter_mut() {
            *v = !*v;
        }
    }
    if by.iter().filter(|&&v| v == 0).count() > 5 {
        return;
    }
    let sum = add_bytes(&by[..7]);
    if sum == 0 || sum & 0xff != by[7] as u32 {
        return;
    }
    let fact = (-(by[6] as i8 as i32) + 15) as u8;
    if !(7..=23).contains(&fact) {
        return;
    }
    let mut rd = Reading::new(
        "Efergy-e2CT",
        "Energy",
        (((by[2] as u32) << 8) | by[1] as u32).to_string(),
        "CHECKSUM",
    );
    rd.battery = i32::from(by[3] & 0x40 != 0);
    rd.add(
        "Current",
        (((by[4] as u32) << 8) | by[5] as u32) as f64 / (1u32 << fact) as f64,
        "A",
        2,
    );
    rd.add(
        "Interval",
        ((((by[3] & 0x30) >> 4) + 1) as f64) * 6.0,
        "s",
        0,
    );
    if by[3] & 0x80 != 0 {
        rd.add("Learning", 1.0, "", 0);
    }
    out.push(rd);
}

/// current_cost.c: CurrentCost TX and EnviR (FSK NRZ, Manchester; no checksum: the Manchester code must hold for 64 bits).
pub fn current_cost(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const CLASSIC: [u8; 6] = [0xcc, 0xcc, 0xcc, 0xce, 0x91, 0x5d];
    const ENVIR: [u8; 6] = [0x55, 0x55, 0x55, 0x55, 0xa4, 0x57];
    if b.rows() < 1 {
        return;
    }
    b.invert();
    let mut is_envir = false;
    let mut sp = b.search(0, 0, &ENVIR, 48);
    if sp + 47 + 112 <= b.n[0] {
        is_envir = true;
        sp += 47;
    } else {
        sp = b.search(0, 0, &CLASSIC, 45);
        if sp + 45 + 112 > b.n[0] {
            return;
        }
        sp += 45;
    }
    let mut pk = Bits::new();
    manchester(b, 0, sp, &mut pk, 0);
    if pk.n[0] < 64 {
        return;
    }
    let m = pk.row(0);
    let dev = ((((m[0] & 0x0f) as u32) << 8) | m[1] as u32).to_string();
    let pw = |h: u8, l: u8| {
        if h & 0x80 != 0 {
            ((((h & 0x7F) as u32) << 8) | l as u32) as f64
        } else {
            0.0
        }
    };
    if m[0] & 0xf0 == 0 {
        let mut rd = Reading::new(
            if is_envir {
                "CurrentCost-EnviR"
            } else {
                "CurrentCost-TX"
            },
            "Energy",
            dev,
            "MANCHESTER",
        );
        rd.add("Power 0", pw(m[2], m[3]), "W", 0);
        rd.add("Power 1", pw(m[4], m[5]), "W", 0);
        rd.add("Power 2", pw(m[6], m[7]), "W", 0);
        out.push(rd);
    } else if m[0] & 0xf0 == 64 {
        let mut rd = Reading::new(
            if is_envir {
                "CurrentCost-EnviRCounter"
            } else {
                "CurrentCost-Counter"
            },
            "Energy",
            dev,
            "MANCHESTER",
        );
        rd.add("Sensor type", m[3] as f64, "", 0);
        rd.add(
            "Counter",
            (((m[4] as u32) << 24) | ((m[5] as u32) << 16) | ((m[6] as u32) << 8) | m[7] as u32)
                as f64,
            "",
            0,
        );
        out.push(rd);
    }
}

/// The 3-of-6 code of wireless M-Bus mode T (EN 13757-4); 0xF0 for a code that is not one.
pub fn dec3of6(v: u8) -> u8 {
    match v {
        22 => 0x0,
        13 => 0x1,
        14 => 0x2,
        11 => 0x3,
        28 => 0x4,
        25 => 0x5,
        26 => 0x6,
        19 => 0x7,
        44 => 0x8,
        37 => 0x9,
        38 => 0xA,
        35 => 0xB,
        52 => 0xC,
        49 => 0xD,
        50 => 0xE,
        41 => 0xF,
        _ => 0xF0,
    }
}

/// The M-Bus block CRC (poly 0x3D65, inverted) of `b[..off]` against the two bytes at `off`.
pub fn mbus_crc(b: &[u8], off: usize) -> bool {
    if b.len() < off + 2 {
        return false;
    }
    !crc16(&b[..off], 0x3D65, 0) == ((b[off] as u16) << 8 | b[off + 1] as u16)
}

pub fn mbus_type(t: u8) -> &'static str {
    match t {
        0x00 => "Other",
        0x01 => "Oil",
        0x02 => "Electricity",
        0x03 => "Gas",
        0x04 => "Heat",
        0x05 => "Steam",
        0x06 => "Warm Water",
        0x07 => "Water",
        0x08 => "Heat Cost Allocator",
        0x09 => "Compressed Air",
        0x0A | 0x0B => "Cooling load meter",
        0x0C => "Heat",
        0x0D => "Heat/Cooling load meter",
        0x0E => "Bus/System component",
        0x0F => "Unknown",
        0x15 => "Hot Water",
        0x16 => "Cold Water",
        0x17 => "Hot/Cold Water meter",
        0x18 => "Pressure",
        0x19 => "A/D Converter",
        0x1A => "Smoke detector",
        0x1B => "Room sensor",
        0x1C => "Gas detector",
        0x20 => "Breaker (electricity)",
        0x21 => "Valve (gas or water)",
        0x25 => "Customer unit (display device)",
        0x28 => "Waste water meter",
        0x29 => "Garbage",
        0x2A => "Carbon dioxide",
        0x31 => "Communication controller",
        0x32 => "Unidirectional repeater",
        0x33 => "Bidirectional repeater",
        0x36 => "Radio converter (system side)",
        0x37 => "Radio converter (meter side)",
        _ => "",
    }
}

/// The three-letter manufacturer code of an M-Bus M field.
pub fn mbus_manufacturer(mf: u16) -> String {
    [((mf >> 10) & 0x1F), ((mf >> 5) & 0x1F), (mf & 0x1F)]
        .iter()
        .map(|&c| (c as u8 + 0x40) as char)
        .collect()
}

/// m_bus.c: wireless M-Bus (EN 13757-4) mode T (3-of-6) and C (NRZ), the link-layer header only: manufacturer, address,
/// version, type. The header block's CRC is checked; the application data is neither decoded nor decrypted.
pub fn mbus(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE_T: [u8; 2] = [0x54, 0x3D];
    if b.rows() < 1 {
        return;
    }
    let nb = b.n[0];
    if !(32 + 13 * 8..=64 + 256 * 12).contains(&nb) {
        return;
    }
    let mut off = b.search(0, 0, &PRE_T, 16);
    if off + 13 * 8 >= nb {
        return;
    }
    off += 16;
    let mut nx = [0u8; 1];
    b.extract(0, off, &mut nx, 8);
    off += 8;
    let mut d: Vec<u8>;
    let mode;
    let mut format_b = false;
    if nx[0] == 0x54 {
        mode = "C";
        b.extract(0, off, &mut nx, 8);
        off += 8;
        if nx[0] != 0xCD && nx[0] != 0x3D {
            return;
        }
        format_b = nx[0] == 0x3D;
        if off >= nb {
            return;
        }
        d = vec![0; (nb - off) / 8];
        if d.is_empty() {
            return;
        }
        let n = d.len() * 8;
        b.extract(0, off, &mut d, n);
    } else {
        mode = "T";
        off -= 8;
        let n = (nb - off) / 12;
        d = Vec::with_capacity(n);
        for i in 0..n {
            let (mut h, mut l) = ([0u8], [0u8]);
            b.extract(0, off + i * 12, &mut h, 6);
            b.extract(0, off + i * 12 + 6, &mut l, 6);
            let (h, l) = (dec3of6(h[0] >> 2), dec3of6(l[0] >> 2));
            if h > 0xf || l > 0xf {
                break; // the frame ends at the first code that is not 3-of-6
            }
            d.push((h << 4) | l);
        }
    }
    if d.len() < 12 {
        return;
    }
    if !format_b {
        if !mbus_crc(&d, 10) {
            return;
        }
    } else {
        let l = d[0] as usize;
        if l < 12 || l + 1 > d.len() || !mbus_crc(&d, (l - 1).min(126)) {
            return;
        }
    }
    if d[2] == 0xFF && d[3] == 0x03 {
        return; // KNX RF has its own S-mode physical layer: dec_iot::knx_rf
    }
    let mf = ((d[3] as u16) << 8) | d[2] as u16;
    let id = bcd(d[7]) * 1_000_000 + bcd(d[6]) * 10_000 + bcd(d[5]) * 100 + bcd(d[4]);
    let mut rd = Reading::new("Wireless-MBus", "Meter", format!("{id:08}"), "CRC");
    rd.add_text(
        "Mode",
        format!("{mode}{}", if format_b { " (format B)" } else { "" }),
    );
    rd.add_text("Manufacturer", mbus_manufacturer(mf));
    let ty = mbus_type(d[9]);
    rd.add_text(
        "Type",
        if ty.is_empty() {
            hex_upper(d[9] as u64, 2)
        } else {
            ty.to_owned()
        },
    );
    rd.add("Version", d[8] as f64, "", 0);
    rd.add_text("C field", hex_upper(d[1] as u64, 2));
    rd.add("Length", d[0] as f64, "bytes", 0);
    out.push(rd);
}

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

fn zw_value(p: &[u8], size: usize) -> Option<f64> {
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

fn zwave(b: &mut Bits, out: &mut Out, rate: i32) {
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
