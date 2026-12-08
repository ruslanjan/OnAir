// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Z-Wave (ITU-T G.9959) MAC frames: the regional channel plans, parse and build of the MPDU, its check (XOR for R1 / R2,
//! CRC-16 for R3), routing headers and a one-line description of the command. Receive only: S0 and S2 payloads are named as
//! encrypted and never decoded. Port of core/src/zwave/zwave_proto.cpp.

pub const HDR_SINGLECAST: u8 = 1;
pub const HDR_MULTICAST: u8 = 2;
pub const HDR_ACK: u8 = 3;
pub const HDR_ROUTED: u8 = 8;

pub fn bit_rate(r: i32) -> f64 {
    match r {
        1 => 9600.0,
        2 => 40000.0,
        _ => 100000.0,
    }
}
/// Symbols on the air: 19200 for R1 (Manchester), else the bit rate.
pub fn chip_rate(r: i32) -> f64 {
    if r == 1 { 19200.0 } else { bit_rate(r) }
}
pub fn sof_byte(r: i32) -> u8 {
    if r == 3 { 0x5B } else { 0xF0 }
}
pub fn max_length(r: i32) -> usize {
    if r == 3 { 170 } else { 64 }
}
pub fn check_octets(r: i32) -> usize {
    if r == 3 { 2 } else { 1 }
}

pub struct Region {
    pub id: &'static str,
    pub name: &'static str,
    pub centre_mhz: f64,
    /// (MHz, rate)
    pub chans: [(f64, i32); 3],
}

/// The public regional frequency list: R1 and R2 are 20 kHz apart where both exist.
pub const REGIONS: [Region; 10] = [
    Region {
        id: "EU",
        name: "Europe",
        centre_mhz: 869.13,
        chans: [(868.42, 1), (868.40, 2), (869.85, 3)],
    },
    Region {
        id: "US",
        name: "USA / Canada / Mexico",
        centre_mhz: 908.00,
        chans: [(908.42, 1), (908.40, 2), (916.00, 3)],
    },
    Region {
        id: "ANZ",
        name: "Australia / New Zealand",
        centre_mhz: 921.00,
        chans: [(921.42, 1), (921.40, 2), (919.80, 3)],
    },
    Region {
        id: "HK",
        name: "Hong Kong",
        centre_mhz: 919.80,
        chans: [(919.80, 1), (919.80, 2), (919.80, 3)],
    },
    Region {
        id: "IN",
        name: "India",
        centre_mhz: 865.20,
        chans: [(865.20, 1), (865.20, 2), (865.20, 3)],
    },
    Region {
        id: "RU",
        name: "Russia",
        centre_mhz: 869.00,
        chans: [(869.00, 1), (869.00, 2), (869.00, 3)],
    },
    Region {
        id: "CN",
        name: "China",
        centre_mhz: 868.40,
        chans: [(868.40, 1), (868.40, 2), (868.40, 3)],
    },
    Region {
        id: "IL",
        name: "Israel",
        centre_mhz: 916.00,
        chans: [(916.00, 1), (916.00, 2), (916.00, 3)],
    },
    Region {
        id: "JP",
        name: "Japan",
        centre_mhz: 923.00,
        chans: [(922.50, 2), (923.90, 2), (926.30, 2)],
    },
    Region {
        id: "KR",
        name: "South Korea",
        centre_mhz: 921.70,
        chans: [(920.90, 2), (921.70, 2), (923.10, 2)],
    },
];

pub fn region(id: &str) -> Option<&'static Region> {
    REGIONS.iter().find(|r| r.id == id)
}

pub fn checksum8(d: &[u8]) -> u8 {
    d.iter().fold(0xFF, |c, &x| c ^ x)
}

pub fn crc16(d: &[u8]) -> u16 {
    let mut c: u16 = 0x1D0F;
    for &x in d {
        c ^= (x as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Frame {
    pub home_id: u32,
    pub src: u8,
    pub fc1: u8,
    pub fc2: u8,
    pub len: u8,
    /// -1: multicast.
    pub dst: i32,
    pub header_type: u8,
    pub routed: bool,
    pub ack_req: bool,
    pub low_power: bool,
    pub speed_mod: bool,
    pub beam: u8,
    pub seq: u8,
    pub group: Vec<i32>,
    pub payload: Vec<u8>,
    pub check_ok: bool,
}

/// The MPDU `d` (from the home ID to the check) of rate `rate`.
pub fn parse(d: &[u8], rate: i32) -> Option<Frame> {
    let chk = check_octets(rate);
    let n = d.len();
    if n < 9 + chk || n > 255 {
        return None;
    }
    let mut f = Frame {
        home_id: u32::from_be_bytes([d[0], d[1], d[2], d[3]]),
        src: d[4],
        fc1: d[5],
        fc2: d[6],
        len: d[7],
        ..Frame::default()
    };
    if f.len as usize != n {
        return None;
    }
    f.header_type = f.fc1 & 0x0F;
    f.routed = f.fc1 & 0x80 != 0;
    f.ack_req = f.fc1 & 0x40 != 0;
    f.low_power = f.fc1 & 0x20 != 0;
    f.speed_mod = f.fc1 & 0x10 != 0;
    f.beam = (f.fc2 >> 5) & 3;
    f.seq = f.fc2 & 0x0F;
    let p;
    if f.header_type == HDR_MULTICAST {
        let ctl = d[8];
        let mask_len = (ctl & 0x1F) as usize;
        let off = (ctl >> 5) as i32;
        if !(1..=29).contains(&mask_len) || 9 + mask_len + chk > n {
            return None;
        }
        for i in 0..mask_len {
            for b in 0..8 {
                if d[9 + i] & (1 << b) != 0 {
                    f.group.push(off * 32 + (i * 8 + b) as i32 + 1);
                }
            }
        }
        f.dst = -1;
        p = 9 + mask_len;
    } else {
        f.dst = d[8] as i32;
        p = 9;
    }
    f.payload = d[p..n - chk].to_vec();
    f.check_ok = if chk == 1 {
        checksum8(&d[..n - 1]) == d[n - 1]
    } else {
        crc16(&d[..n - 2]) == ((d[n - 2] as u16) << 8 | d[n - 1] as u16)
    };
    Some(f)
}

/// The MPDU of a frame (the generator's side).
pub fn build(f: &Frame, rate: i32) -> Vec<u8> {
    let mut o = f.home_id.to_be_bytes().to_vec();
    o.push(f.src);
    let mut fc1 = f.header_type & 0x0F;
    if f.routed {
        fc1 |= 0x80;
    }
    if f.ack_req {
        fc1 |= 0x40;
    }
    if f.low_power {
        fc1 |= 0x20;
    }
    if f.speed_mod {
        fc1 |= 0x10;
    }
    o.push(fc1);
    o.push(((f.beam & 3) << 5) | (f.seq & 0x0F));
    o.push(0);
    if f.header_type == HDR_MULTICAST {
        let max_node = f.group.iter().copied().max().unwrap_or(1).max(1);
        let off = if (max_node - 1) / 32 > 7 { 7 } else { 0 };
        let mask_len = ((max_node - 1 - off * 32) / 8 + 1) as usize;
        let mut m = vec![0u8; mask_len];
        for &n in &f.group {
            let k = n - 1 - off * 32;
            if k >= 0 && ((k / 8) as usize) < mask_len {
                m[(k / 8) as usize] |= 1 << (k % 8);
            }
        }
        o.push(((off << 5) as u8) | mask_len as u8);
        o.extend_from_slice(&m);
    } else {
        o.push(f.dst as u8);
    }
    o.extend_from_slice(&f.payload);
    let chk = check_octets(rate);
    o[7] = (o.len() + chk) as u8;
    if chk == 1 {
        let c = checksum8(&o);
        o.push(c);
    } else {
        let c = crc16(&o);
        o.push((c >> 8) as u8);
        o.push(c as u8);
    }
    o
}

pub fn header_name(t: u8) -> &'static str {
    match t {
        HDR_SINGLECAST => "singlecast",
        HDR_MULTICAST => "multicast",
        HDR_ACK => "ack",
        HDR_ROUTED => "routed",
        _ => "other",
    }
}

pub fn cc_name(cc: u8) -> &'static str {
    match cc {
        0x00 => "NOP",
        0x01 => "PROTOCOL",
        0x20 => "BASIC",
        0x21 => "CONTROLLER_REPLICATION",
        0x22 => "APPLICATION_STATUS",
        0x23 => "ZIP",
        0x24 => "SECURITY_PANEL_MODE",
        0x25 => "SWITCH_BINARY",
        0x26 => "SWITCH_MULTILEVEL",
        0x27 => "SWITCH_ALL",
        0x28 => "SWITCH_TOGGLE_BINARY",
        0x29 => "SWITCH_TOGGLE_MULTILEVEL",
        0x2B => "SCENE_ACTIVATION",
        0x2C => "SCENE_ACTUATOR_CONF",
        0x2D => "SCENE_CONTROLLER_CONF",
        0x2E => "SECURITY_PANEL_ZONE",
        0x2F => "SECURITY_PANEL_ZONE_SENSOR",
        0x30 => "SENSOR_BINARY",
        0x31 => "SENSOR_MULTILEVEL",
        0x32 => "METER",
        0x33 => "SWITCH_COLOR",
        0x34 => "NETWORK_MANAGEMENT_INCLUSION",
        0x35 => "METER_PULSE",
        0x36 => "BASIC_TARIFF_INFO",
        0x37 => "HRV_STATUS",
        0x38 => "THERMOSTAT_HEATING",
        0x39 => "HRV_CONTROL",
        0x3A => "DCP_CONFIG",
        0x3B => "DCP_MONITOR",
        0x3C => "METER_TBL_CONFIG",
        0x3D => "METER_TBL_MONITOR",
        0x3E => "METER_TBL_PUSH",
        0x3F => "PREPAYMENT",
        0x40 => "THERMOSTAT_MODE",
        0x41 => "PREPAYMENT_ENCAPSULATION",
        0x42 => "THERMOSTAT_OPERATING_STATE",
        0x43 => "THERMOSTAT_SETPOINT",
        0x44 => "THERMOSTAT_FAN_MODE",
        0x45 => "THERMOSTAT_FAN_STATE",
        0x46 => "CLIMATE_CONTROL_SCHEDULE",
        0x47 => "THERMOSTAT_SETBACK",
        0x4C => "DOOR_LOCK_LOGGING",
        0x4D => "NETWORK_MANAGEMENT_BASIC",
        0x4E => "SCHEDULE_ENTRY_LOCK",
        0x4F => "ZIP_6LOWPAN",
        0x50 => "BASIC_WINDOW_COVERING",
        0x51 => "MTP_WINDOW_COVERING",
        0x52 => "NETWORK_MANAGEMENT_PROXY",
        0x53 => "SCHEDULE",
        0x54 => "NETWORK_MANAGEMENT_PRIMARY",
        0x55 => "TRANSPORT_SERVICE",
        0x56 => "CRC_16_ENCAP",
        0x57 => "APPLICATION_CAPABILITY",
        0x58 => "ZIP_ND",
        0x59 => "ASSOCIATION_GRP_INFO",
        0x5A => "DEVICE_RESET_LOCALLY",
        0x5B => "CENTRAL_SCENE",
        0x5C => "IP_ASSOCIATION",
        0x5D => "ANTITHEFT",
        0x5E => "ZWAVEPLUS_INFO",
        0x5F => "ZIP_GATEWAY",
        0x60 => "MULTI_CHANNEL",
        0x61 => "ZIP_PORTAL",
        0x62 => "DOOR_LOCK",
        0x63 => "USER_CODE",
        0x64 => "HUMIDITY_CONTROL_SETPOINT",
        0x65 => "DMX",
        0x66 => "BARRIER_OPERATOR",
        0x67 => "NETWORK_MANAGEMENT_INSTALLATION_MAINTENANCE",
        0x68 => "ZIP_NAMING",
        0x69 => "MAILBOX",
        0x6A => "WINDOW_COVERING",
        0x6B => "IRRIGATION",
        0x6C => "SUPERVISION",
        0x6D => "HUMIDITY_CONTROL_MODE",
        0x6E => "HUMIDITY_CONTROL_OPERATING_STATE",
        0x6F => "ENTRY_CONTROL",
        0x70 => "CONFIGURATION",
        0x71 => "NOTIFICATION",
        0x72 => "MANUFACTURER_SPECIFIC",
        0x73 => "POWERLEVEL",
        0x74 => "INCLUSION_CONTROLLER",
        0x75 => "PROTECTION",
        0x76 => "LOCK",
        0x77 => "NODE_NAMING",
        0x78 => "NODE_PROVISIONING",
        0x79 => "SOUND_SWITCH",
        0x7A => "FIRMWARE_UPDATE_MD",
        0x7B => "GROUPING_NAME",
        0x7C => "REMOTE_ASSOCIATION_ACTIVATE",
        0x7D => "REMOTE_ASSOCIATION",
        0x80 => "BATTERY",
        0x81 => "CLOCK",
        0x82 => "HAIL",
        0x84 => "WAKE_UP",
        0x85 => "ASSOCIATION",
        0x86 => "VERSION",
        0x87 => "INDICATOR",
        0x88 => "PROPRIETARY",
        0x89 => "LANGUAGE",
        0x8A => "TIME",
        0x8B => "TIME_PARAMETERS",
        0x8C => "GEOGRAPHIC_LOCATION",
        0x8E => "MULTI_CHANNEL_ASSOCIATION",
        0x8F => "MULTI_CMD",
        0x90 => "ENERGY_PRODUCTION",
        0x91 => "MANUFACTURER_PROPRIETARY",
        0x92 => "SCREEN_MD",
        0x93 => "SCREEN_ATTRIBUTES",
        0x94 => "SIMPLE_AV_CONTROL",
        0x98 => "SECURITY",
        0x9A => "IP_CONFIGURATION",
        0x9B => "ASSOCIATION_COMMAND_CONFIGURATION",
        0x9C => "SENSOR_ALARM",
        0x9D => "SILENCE_ALARM",
        0x9E => "SENSOR_CONFIGURATION",
        0x9F => "SECURITY_2",
        0xEF => "MARK",
        0xF0 => "NON_INTEROPERABLE",
        _ => "",
    }
}

pub fn cmd_name(cc: u8, cmd: u8) -> &'static str {
    let p = |l: &[(u8, &'static str)]| l.iter().find(|e| e.0 == cmd).map_or("", |e| e.1);
    match cc {
        0x01 => p(&[
            (0x01, "Node Info"),
            (0x02, "Request Node Info"),
            (0x03, "Assign IDs"),
            (0x04, "Find Nodes In Range"),
            (0x05, "Get Nodes In Range"),
            (0x06, "Range Info"),
            (0x07, "Command Complete"),
            (0x0C, "Assign Return Route"),
            (0x0D, "New Node Registered"),
            (0x11, "SUC Node ID"),
            (0x12, "Set SUC"),
            (0x15, "Static Route Request"),
            (0x16, "Lost"),
            (0x18, "NOP Power"),
        ]),
        0x20 | 0x25 => p(&[(1, "Set"), (2, "Get"), (3, "Report")]),
        0x26 => p(&[
            (1, "Set"),
            (2, "Get"),
            (3, "Report"),
            (4, "Start Level Change"),
            (5, "Stop Level Change"),
        ]),
        0x30 => p(&[(2, "Get"), (3, "Report")]),
        0x31 | 0x71 | 0x72 => p(&[(4, "Get"), (5, "Report")]),
        0x32 | 0x5E | 0x6C => p(&[(1, "Get"), (2, "Report")]),
        0x62 => p(&[
            (1, "Operation Set"),
            (2, "Operation Get"),
            (3, "Operation Report"),
        ]),
        0x70 => p(&[(4, "Set"), (5, "Get"), (6, "Report")]),
        0x80 => p(&[(2, "Get"), (3, "Report")]),
        0x84 => p(&[
            (4, "Interval Set"),
            (5, "Interval Get"),
            (6, "Interval Report"),
            (7, "Notification"),
            (8, "No More Information"),
        ]),
        0x85 => p(&[(1, "Set"), (2, "Get"), (3, "Report"), (4, "Remove")]),
        0x86 => p(&[(0x11, "Get"), (0x12, "Report")]),
        _ => "",
    }
}

/// 1: Security S0 encapsulation, 2: Security S2 encapsulation, 0: clear.
pub fn encryption(p: &[u8]) -> i32 {
    if p.len() < 2 {
        0
    } else if p[0] == 0x98 && (p[1] == 0x81 || p[1] == 0xC1) {
        1
    } else if p[0] == 0x9F && p[1] == 0x03 {
        2
    } else {
        0
    }
}

fn sensor_type(t: u8) -> &'static str {
    match t {
        1 => "temperature",
        2 => "general",
        3 => "luminance",
        4 => "power",
        5 => "humidity",
        6 => "velocity",
        7 => "direction",
        8 => "atmospheric pressure",
        9 => "barometric pressure",
        10 => "solar radiation",
        _ => "sensor",
    }
}

#[derive(Clone, Debug, Default)]
pub struct Route {
    pub kind: u8,
    pub count: usize,
    pub hop: usize,
    pub size: usize,
    pub repeaters: Vec<u8>,
}

pub fn parse_route(p: &[u8]) -> Option<Route> {
    if p.len() < 2 {
        return None;
    }
    let kind = p[0] & 0x0F;
    let count = (p[1] >> 4) as usize;
    let hop = (p[1] & 0x0F) as usize;
    if kind > 2 || count > 4 || hop > count || p.len() < 2 + count {
        return None;
    }
    Some(Route {
        kind,
        count,
        hop,
        size: 2 + count,
        repeaters: p[2..2 + count].to_vec(),
    })
}

pub fn node_text(id: i32) -> String {
    if id == 255 {
        "all".into()
    } else {
        id.to_string()
    }
}

/// One line for the frame log.
pub fn describe(f: &Frame) -> String {
    if f.header_type == HDR_ACK && !f.routed {
        return "ack".into();
    }
    let p = &f.payload;
    if p.is_empty() {
        return if f.routed {
            "routed".into()
        } else {
            String::new()
        };
    }
    if f.routed {
        let Some(r) = parse_route(p) else {
            return "routed (route header damaged)".into();
        };
        let via = r
            .repeaters
            .iter()
            .map(|x| x.to_string())
            .collect::<Vec<_>>()
            .join(" > ");
        const KIND: [&str; 3] = ["routed", "routed ack", "routed error"];
        let head = format!(
            "{} {} > {}{}{} (hop {} of {})",
            KIND[r.kind as usize],
            f.src,
            via,
            if via.is_empty() { "" } else { " > " },
            if f.dst == 255 {
                "all".to_owned()
            } else {
                f.dst.to_string()
            },
            r.hop,
            r.count + 1
        );
        if r.kind != 0 || p.len() <= r.size {
            return head;
        }
        let inner = Frame {
            routed: false,
            header_type: HDR_SINGLECAST,
            payload: p[r.size..].to_vec(),
            ..f.clone()
        };
        let s = describe(&inner);
        return if s.is_empty() {
            head
        } else {
            format!("{head}: {s}")
        };
    }
    let enc = encryption(p);
    if enc != 0 {
        return format!(
            "Security {} encrypted ({} octets, not decoded)",
            if enc == 1 { "S0" } else { "S2" },
            p.len()
        );
    }
    let cc = p[0];
    if cc == 0 {
        return "NOP".into();
    }
    let mut s = cc_name(cc).to_owned();
    if s.is_empty() {
        s = format!("command class 0x{cc:02X}");
    }
    if p.len() < 2 {
        return s;
    }
    let c = cmd_name(cc, p[1]);
    if c.is_empty() {
        s += &format!(" cmd 0x{:02X}", p[1]);
    } else {
        s += &format!(" {c}");
    }
    if cc == 0x9F || cc == 0x98 {
        const S2: [&str; 17] = [
            "",
            "Nonce Get",
            "Nonce Report",
            "Message Encapsulation",
            "KEX Get",
            "KEX Report",
            "KEX Set",
            "KEX Fail",
            "Public Key Report",
            "Network Key Get",
            "Network Key Report",
            "Network Key Verify",
            "Transfer End",
            "Commands Supported Get",
            "Commands Supported Report",
            "Capabilities Get",
            "Capabilities Report",
        ];
        if cc == 0x9F && (p[1] as usize) < S2.len() {
            return format!("SECURITY_2 {}", S2[p[1] as usize]);
        }
        return match p[1] {
            0x40 => "SECURITY Nonce Get".into(),
            0x80 => "SECURITY Nonce Report".into(),
            0x02 => "SECURITY Commands Supported Get".into(),
            0x03 => "SECURITY Commands Supported Report".into(),
            0x04 => "SECURITY Scheme Get".into(),
            0x05 => "SECURITY Scheme Report".into(),
            0x06 => "SECURITY Network Key Set".into(),
            0x07 => "SECURITY Network Key Verify".into(),
            0x08 => "SECURITY Scheme Inherit".into(),
            _ => s,
        };
    }
    if p.len() >= 3 && matches!(cc, 0x20 | 0x25 | 0x26) && (p[1] == 1 || p[1] == 3) {
        match p[2] {
            0 => s += " off",
            0xFF => s += " on",
            v if v <= 99 => s += &format!(" {v}%"),
            _ => {}
        }
        return s;
    }
    if p.len() >= 3 && cc == 0x80 && p[1] == 3 {
        if p[2] == 0xFF {
            s += " low battery";
        } else {
            s += &format!(" {}%", p[2]);
        }
        return s;
    }
    if p.len() >= 3 && cc == 0x30 && p[1] == 3 {
        s += if p[2] != 0 { " triggered" } else { " idle" };
        return s;
    }
    if p.len() >= 5 && cc == 0x31 && p[1] == 5 {
        let size = (p[3] & 7) as usize;
        let prec = (p[3] >> 5) as usize;
        let scale = (p[3] >> 3) & 3;
        if matches!(size, 1 | 2 | 4) && p.len() >= 4 + size {
            let mut v = p[4] as i8 as i32;
            for i in 1..size {
                v = (v << 8) | p[4 + i] as i32;
            }
            let x = v as f64 / 10f64.powi(prec as i32);
            let unit = if p[2] == 1 {
                if scale != 0 { " F" } else { " C" }
            } else {
                ""
            };
            s += &format!(" {} {x:.prec$}{unit}", sensor_type(p[2]));
        }
    }
    s
}

pub fn hex(d: &[u8]) -> String {
    d.iter().map(|b| format!("{b:02X}")).collect()
}
