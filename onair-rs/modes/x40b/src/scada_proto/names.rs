// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CRCs, the field readers and the names of functions, tables and points.

/// CRC-16/MODBUS: reflected 0x8005, init 0xFFFF; sent low byte first.
pub fn crc_modbus(p: &[u8]) -> u16 {
    crc_ref(p, 0xFFFF, 0xA001)
}
/// CRC-16/DNP: reflected 0x3D65, init 0, complemented; sent low byte first.
pub fn crc_dnp(p: &[u8]) -> u16 {
    !crc_ref(p, 0, 0xA6BC)
}
/// CRC-16/X.25 (the HDLC FCS): reflected 0x1021, init 0xFFFF, complemented; low byte first.
pub fn crc_hdlc(p: &[u8]) -> u16 {
    !crc_ref(p, 0xFFFF, 0x8408)
}
pub(super) fn crc_ref(p: &[u8], init: u16, poly: u16) -> u16 {
    let mut c = init;
    for &v in p {
        c ^= v as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 { (c >> 1) ^ poly } else { c >> 1 };
        }
    }
    c
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, PartialOrd, Ord)]
pub enum Proto {
    Modbus = 0,
    Dnp3 = 1,
    Unknown = 2,
}

/// One frame found in a burst of bytes.
#[derive(Clone, Copy, Debug)]
pub struct Found {
    pub proto: Proto,
    pub start: usize,
    pub len: usize,
    pub crc_ok: bool,
    /// DNP3: the first data block whose CRC failed.
    pub bad_block: i32,
}

pub(super) fn le16(p: &[u8]) -> i32 {
    p[0] as i32 | (p[1] as i32) << 8
}
pub(super) fn be16(p: &[u8]) -> i32 {
    (p[0] as i32) << 8 | p[1] as i32
}
pub(super) fn le32(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

pub fn hex(p: &[u8], max: usize) -> String {
    let m = p.len().min(max);
    let mut s: String = p[..m]
        .iter()
        .map(|v| format!("{v:02X}"))
        .collect::<Vec<_>>()
        .join(" ");
    if p.len() > m {
        s += &format!(" ... ({} bytes)", p.len());
    }
    s
}

/// C's %g (six significant digits).
pub(super) fn g6(v: f64) -> String {
    if !v.is_finite() {
        return format!("{v}");
    }
    if v == 0.0 {
        return "0".into();
    }
    let e = v.abs().log10().floor() as i32;
    let trim = |s: String| -> String {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_owned()
        } else {
            s
        }
    };
    if !(-4..6).contains(&e) {
        let s = format!("{v:.5e}");
        let (m, x) = s.split_once('e').unwrap_or((&s, "0"));
        let x: i32 = x.parse().unwrap_or(0);
        format!(
            "{}e{}{:02}",
            trim(m.to_owned()),
            if x < 0 { '-' } else { '+' },
            x.abs()
        )
    } else {
        trim(format!("{v:.*}", (5 - e).max(0) as usize))
    }
}

/// Days since 1970-01-01 to a civil date (H. Hinnant's algorithm).
pub(super) fn civil(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (y + (m <= 2) as i64, m, d)
}

pub(super) fn utc_ms(ms: i64) -> String {
    if ms < 0 {
        return "?".into();
    }
    let (s, days) = (ms / 1000, ms / 86_400_000);
    let sod = s % 86400;
    let (y, m, d) = civil(days);
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02}.{:03} UTC",
        sod / 3600,
        sod / 60 % 60,
        sod % 60,
        ms % 1000
    )
}

pub fn modbus_known_function(fc: i32) -> bool {
    matches!(fc, 1..=8 | 11 | 12 | 15 | 16 | 17 | 20..=24 | 43)
}

pub fn modbus_function_name(fc: i32) -> &'static str {
    match fc {
        1 => "read coils",
        2 => "read discrete inputs",
        3 => "read holding registers",
        4 => "read input registers",
        5 => "write single coil",
        6 => "write single register",
        7 => "read exception status",
        8 => "diagnostics",
        11 => "get comm event counter",
        12 => "get comm event log",
        15 => "write multiple coils",
        16 => "write multiple registers",
        17 => "report server ID",
        20 => "read file record",
        21 => "write file record",
        22 => "mask write register",
        23 => "read/write multiple registers",
        24 => "read FIFO queue",
        43 => "encapsulated interface (MEI)",
        _ => "function not known",
    }
}

pub fn modbus_exception_name(c: i32) -> &'static str {
    match c {
        1 => "illegal function",
        2 => "illegal data address",
        3 => "illegal data value",
        4 => "server device failure",
        5 => "acknowledge",
        6 => "server device busy",
        7 => "negative acknowledge",
        8 => "memory parity error",
        10 => "gateway path unavailable",
        11 => "gateway target failed to respond",
        _ => "exception code not known",
    }
}

pub fn dnp_function_name(fc: i32) -> &'static str {
    const K: [&str; 34] = [
        "confirm",
        "read",
        "write",
        "select",
        "operate",
        "direct operate",
        "direct operate, no ack",
        "immediate freeze",
        "immediate freeze, no ack",
        "freeze and clear",
        "freeze and clear, no ack",
        "freeze at time",
        "freeze at time, no ack",
        "cold restart",
        "warm restart",
        "initialize data",
        "initialize application",
        "start application",
        "stop application",
        "save configuration",
        "enable unsolicited",
        "disable unsolicited",
        "assign class",
        "delay measurement",
        "record current time",
        "open file",
        "close file",
        "delete file",
        "get file info",
        "authenticate file",
        "abort file",
        "activate config",
        "authentication request",
        "authentication request, no ack",
    ];
    match fc {
        0..=33 => K[fc as usize],
        129 => "response",
        130 => "unsolicited response",
        131 => "authentication response",
        _ => "function not known",
    }
}

pub fn dnp_link_function_name(primary: bool, fc: i32) -> &'static str {
    if primary {
        match fc {
            0 => "reset link states",
            2 => "test link states",
            3 => "confirmed user data",
            4 => "unconfirmed user data",
            9 => "request link status",
            _ => "link function not known",
        }
    } else {
        match fc {
            0 => "ack",
            1 => "nack",
            11 => "link status",
            15 => "not supported",
            _ => "link function not known",
        }
    }
}

pub fn dnp_iin_text(i1: u8, i2: u8) -> String {
    const A: [&str; 8] = [
        "all stations",
        "class 1 events",
        "class 2 events",
        "class 3 events",
        "need time",
        "local control",
        "device trouble",
        "device restart",
    ];
    const B: [&str; 8] = [
        "function not supported",
        "object unknown",
        "parameter error",
        "event buffer overflow",
        "already executing",
        "config corrupt",
        "reserved 2.6",
        "reserved 2.7",
    ];
    let mut v: Vec<&str> = (0..8)
        .filter(|k| i1 & (1 << k) != 0)
        .map(|k| A[k])
        .collect();
    v.extend((0..8).filter(|k| i2 & (1 << k) != 0).map(|k| B[k]));
    if v.is_empty() {
        "none".into()
    } else {
        v.join(", ")
    }
}

/// 0 coil, 1 discrete input, 3 input register, 4 holding register; 10 BI, 11 BO, 12 counter, 13 frozen counter, 14 AI,
/// 15 AO, 16 double-bit input.
pub fn table_name(t: i32) -> &'static str {
    match t {
        0 => "coil",
        1 => "discrete input",
        3 => "input register",
        4 => "holding register",
        10 => "BI",
        11 => "BO",
        12 => "counter",
        13 => "frozen counter",
        14 => "AI",
        15 => "AO",
        16 => "double-bit input",
        _ => "?",
    }
}

/// "40108 (holding register 107)" or "AI 3".
pub fn point_label(proto: Proto, table: i32, index: i32) -> String {
    if proto == Proto::Modbus {
        let r = match table {
            0 => 1,
            1 => 10001,
            3 => 30001,
            _ => 40001,
        };
        return format!("{:05} ({} {index})", r + index, table_name(table));
    }
    format!("{} {index}", table_name(table))
}
