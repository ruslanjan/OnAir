// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SCADA radio telemetry, the protocol side (port of `core/src/x40/scada_proto.cpp`). Receive only: Modbus RTU and DNP3
//! frames are read out of byte bursts, requests are paired with responses, the masters and outstations seen are kept with
//! the points they reported. Frames it does not know (proprietary framings, DNP3 Secure Authentication) are kept as raw
//! bytes and named as such; nothing is guessed. Written from the public descriptions of the protocols (Modbus Application
//! Protocol V1.1b3, Modbus over Serial Line V1.02; IEEE 1815 / DNP3).

use std::collections::{BTreeMap, VecDeque};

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
fn crc_ref(p: &[u8], init: u16, poly: u16) -> u16 {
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

fn le16(p: &[u8]) -> i32 {
    p[0] as i32 | (p[1] as i32) << 8
}
fn be16(p: &[u8]) -> i32 {
    (p[0] as i32) << 8 | p[1] as i32
}
fn le32(p: &[u8]) -> u32 {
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
fn g6(v: f64) -> String {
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
fn civil(z: i64) -> (i64, u32, u32) {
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

fn utc_ms(ms: i64) -> String {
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

/// The Modbus lengths a frame starting with p can have: requests and responses. Empty for an unknown function.
pub fn modbus_lengths(p: &[u8]) -> Vec<usize> {
    let n = p.len();
    let mut l = Vec::new();
    if n < 2 {
        return l;
    }
    let fc = p[1] as i32;
    if fc & 0x80 != 0 {
        return vec![5];
    }
    match fc {
        1..=4 => {
            l.push(8);
            if n >= 3 && p[2] > 0 && (fc <= 2 || p[2].is_multiple_of(2)) {
                l.push(5 + p[2] as usize);
            }
        }
        5 | 6 | 8 => l.push(8),
        7 => l.extend([4, 5]),
        11 => l.extend([4, 8]),
        12 | 17 => {
            l.push(4);
            if n >= 3 {
                l.push(5 + p[2] as usize);
            }
        }
        15 | 16 => {
            l.push(8);
            if n >= 7 {
                let (qty, bc) = (be16(&p[4..]), p[6] as i32);
                if qty > 0 && bc == if fc == 15 { (qty + 7) / 8 } else { 2 * qty } {
                    l.push(9 + bc as usize);
                }
            }
        }
        20 | 21 => {
            if n >= 3 && p[2] > 0 {
                l.push(5 + p[2] as usize);
            }
        }
        22 => l.push(10),
        23 => {
            if n >= 11 && p[10] > 0 && p[10] as i32 == 2 * be16(&p[8..]) {
                l.push(13 + p[10] as usize);
            }
            if n >= 3 && p[2] > 0 && p[2].is_multiple_of(2) {
                l.push(5 + p[2] as usize);
            }
        }
        24 => {
            l.push(6);
            if n >= 4 {
                l.push(6 + be16(&p[2..]) as usize);
            }
        }
        _ => {}
    }
    l.sort_unstable();
    l.dedup();
    l
}

/// Finds Modbus RTU and DNP3 frames in a burst, left to right. A Modbus frame needs a valid CRC, an address of 0 - 247, a
/// known function code and the exact length that function gives; a frame of another function counts only when it is the
/// whole burst. A DNP3 frame needs 0x05 0x64 and a valid header CRC; its data blocks may fail. When nothing is found and
/// the whole burst has the exact length a Modbus header announces, it comes back once with crc_ok false.
pub fn find_frames(p: &[u8]) -> Vec<Found> {
    let n = p.len();
    let mut out = Vec::new();
    let mut s = 0;
    while s + 4 <= n {
        if p[s] == 0x05
            && p[s + 1] == 0x64
            && s + 10 <= n
            && p[s + 2] >= 5
            && crc_dnp(&p[s..s + 8]) as i32 == le16(&p[s + 8..])
        {
            let ul = p[s + 2] as usize - 5;
            let total = 10 + ul + 2 * ul.div_ceil(16);
            if s + total <= n {
                let mut f = Found {
                    proto: Proto::Dnp3,
                    start: s,
                    len: total,
                    crc_ok: true,
                    bad_block: -1,
                };
                let (mut q, mut left, mut blk) = (s + 10, ul, 0);
                while left > 0 {
                    let b = left.min(16);
                    if crc_dnp(&p[q..q + b]) as i32 != le16(&p[q + b..]) {
                        f.crc_ok = false;
                        f.bad_block = blk;
                        break;
                    }
                    q += b + 2;
                    left -= b;
                    blk += 1;
                }
                out.push(f);
                s += total;
                continue;
            }
        }
        let (a, fc) = (p[s] as i32, p[s + 1] as i32);
        let mut hit = false;
        if a <= 247 {
            if fc & 0x80 != 0 {
                let ex = if s + 3 <= n { p[s + 2] as i32 } else { 0 };
                if a > 0
                    && modbus_known_function(fc & 0x7F)
                    && ((1..=8).contains(&ex) || ex == 10 || ex == 11)
                    && s + 5 <= n
                    && crc_modbus(&p[s..s + 5]) == 0
                {
                    out.push(Found {
                        proto: Proto::Modbus,
                        start: s,
                        len: 5,
                        crc_ok: true,
                        bad_block: -1,
                    });
                    s += 5;
                    hit = true;
                }
            } else if modbus_known_function(fc) && (a > 0 || matches!(fc, 5 | 6 | 15 | 16 | 8)) {
                for l in modbus_lengths(&p[s..]) {
                    if l >= 4 && s + l <= n && crc_modbus(&p[s..s + l]) == 0 {
                        out.push(Found {
                            proto: Proto::Modbus,
                            start: s,
                            len: l,
                            crc_ok: true,
                            bad_block: -1,
                        });
                        s += l;
                        hit = true;
                        break;
                    }
                }
            }
        }
        if !hit {
            s += 1;
        }
    }
    if out.is_empty() && (4..=256).contains(&n) && (1..=247).contains(&p[0]) {
        let fc = p[1] as i32;
        let whole = |ok| Found {
            proto: Proto::Modbus,
            start: 0,
            len: n,
            crc_ok: ok,
            bad_block: -1,
        };
        if crc_modbus(p) == 0 {
            // a function this reader does not know: the CRC covers the whole burst
            out.push(whole(true));
        } else if fc & 0x80 == 0 && modbus_known_function(fc) && modbus_lengths(p).contains(&n) {
            out.push(whole(false));
        }
    }
    out
}

#[derive(Clone, Debug, Default)]
pub struct Message {
    pub id: u64,
    /// Stream time of the frame's last byte.
    pub time_sec: f64,
    /// The physical layer and framing it came on, e.g. "Bell 202 AFSK 1200 Bd, 8E1".
    pub link: String,
    pub proto: Option<Proto>,
    pub from: String,
    pub to: String,
    pub func: String,
    pub summary: String,
    /// 1 OK, 0 failed, -1 not applicable (unknown framing).
    pub crc: i32,
    /// 1 request, 2 response, 3 unsolicited, 0 other.
    pub dir: i32,
    /// The id of the message it answers or that answers it (0 none).
    pub pair: u64,
    pub rtt_ms: f64,
    pub encrypted: bool,
    pub raw: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
pub struct Point {
    pub value: String,
    pub time_sec: f64,
}

#[derive(Clone, Debug)]
pub struct Device {
    pub proto: Proto,
    /// Modbus: slave address (the master is -1); DNP3: link address.
    pub addr: i32,
    pub role: String,
    pub first_sec: f64,
    pub last_sec: f64,
    pub last_poll_sec: f64,
    pub polls: u32,
    pub replies: u32,
    pub exceptions: u32,
    pub crc_bad: u32,
    pub unanswered: u32,
    pub unsolicited: u32,
    pub rtt_sum_ms: f64,
    pub rtt_n: u32,
    pub last_iin: String,
    pub peers: Vec<i32>,
    pub points: BTreeMap<(i32, i32), Point>,
}

impl Device {
    fn set_point(&mut self, table: i32, idx: i32, v: String, t: f64) {
        if self.points.len() < MAX_POINTS || self.points.contains_key(&(table, idx)) {
            self.points.insert(
                (table, idx),
                Point {
                    value: v,
                    time_sec: t,
                },
            );
        }
    }
    pub fn point(&self, table: i32, idx: i32) -> String {
        self.points
            .get(&(table, idx))
            .map(|p| p.value.clone())
            .unwrap_or_else(|| "-".into())
    }
}

/// What the receiver gives the tracker: one frame (or one burst not recognised).
#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub time_sec: f64,
    pub link: String,
    pub proto: Option<Proto>,
    pub crc_ok: bool,
    pub bad_block: i32,
    pub bytes: Vec<u8>,
    /// For an unknown burst: how it was read.
    pub note: String,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Counts {
    pub modbus: u64,
    pub dnp3: u64,
    pub unknown: u64,
    pub crc_bad: u64,
    pub paired: u64,
    pub encrypted: u64,
}

pub const MAX_MESSAGES: usize = 5000;
pub const MAX_POINTS: usize = 4096;
const MAX_DEVICES: usize = 512;
const MAX_PENDING: usize = 4096;

#[derive(Clone, Default)]
struct PendingMb {
    id: u64,
    fc: i32,
    t: f64,
    start: i32,
    qty: i32,
    bytes: Vec<u8>,
}

#[derive(Clone, Copy, Default)]
struct PendingDnp {
    id: u64,
    t: f64,
}

type Pair = (i32, i32);

#[derive(Default)]
pub struct Tracker {
    msgs: VecDeque<Message>,
    dev: BTreeMap<(Proto, i32), Device>,
    mb_pending: BTreeMap<i32, PendingMb>,
    dnp_app: BTreeMap<(Pair, i32), PendingDnp>,
    dnp_link: BTreeMap<Pair, PendingDnp>,
    dnp_transport: BTreeMap<Pair, Vec<u8>>,
    dnp_tseq: BTreeMap<Pair, i32>,
    next_id: u64,
    pub counts: Counts,
}

fn dnp_broadcast(a: i32) -> bool {
    a >= 0xFFFD
}

fn req_carries_data(fc: i32) -> bool {
    matches!(fc, 2..=6 | 11 | 12 | 24 | 31)
}

/// Value layout of the DNP3 point objects.
#[derive(Clone, Copy, Default)]
struct ObjVal {
    table: i32,
    flag: usize,
    /// 1 u32, 2 u16, 3 i32, 4 i16, 5 float, 6 double, 7 bit in the flag octet, 8 double-bit, 9 CROB.
    ty: i32,
}

fn obj_val(g: i32, v: i32) -> ObjVal {
    let mut o = ObjVal {
        table: -1,
        flag: 0,
        ty: 0,
    };
    let cnt = |o: &mut ObjVal, tab: i32| {
        o.table = tab;
        o.ty = if v % 2 == 1 { 1 } else { 2 };
        o.flag = 1;
    };
    match g {
        1 if v == 2 => (o.table, o.ty) = (10, 7),
        2 => (o.table, o.ty) = (10, 7),
        3 if v == 2 => (o.table, o.ty) = (16, 8),
        4 => (o.table, o.ty) = (16, 8),
        10 if v == 2 => (o.table, o.ty) = (11, 7),
        11 => (o.table, o.ty) = (11, 7),
        12 if v == 1 => (o.table, o.ty) = (11, 9),
        20 => {
            cnt(&mut o, 12);
            if v >= 5 {
                o.flag = 0;
            }
        }
        21 => {
            cnt(&mut o, 13);
            if v >= 9 {
                o.flag = 0;
            }
        }
        22 | 23 => cnt(&mut o, 12),
        30 => {
            o.table = 14;
            match v {
                1 => (o.flag, o.ty) = (1, 3),
                2 => (o.flag, o.ty) = (1, 4),
                3 => o.ty = 3,
                4 => o.ty = 4,
                5 => (o.flag, o.ty) = (1, 5),
                6 => (o.flag, o.ty) = (1, 6),
                _ => o.table = -1,
            }
        }
        32 | 42 => {
            o.table = if g == 32 { 14 } else { 15 };
            o.flag = 1;
            match v {
                1 | 3 => o.ty = 3,
                2 | 4 => o.ty = 4,
                5 | 7 => o.ty = 5,
                6 | 8 => o.ty = 6,
                _ => o.table = -1,
            }
        }
        40 | 41 => {
            o.table = 15;
            o.flag = (g == 40) as usize;
            match v {
                1 => o.ty = 3,
                2 => o.ty = 4,
                3 => o.ty = 5,
                4 => o.ty = 6,
                _ => o.table = -1,
            }
        }
        _ => {}
    }
    o
}

/// Size of one object (octets) and the bits of packed objects; None when not known.
fn obj_size(g: i32, v: i32) -> (Option<usize>, usize) {
    const K20: [usize; 9] = [0, 5, 3, 5, 3, 4, 2, 4, 2];
    const K21: [usize; 13] = [0, 5, 3, 5, 3, 11, 9, 11, 9, 4, 2, 4, 2];
    const K22: [usize; 9] = [0, 5, 3, 5, 3, 11, 9, 11, 9];
    const K30: [usize; 7] = [0, 5, 3, 4, 2, 5, 9];
    const K31: [usize; 9] = [0, 5, 3, 11, 9, 4, 2, 5, 9];
    const K32: [usize; 9] = [0, 5, 3, 11, 9, 5, 9, 11, 15];
    const K43: [usize; 9] = [0, 6, 4, 12, 10, 6, 10, 12, 16];
    let tab = |k: &[usize]| {
        if v >= 1 && (v as usize) < k.len() {
            Some(k[v as usize])
        } else {
            None
        }
    };
    let s = match g {
        1 | 10 if v == 1 => return (Some(0), 1),
        1 | 10 => (v == 2).then_some(1),
        2 | 4 => match v {
            1 => Some(1),
            2 => Some(7),
            3 => Some(3),
            _ => None,
        },
        3 if v == 1 => return (Some(0), 2),
        3 => (v == 2).then_some(1),
        11 | 13 => match v {
            1 => Some(1),
            2 => Some(7),
            _ => None,
        },
        12 if v == 3 => return (Some(0), 1),
        12 => (v == 1 || v == 2).then_some(11),
        20 => tab(&K20),
        21 => tab(&K21),
        22 | 23 => tab(&K22),
        30 => tab(&K30),
        31 => tab(&K31),
        32 | 33 | 42 => tab(&K32),
        34 => match v {
            1 => Some(2),
            2 | 3 => Some(4),
            _ => None,
        },
        40 | 41 => match v {
            1 | 3 => Some(5),
            2 => Some(3),
            4 => Some(9),
            _ => None,
        },
        43 => tab(&K43),
        50 => match v {
            1 | 3 => Some(6),
            2 => Some(10),
            4 => Some(11),
            _ => None,
        },
        51 => (v == 1 || v == 2).then_some(6),
        52 => (v == 1 || v == 2).then_some(2),
        80 if v == 1 => return (Some(0), 1),
        110..=113 => (v > 0).then_some(v as usize),
        _ => None,
    };
    (s, 0)
}

fn decode_val(o: &ObjVal, d: &[u8]) -> String {
    let p = &d[o.flag..];
    let need = |k: usize| p.len() >= k;
    let mut s = match o.ty {
        1 if need(4) => le32(p).to_string(),
        2 if need(2) => (le16(p) as u16).to_string(),
        3 if need(4) => (le32(p) as i32).to_string(),
        4 if need(2) => (le16(p) as i16).to_string(),
        5 if need(4) => g6(f32::from_bits(le32(p)) as f64),
        6 if need(8) => g6(f64::from_bits(
            le32(p) as u64 | (le32(&p[4..]) as u64) << 32,
        )),
        7 => return if d[0] & 0x80 != 0 { "1" } else { "0" }.into(),
        8 => {
            return ["intermediate", "off", "on", "indeterminate"][((d[0] >> 6) & 3) as usize]
                .into();
        }
        9 if d.len() >= 10 => {
            const OP: [&str; 5] = ["null", "pulse on", "pulse off", "latch on", "latch off"];
            let (code, tc) = ((d[0] & 0x0F) as usize, d[0] >> 6);
            return format!(
                "{}{}, count {}, on {} ms, off {} ms",
                if code <= 4 { OP[code] } else { "operation ?" },
                match tc {
                    1 => " close",
                    2 => " trip",
                    _ => "",
                },
                d[1],
                le32(&d[2..]),
                le32(&d[6..])
            );
        }
        _ => return String::new(),
    };
    if o.flag > 0 && d[0] & 0x01 == 0 {
        s += " (offline)";
    }
    s
}

impl Tracker {
    pub fn new() -> Self {
        Tracker {
            next_id: 1,
            ..Default::default()
        }
    }
    pub fn clear(&mut self) {
        let n = self.next_id;
        *self = Tracker::new();
        self.next_id = n;
    }
    /// Oldest first.
    pub fn messages(&self) -> &VecDeque<Message> {
        &self.msgs
    }
    pub fn devices(&self) -> Vec<Device> {
        self.dev.values().cloned().collect()
    }
    pub fn device_count(&self) -> usize {
        self.dev.len()
    }
    pub fn find(&self, id: u64) -> Option<&Message> {
        let f = self.msgs.front()?.id;
        if id < f {
            return None;
        }
        self.msgs.get((id - f) as usize).filter(|m| m.id == id)
    }
    /// The same frame came through a stricter framing: name that link.
    pub fn relabel(&mut self, id: u64, link: &str) {
        if let Some(m) = self.msgs.iter_mut().rev().find(|m| m.id == id) {
            m.link = link.to_owned();
        }
    }
    fn push(&mut self, mut m: Message) -> u64 {
        m.id = self.next_id;
        self.next_id += 1;
        let id = m.id;
        self.msgs.push_back(m);
        while self.msgs.len() > MAX_MESSAGES {
            self.msgs.pop_front();
        }
        id
    }
    fn device(&mut self, proto: Proto, addr: i32, role: &str, t: f64) -> &mut Device {
        if !self.dev.contains_key(&(proto, addr)) && self.dev.len() >= MAX_DEVICES {
            // full: forget the device heard least recently
            if let Some(k) = self
                .dev
                .iter()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                .map(|(k, _)| *k)
            {
                self.dev.remove(&k);
            }
        }
        let d = self.dev.entry((proto, addr)).or_insert_with(|| Device {
            proto,
            addr,
            role: String::new(),
            first_sec: t,
            last_sec: t,
            last_poll_sec: -1.0,
            polls: 0,
            replies: 0,
            exceptions: 0,
            crc_bad: 0,
            unanswered: 0,
            unsolicited: 0,
            rtt_sum_ms: 0.0,
            rtt_n: 0,
            last_iin: String::new(),
            peers: Vec::new(),
            points: BTreeMap::new(),
        });
        if d.role.is_empty() {
            d.role = role.into();
            d.first_sec = t;
        } else if d.role != role && role != "?" && d.role != "?" {
            if !d.role.contains(role) {
                d.role += &format!(" and {role}");
            }
        } else if d.role == "?" {
            d.role = role.into();
        }
        d.last_sec = t;
        d
    }

    /// Returns the message id (0 when nothing was added, e.g. a DNP3 segment that only starts a fragment).
    pub fn add(&mut self, f: &Frame) -> u64 {
        let mut m = Message {
            time_sec: f.time_sec,
            link: f.link.clone(),
            proto: f.proto,
            raw: f.bytes.clone(),
            rtt_ms: -1.0,
            ..Default::default()
        };
        let Some(proto) = f.proto.filter(|p| *p != Proto::Unknown) else {
            self.counts.unknown += 1;
            m.proto = Some(Proto::Unknown);
            m.from = "?".into();
            m.to = "?".into();
            m.crc = -1;
            m.func = "not recognised".into();
            m.summary = format!(
                "{}{}{} bytes: unknown, proprietary or encrypted framing (for example MDS or MOSCAD); shown raw, not decoded",
                f.note,
                if f.note.is_empty() { "" } else { ", " },
                f.bytes.len()
            );
            return self.push(m);
        };
        m.crc = f.crc_ok as i32;
        if !f.crc_ok {
            self.counts.crc_bad += 1;
        }
        if f.bytes.len() < if proto == Proto::Dnp3 { 10 } else { 4 } {
            return 0;
        }
        if proto == Proto::Modbus {
            self.counts.modbus += 1;
            self.add_modbus(f, &mut m);
        } else {
            self.counts.dnp3 += 1;
            self.add_dnp(f, &mut m);
        }
        if m.func.is_empty() {
            return 0;
        }
        let pair_with = m.pair;
        let id = self.push(m);
        if pair_with != 0 {
            // a response keeps its request; its confirm points to it
            if let Some(q) = self.msgs.iter_mut().rev().find(|q| q.id == pair_with)
                && q.pair == 0
            {
                q.pair = id;
            }
            self.counts.paired += 1;
        }
        id
    }

    fn add_modbus(&mut self, f: &Frame, m: &mut Message) {
        let b = &f.bytes;
        let l = b.len();
        let (a, fc) = (b[0] as i32, b[1] as i32);
        let t = f.time_sec;
        let slave = if a == 0 {
            "all (broadcast)".to_owned()
        } else {
            format!("slave {a}")
        };
        if !f.crc_ok {
            m.from = "?".into();
            m.to = slave;
            m.func = modbus_function_name(fc & 0x7F).into();
            m.summary = "CRC failed: not decoded".into();
            if a != 0 {
                self.device(Proto::Modbus, a, "slave", t).crc_bad += 1;
            }
            return;
        }
        let pend = self.mb_pending.get(&a).filter(|p| t - p.t < 5.0).cloned();
        let pfc = pend.as_ref().map(|p| p.fc);
        let fc_base = fc & 0x7F;
        let resp = if fc & 0x80 != 0 {
            true
        } else {
            match fc {
                1..=4 => l == b[2] as usize + 5 && (l != 8 || pfc == Some(fc)),
                5 | 6 | 8 | 22 => pend.as_ref().is_some_and(|p| p.fc == fc && &p.bytes == b),
                7 | 11 | 12 | 17 => l != 4,
                15 | 16 => l == 8,
                23 => {
                    !(l >= 13 && l == b[10] as usize + 13)
                        || (pfc == Some(23) && l == b[2] as usize + 5)
                }
                24 => l != 6,
                _ => pfc == Some(fc),
            }
        };
        m.func = if modbus_known_function(fc_base) {
            modbus_function_name(fc_base).into()
        } else {
            format!("function {fc_base} (not known)")
        };
        let pl = |table, idx| point_label(Proto::Modbus, table, idx);
        let table_of = match fc_base {
            1 => 0,
            2 => 1,
            4 => 3,
            _ => 4,
        };
        let body = |b: &[u8]| {
            if l > 4 {
                format!("data {}", hex(&b[2..l - 2], 32))
            } else {
                "no data".into()
            }
        };

        if !resp {
            m.dir = 1;
            m.from = "master".into();
            m.to = slave;
            self.device(Proto::Modbus, -1, "master", t);
            let mut pts: Vec<(i32, i32, String)> = Vec::new();
            let mut p = PendingMb {
                fc,
                t,
                bytes: b.clone(),
                ..Default::default()
            };
            match fc {
                1..=4 if l >= 8 => {
                    p.start = be16(&b[2..]);
                    p.qty = be16(&b[4..]);
                    m.summary = format!(
                        "{} {}{} from {}",
                        p.qty,
                        table_name(table_of),
                        if p.qty == 1 { "" } else { "s" },
                        pl(table_of, p.start)
                    );
                }
                5 if l >= 8 => {
                    let v = be16(&b[4..]);
                    m.summary = format!(
                        "{} = {}",
                        pl(0, be16(&b[2..])),
                        match v {
                            0xFF00 => "ON",
                            0 => "OFF",
                            _ => "invalid value",
                        }
                    );
                    pts.push((
                        0,
                        be16(&b[2..]),
                        if v == 0xFF00 {
                            "ON (written)"
                        } else {
                            "OFF (written)"
                        }
                        .into(),
                    ));
                }
                6 if l >= 8 => {
                    let (r, v) = (be16(&b[2..]), be16(&b[4..]));
                    m.summary = format!("{} = {v} (0x{v:04X})", pl(4, r));
                    pts.push((4, r, format!("{v} (0x{v:04X}, written)")));
                }
                8 if l >= 8 => {
                    m.summary = format!(
                        "sub-function {}, data 0x{:04X}",
                        be16(&b[2..]),
                        be16(&b[4..])
                    )
                }
                15 if l >= 9 => {
                    let (st, q) = (be16(&b[2..]), be16(&b[4..]));
                    let mut vs = String::new();
                    let mut i = 0;
                    while i < q && 7 + (i / 8) as usize + 2 < l {
                        let v = (b[7 + (i / 8) as usize] >> (i % 8)) & 1;
                        if i < 32 {
                            vs.push(if v == 1 { '1' } else { '0' });
                        }
                        pts.push((
                            0,
                            st + i,
                            if v == 1 {
                                "ON (written)"
                            } else {
                                "OFF (written)"
                            }
                            .into(),
                        ));
                        i += 1;
                    }
                    m.summary = format!(
                        "{q} coils from {}: {vs}{}",
                        pl(0, st),
                        if q > 32 { "..." } else { "" }
                    );
                }
                16 if l >= 9 => {
                    let (st, q) = (be16(&b[2..]), be16(&b[4..]));
                    let mut vs = Vec::new();
                    let mut i = 0;
                    while i < q && 7 + 2 * i as usize + 1 + 2 < l {
                        let v = be16(&b[7 + 2 * i as usize..]);
                        if i < 12 {
                            vs.push(v.to_string());
                        }
                        pts.push((4, st + i, format!("{v} (0x{v:04X}, written)")));
                        i += 1;
                    }
                    m.summary = format!(
                        "{q} registers from {}: {}{}",
                        pl(4, st),
                        vs.join(", "),
                        if q > 12 { ", ..." } else { "" }
                    );
                }
                22 if l >= 10 => {
                    m.summary = format!(
                        "{} AND 0x{:04X} OR 0x{:04X}",
                        pl(4, be16(&b[2..])),
                        be16(&b[4..]),
                        be16(&b[6..])
                    )
                }
                23 if l >= 13 => {
                    p.start = be16(&b[2..]);
                    p.qty = be16(&b[4..]);
                    let (ws, wq) = (be16(&b[6..]), be16(&b[8..]));
                    let mut i = 0;
                    while i < wq && 11 + 2 * i as usize + 1 + 2 < l {
                        pts.push((
                            4,
                            ws + i,
                            format!("{} (written)", be16(&b[11 + 2 * i as usize..])),
                        ));
                        i += 1;
                    }
                    m.summary = format!(
                        "read {} from {}, write {wq} from {}",
                        p.qty,
                        pl(4, p.start),
                        pl(4, ws)
                    );
                }
                24 if l >= 6 => m.summary = format!("FIFO at {}", pl(4, be16(&b[2..]))),
                _ => m.summary = body(b),
            }
            if a != 0 {
                let d = self.device(Proto::Modbus, a, "slave", t);
                d.polls += 1;
                d.last_poll_sec = t;
                if pend.is_some() {
                    d.unanswered += 1;
                }
                for (tb, i, v) in pts {
                    d.set_point(tb, i, v, t);
                }
                p.id = self.next_id;
                if self.mb_pending.len() < MAX_PENDING || self.mb_pending.contains_key(&a) {
                    self.mb_pending.insert(a, p);
                }
            }
            return;
        }

        // a response
        m.dir = 2;
        m.from = slave;
        m.to = "master".into();
        self.device(Proto::Modbus, -1, "master", t);
        let paired = pend.as_ref().filter(|p| p.fc == fc_base).cloned();
        let d = self.device(Proto::Modbus, a, "slave", t);
        d.replies += 1;
        if let Some(p) = &paired {
            m.pair = p.id;
            m.rtt_ms = (t - p.t) * 1000.0;
            d.rtt_sum_ms += m.rtt_ms;
            d.rtt_n += 1;
        }
        if fc & 0x80 != 0 {
            d.exceptions += 1;
            m.func = "exception".into();
            let c = b[2] as i32;
            m.summary = format!(
                "{} (code {c}) to {}",
                modbus_exception_name(c),
                modbus_function_name(fc_base)
            );
        } else {
            match fc {
                1 | 2 => {
                    let bc = b[2] as i32;
                    let q = paired.as_ref().map_or(bc * 8, |p| p.qty);
                    let mut vs = String::new();
                    let mut i = 0;
                    while i < q && i < bc * 8 && 3 + (i / 8) as usize + 2 < l {
                        let v = (b[3 + (i / 8) as usize] >> (i % 8)) & 1;
                        if i < 32 {
                            vs.push(if v == 1 { '1' } else { '0' });
                        }
                        if let Some(p) = &paired {
                            d.set_point(
                                table_of,
                                p.start + i,
                                if v == 1 { "ON" } else { "OFF" }.into(),
                                t,
                            );
                        }
                        i += 1;
                    }
                    m.summary = match &paired {
                        Some(p) => format!(
                            "{q} {}s from {}: {vs}{}",
                            table_name(table_of),
                            pl(table_of, p.start),
                            if q > 32 { "..." } else { "" }
                        ),
                        None => format!("{bc} bytes of bits (request not heard): {vs}"),
                    };
                }
                3 | 4 | 23 => {
                    let n = (b[2] / 2) as usize;
                    let mut vs = Vec::new();
                    for i in 0..n {
                        if 3 + 2 * i + 1 + 2 > l {
                            break;
                        }
                        let v = be16(&b[3 + 2 * i..]);
                        if i < 12 {
                            vs.push(v.to_string());
                        }
                        if let Some(p) = &paired {
                            d.set_point(
                                if fc == 23 { 4 } else { table_of },
                                p.start + i as i32,
                                format!("{v} (0x{v:04X})"),
                                t,
                            );
                        }
                    }
                    let more = if n > 12 { ", ..." } else { "" };
                    m.summary = if fc == 23 {
                        format!("{n} registers read: {}", vs.join(", "))
                    } else {
                        match &paired {
                            Some(p) => format!(
                                "{n} {}s from {}: {}{more}",
                                table_name(table_of),
                                pl(table_of, p.start),
                                vs.join(", ")
                            ),
                            None => format!(
                                "{n} registers (request not heard): {}{more}",
                                vs.join(", ")
                            ),
                        }
                    };
                }
                5 if l >= 8 => {
                    let on = be16(&b[4..]) == 0xFF00;
                    m.summary = format!(
                        "confirmed: {} = {}",
                        pl(0, be16(&b[2..])),
                        if on { "ON" } else { "OFF" }
                    );
                    d.set_point(0, be16(&b[2..]), if on { "ON" } else { "OFF" }.into(), t);
                }
                6 if l >= 8 => {
                    let v = be16(&b[4..]);
                    m.summary = format!("confirmed: {} = {v}", pl(4, be16(&b[2..])));
                    d.set_point(4, be16(&b[2..]), format!("{v} (0x{v:04X})"), t);
                }
                7 => m.summary = format!("exception status 0x{:02X}", b[2]),
                8 if l >= 8 => {
                    m.summary = format!(
                        "echo: sub-function {}, data 0x{:04X}",
                        be16(&b[2..]),
                        be16(&b[4..])
                    )
                }
                11 if l >= 8 => {
                    m.summary = format!("status 0x{:04X}, {} events", be16(&b[2..]), be16(&b[4..]))
                }
                12 => m.summary = format!("event log, {} bytes", b[2]),
                15 | 16 if l >= 8 => {
                    m.summary = format!(
                        "confirmed: {} {} from {}",
                        be16(&b[4..]),
                        if fc == 15 { "coils" } else { "registers" },
                        pl(if fc == 15 { 0 } else { 4 }, be16(&b[2..]))
                    )
                }
                17 if l >= 5 => {
                    m.summary = format!(
                        "server ID: {}",
                        hex(&b[3..3 + (b[2] as usize).min(l - 5)], 32)
                    )
                }
                22 if l >= 10 => {
                    m.summary = format!(
                        "confirmed: {} AND 0x{:04X} OR 0x{:04X}",
                        pl(4, be16(&b[2..])),
                        be16(&b[4..]),
                        be16(&b[6..])
                    )
                }
                24 => {
                    m.summary = format!("FIFO: {} values", if l >= 6 { be16(&b[4..]) } else { 0 })
                }
                _ => m.summary = body(b),
            }
        }
        if paired.is_some() {
            self.mb_pending.remove(&a);
        }
    }

    fn add_dnp(&mut self, f: &Frame, m: &mut Message) {
        let b = &f.bytes;
        let t = f.time_sec;
        let (len, ctrl, dst, src) = (b[2] as usize, b[3] as i32, le16(&b[4..]), le16(&b[6..]));
        let from_master = ctrl & 0x80 != 0;
        let prm = ctrl & 0x40 != 0;
        let lfc = ctrl & 0x0F;
        m.from = format!(
            "{} {src}",
            if from_master { "master" } else { "outstation" }
        );
        m.to = if dnp_broadcast(dst) {
            "all (broadcast)".into()
        } else {
            format!(
                "{} {dst}",
                if from_master { "outstation" } else { "master" }
            )
        };
        if !dnp_broadcast(dst) {
            let dd = self.device(
                Proto::Dnp3,
                dst,
                if from_master { "outstation" } else { "master" },
                t,
            );
            if !dd.peers.contains(&src) && dd.peers.len() < 64 {
                dd.peers.push(src);
            }
        }
        let ds = self.device(
            Proto::Dnp3,
            src,
            if from_master { "master" } else { "outstation" },
            t,
        );
        if !ds.peers.contains(&dst) && ds.peers.len() < 64 {
            ds.peers.push(dst);
        }
        m.dir = if from_master { 1 } else { 2 };
        if !f.crc_ok {
            ds.crc_bad += 1;
            m.func = dnp_link_function_name(prm, lfc).into();
            m.summary = format!("CRC failed in data block {}: not decoded", f.bad_block);
            self.dnp_transport.remove(&(src, dst));
            return;
        }
        // the link layer: requests that want a link reply, and the replies
        if prm && matches!(lfc, 0 | 2 | 3 | 9) && self.dnp_link.len() < MAX_PENDING {
            self.dnp_link.insert(
                (src, dst),
                PendingDnp {
                    id: self.next_id,
                    t,
                },
            );
        }
        if !prm
            && let Some(p) = self.dnp_link.get(&(dst, src)).copied()
            && t - p.t < 5.0
        {
            m.pair = p.id;
            m.rtt_ms = (t - p.t) * 1000.0;
            self.dnp_link.remove(&(dst, src));
        }
        let user_data = prm && (lfc == 3 || lfc == 4) && len > 5;
        if !user_data {
            m.func = dnp_link_function_name(prm, lfc).into();
            m.summary = format!(
                "link layer{}{}",
                if prm && ctrl & 0x10 != 0 {
                    if ctrl & 0x20 != 0 {
                        ", FCB 1"
                    } else {
                        ", FCB 0"
                    }
                } else {
                    ""
                },
                if !prm && ctrl & 0x10 != 0 {
                    ", data flow control"
                } else {
                    ""
                }
            );
            return;
        }
        let mut ud = Vec::new();
        let (mut q, mut left) = (10, len - 5);
        while left > 0 && q < b.len() {
            let k = left.min(16).min(b.len() - q);
            ud.extend_from_slice(&b[q..q + k]);
            q += k + 2;
            left -= left.min(16);
        }
        if ud.is_empty() {
            m.func = "transport segment".into();
            m.summary = "empty".into();
            return;
        }
        let th = ud[0] as i32;
        let seq = th & 0x3F;
        let (fin, fir) = (th & 0x80 != 0, th & 0x40 != 0);
        let key = (src, dst);
        if fir {
            if self.dnp_transport.len() < MAX_PENDING || self.dnp_transport.contains_key(&key) {
                self.dnp_transport.insert(key, ud[1..].to_vec());
                self.dnp_tseq.insert(key, seq);
            }
        } else if self.dnp_transport.contains_key(&key)
            && ((self.dnp_tseq.get(&key).copied().unwrap_or(-9) + 1) & 0x3F) == seq
        {
            let v = self.dnp_transport.get_mut(&key).expect("checked");
            v.extend_from_slice(&ud[1..]);
            self.dnp_tseq.insert(key, seq);
            if v.len() > 4096 {
                self.dnp_transport.remove(&key);
                m.func = "transport segment".into();
                m.summary = "application fragment over 4096 bytes: dropped".into();
                return;
            }
        } else {
            self.dnp_transport.remove(&key);
            m.func = "transport segment".into();
            m.summary = format!("segment {seq} without its first segment: the fragment is dropped");
            return;
        }
        if !fin {
            m.func = "transport segment".into();
            m.summary = format!(
                "segment {seq}{}, {} bytes of the application fragment so far",
                if fir { " (first)" } else { "" },
                self.dnp_transport.get(&key).map_or(0, |v| v.len())
            );
            return;
        }
        let app = self.dnp_transport.remove(&key).unwrap_or_default();
        self.dnp_app(&app, src, dst, from_master, m);
    }

    fn dnp_app(&mut self, a: &[u8], src: i32, dst: i32, from_master: bool, m: &mut Message) {
        let t = m.time_sec;
        if a.len() < 2 {
            m.func = "application fragment".into();
            m.summary = "too short to read".into();
            return;
        }
        let (ac, fc) = (a[0] as i32, a[1] as i32);
        let seq = ac & 0x0F;
        let (con, uns) = (ac & 0x20 != 0, ac & 0x10 != 0);
        let (master, outst) = if from_master { (src, dst) } else { (dst, src) };
        m.func = dnp_function_name(fc).into();
        let mut parts: Vec<String> = Vec::new();
        if matches!(fc, 32 | 33 | 131) {
            m.encrypted = true;
            self.counts.encrypted += 1;
            m.summary = "Secure Authentication message: shown raw, not decoded".into();
            return;
        }
        let resp = fc == 129 || fc == 130;
        let mut pos = 2;
        let has_od = !dnp_broadcast(outst);
        if has_od {
            self.device(Proto::Dnp3, outst, "outstation", t);
        }
        let mut pts: Vec<(i32, i32, String)> = Vec::new();
        if resp {
            if a.len() < 4 {
                m.summary = "response too short to read".into();
                return;
            }
            let iin = dnp_iin_text(a[2], a[3]);
            if has_od {
                self.device(Proto::Dnp3, outst, "outstation", t).last_iin = iin.clone();
            }
            if a[2] != 0 || a[3] != 0 {
                parts.push(format!("IIN: {iin}"));
            }
            pos = 4;
        }
        let data = resp || req_carries_data(fc);
        let mut class_poll = [false; 4];
        let mut n_obj = 0;
        while pos + 3 <= a.len() {
            let (g, v, q) = (a[pos] as i32, a[pos + 1] as i32, a[pos + 2] as i32);
            pos += 3;
            if g == 120 {
                m.encrypted = true;
                self.counts.encrypted += 1;
                parts.push("g120 Secure Authentication object: not decoded".into());
                break;
            }
            let (pre, rc) = ((q >> 4) & 7, q & 0x0F);
            let (mut start, mut stop, mut count): (i64, i64, i64) = (-1, -1, 0);
            let need = |k: usize| pos + k <= a.len();
            let mut ok = true;
            match rc {
                0 if need(2) => {
                    start = a[pos] as i64;
                    stop = a[pos + 1] as i64;
                    pos += 2;
                }
                1 if need(4) => {
                    start = le16(&a[pos..]) as i64;
                    stop = le16(&a[pos + 2..]) as i64;
                    pos += 4;
                }
                2 if need(8) => {
                    start = le32(&a[pos..]) as i64;
                    stop = le32(&a[pos + 4..]) as i64;
                    pos += 8;
                }
                6 => {}
                7 | 0xB if need(1) => {
                    count = a[pos] as i64;
                    pos += 1;
                }
                8 if need(2) => {
                    count = le16(&a[pos..]) as i64;
                    pos += 2;
                }
                9 if need(4) => {
                    count = le32(&a[pos..]) as i64;
                    pos += 4;
                }
                0..=2 | 7..=9 | 0xB => {
                    parts.push("object header cut short".into());
                    ok = false;
                }
                _ => {
                    parts.push(format!(
                        "g{g}v{v} qualifier 0x{q:02X} not known: the rest is not read"
                    ));
                    ok = false;
                }
            }
            if !ok {
                break;
            }
            if rc <= 2 {
                if stop < start {
                    parts.push(format!(
                        "g{g}v{v} range {start}-{stop} not valid: the rest is not read"
                    ));
                    break;
                }
                count = stop - start + 1;
            }
            n_obj += 1;
            let mut desc = format!("g{g}v{v}");
            if rc <= 2 {
                desc += &format!(" [{start}-{stop}]");
            } else if rc == 6 {
                desc += " all";
            } else {
                desc += &format!(" x{count}");
            }
            if g == 60 && (1..=4).contains(&v) {
                class_poll[(v - 1) as usize] = true;
                continue;
            }
            if !data || rc == 6 {
                parts.push(desc);
                continue;
            }
            let (sz, bits) = obj_size(g, v);
            let ov = obj_val(g, v);
            let psz = match pre {
                1 | 4 => 1,
                2 | 5 => 2,
                3 | 6 => 4,
                _ => 0,
            };
            if bits > 0 {
                if pre != 0 {
                    parts
                        .push(desc + ": packed objects with an index prefix: the rest is not read");
                    break;
                }
                let nb = ((count as usize).saturating_mul(bits)).div_ceil(8);
                if pos + nb > a.len() {
                    parts.push(desc + ": cut short");
                    break;
                }
                if has_od && matches!(g, 1 | 10 | 3) {
                    for i in 0..count {
                        let bit = (i as usize) * bits;
                        let val = (a[pos + bit / 8] >> (bit % 8)) & ((1 << bits) - 1);
                        let table = match g {
                            1 => 10,
                            10 => 11,
                            _ => 16,
                        };
                        const DBL: [&str; 4] = ["intermediate", "off", "on", "indeterminate"];
                        let s = if bits == 2 {
                            DBL[(val & 3) as usize]
                        } else if val != 0 {
                            "1"
                        } else {
                            "0"
                        };
                        pts.push((table, (start.max(0) + i) as i32, s.into()));
                    }
                }
                if g == 80 && fc == 2 {
                    desc += " (clear device restart)";
                }
                pos += nb;
                parts.push(desc);
                continue;
            }
            if sz.is_none() && pre < 4 {
                parts.push(desc + ": object size not known, the rest is not read");
                break;
            }
            let mut cut = false;
            let mut extra = String::new();
            for i in 0..count {
                let mut idx = if start >= 0 { start + i } else { i };
                if pos + psz > a.len() {
                    cut = true;
                    break;
                }
                match pre {
                    1 => idx = a[pos] as i64,
                    2 => idx = le16(&a[pos..]) as i64,
                    3 => idx = le32(&a[pos..]) as i64,
                    _ => {}
                }
                let osz = match pre {
                    4 => a[pos] as usize,
                    5 => le16(&a[pos..]) as usize,
                    6 => le32(&a[pos..]) as usize,
                    _ => sz.unwrap_or(0),
                };
                pos += psz;
                if pos.saturating_add(osz) > a.len() {
                    cut = true;
                    break;
                }
                let d = &a[pos..pos + osz];
                if g == 50 && (v == 1 || v == 3) && osz >= 6 {
                    let ms = le32(d) as i64 | (le16(&d[4..]) as i64) << 32;
                    extra = format!("time {}", utc_ms(ms));
                } else if g == 52 && osz >= 2 {
                    extra = format!("delay {} {}", le16(d), if v == 1 { "s" } else { "ms" });
                } else if ov.table >= 0 && has_od && osz > ov.flag {
                    let mut val = decode_val(&ov, d);
                    if !resp {
                        val += " (command)";
                    }
                    if !val.is_empty() && pts.len() < MAX_POINTS {
                        pts.push((ov.table, idx as i32, val));
                    }
                }
                pos += osz;
            }
            if !extra.is_empty() {
                desc += &format!(" {extra}");
            }
            parts.push(if cut { desc + ": cut short" } else { desc });
            if cut {
                break;
            }
        }
        if has_od {
            let od = self.device(Proto::Dnp3, outst, "outstation", t);
            for (tb, i, v) in pts {
                od.set_point(tb, i, v, t);
            }
        }
        let mut head = String::new();
        if fc == 1 && class_poll.iter().any(|&c| c) {
            if class_poll.iter().all(|&c| c) {
                head = "integrity poll (class 0 1 2 3)".into();
            } else {
                let cl: Vec<String> = (0..4)
                    .filter(|&k| class_poll[k])
                    .map(|k| k.to_string())
                    .collect();
                head = format!("class poll (class {})", cl.join(" "));
            }
        } else if matches!(fc, 20..=22) && class_poll[1..].iter().any(|&c| c) {
            head = "classes".into();
            for k in 1..4 {
                if class_poll[k] {
                    head += &format!(" {k}");
                }
            }
        } else if fc == 2 && parts.first().is_some_and(|p| p.starts_with("g50v")) {
            head = "time sync".into();
        } else if fc == 23 {
            head = "time sync: delay measurement".into();
        } else if fc == 24 {
            head = "time sync: record current time".into();
        }
        if resp && n_obj == 0 {
            parts.insert(0, "no objects".into());
        }
        let mut all: Vec<String> = Vec::new();
        if !head.is_empty() {
            all.push(head);
        }
        all.extend(parts);
        if con {
            all.push("confirm requested".into());
        }
        m.summary = if all.is_empty() {
            "no objects".into()
        } else {
            all.join("; ")
        };

        let pk = (master, outst);
        if fc == 0 {
            // application confirm of a response that asked for one
            m.dir = 1;
            if let Some(p) = self.dnp_app.get(&(pk, seq + 16)).copied()
                && t - p.t < 10.0
            {
                m.pair = p.id;
                m.rtt_ms = (t - p.t) * 1000.0;
                self.dnp_app.remove(&(pk, seq + 16));
            }
            return;
        }
        if !resp {
            m.dir = 1;
            let had = self.dnp_app.contains_key(&(pk, seq));
            if has_od {
                let od = self.device(Proto::Dnp3, outst, "outstation", t);
                od.polls += 1;
                od.last_poll_sec = t;
                if had {
                    od.unanswered += 1;
                }
            }
            if self.dnp_app.len() < MAX_PENDING || had {
                self.dnp_app.insert(
                    (pk, seq),
                    PendingDnp {
                        id: self.next_id,
                        t,
                    },
                );
            }
            return;
        }
        if fc == 130 || uns {
            m.dir = 3;
            if has_od {
                self.device(Proto::Dnp3, outst, "outstation", t).unsolicited += 1;
            }
        } else {
            m.dir = 2;
            let p = self
                .dnp_app
                .get(&(pk, seq))
                .copied()
                .filter(|p| t - p.t < 10.0);
            if let Some(p) = p {
                m.pair = p.id;
                m.rtt_ms = (t - p.t) * 1000.0;
                self.dnp_app.remove(&(pk, seq));
            }
            if has_od {
                let od = self.device(Proto::Dnp3, outst, "outstation", t);
                od.replies += 1;
                if p.is_some() {
                    od.rtt_sum_ms += m.rtt_ms;
                    od.rtt_n += 1;
                }
            }
        }
        if con && self.dnp_app.len() < MAX_PENDING {
            self.dnp_app.insert(
                (pk, seq + 16),
                PendingDnp {
                    id: self.next_id,
                    t,
                },
            );
        }
    }
}
