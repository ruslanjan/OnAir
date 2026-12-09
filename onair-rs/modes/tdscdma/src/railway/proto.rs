// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Chinese railway CIR / FFSK frames (KLW end-of-train and TDCS train dispatch), ported from the C++ port of
//! frank-1225/railair-terminal (GPL-3.0-or-later; see THIRD_PARTY.md and docs/railway.md for the field provenance).
//!
//! On the air: 160 bits of 0101 preamble, the 32 bit sync word 0x0DD4259F, then the frame in BCH(26,16) words (two bytes
//! each, MSB first, 10 check bits, generator 0x5B9). The frame: 0x0C, length, header, the payload and a CRC-16 (CCITT,
//! start 0). Receive only.

use std::collections::BTreeMap;
use std::sync::OnceLock;

/// The two protocols.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    Klw,
    Tdcs,
}

/// One decoded frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Message {
    pub tdcs: bool,
    pub corrected_bits: u32,
    pub raw: Vec<u8>,
    pub train: String,
    pub locomotive: String,
    pub loco_code: String,
    pub loco_serial: String,
    pub tail_id: String,
    pub action: String,
    pub parameter: String,
    pub clock_sync: String,
    pub extra: String,
    pub action_code: u32,
    pub command_reserved: u32,
    /// Brake pipe pressure, kPa (KLW pressure messages only).
    pub pressure_kpa: Option<u32>,
    pub signal_type: u32,
    pub semaphore_type: u32,
    pub locomotive_role: u32,
    pub speed_kmh: u32,
    pub weight_tonnes: u32,
    pub car_count: u32,
    pub station: u32,
    pub track: u32,
    pub actual_track: u32,
    pub driver: u32,
    pub length: f64,
    pub kilometer: Option<f64>,
    pub increasing_mileage: bool,
    pub test_frame: bool,
}

impl Message {
    pub fn protocol(&self) -> Protocol {
        if self.tdcs {
            Protocol::Tdcs
        } else {
            Protocol::Klw
        }
    }
}

/// The locomotive model of a code ("" when unknown).
pub fn locomotive_model(code: u32) -> &'static str {
    onair_mode_cell::lbj::loco::MODELS
        .iter()
        .find(|m| m.0 == code)
        .map_or("", |m| m.1)
}

fn le(p: &[u8]) -> u32 {
    p.iter()
        .enumerate()
        .fold(0, |v, (i, &b)| v | u32::from(b) << (8 * i))
}

fn hex(p: &[u8]) -> String {
    p.iter().map(|b| format!("{b:02x}")).collect()
}

fn bcd(p: &[u8]) -> String {
    const C: &[u8; 16] = b"0123456789?B -][";
    let mut s = String::new();
    for &b in p {
        s.push(C[usize::from(b >> 4)] as char);
        s.push(C[usize::from(b & 15)] as char);
    }
    s
}

fn digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}

fn action(code: u32) -> Option<&'static str> {
    Some(match code {
        0x24 => "Vent",
        0x25 => "Vent response",
        0x91 => "Pressure query",
        0x92 => "Pressure response",
        0x83 => "Disconnect",
        0x84 => "Disconnect response",
        0xB5 => "Connect",
        0xB6 => "Connect response",
        0x30 => "Tail pressure alarm",
        0x31 => "Pressure alarm response",
        0xB0 => "Tail low battery alarm",
        0xB1 => "Low battery response",
        0x5B => "Tail connection request",
        0x93 => "Automatic pressure query",
        0x94 => "Automatic pressure response",
        0xA1 => "Clock calibration",
        0xA2 => "Clock calibration response",
        0xA3 => "Pressure calibration",
        0xA4 => "Pressure calibration response",
        _ => return None,
    })
}

fn date_ok(y: u32, mo: u32, d: u32) -> bool {
    let leap = y.is_multiple_of(4) && (!y.is_multiple_of(100) || y.is_multiple_of(400));
    let days = match mo {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if leap => 29,
        2 => 28,
        _ => return false,
    };
    d >= 1 && d <= days
}

fn klw(p: &[u8], n: usize, m: &mut Message) -> bool {
    if p.len() < n {
        return false;
    }
    let loco: Vec<u8>;
    let (command, parameter): (&[u8], &[u8]);
    if n == 6 {
        loco = p[0..2].to_vec();
        command = &p[2..4];
        parameter = &p[4..6];
    } else if n == 11 || (n == 17 && (p[5] == 0xA1 || p[5] == 0xA2)) {
        let mut l = p[0..4].to_vec();
        command = &p[4..6];
        parameter = &p[9..11];
        if p[6] == 0xAA && p[7] == 0xAA && p[8] == 0xA0 && n == 11 {
            l.truncate(2);
            m.extra = hex(&p[2..4]) + &hex(&p[6..9]);
        } else {
            m.tail_id = bcd(&p[6..9]);
        }
        loco = l;
        if n == 17 {
            let s = bcd(&p[11..17]);
            if digits(&s) {
                let num = |at: usize| s[at..at + 2].parse::<u32>().unwrap_or(99);
                if date_ok(2000 + num(0), num(2), num(4))
                    && num(6) < 24
                    && num(8) < 60
                    && num(10) < 60
                {
                    m.clock_sync = format!(
                        "20{}-{}-{}T{}:{}:{}",
                        &s[0..2],
                        &s[2..4],
                        &s[4..6],
                        &s[6..8],
                        &s[8..10],
                        &s[10..12]
                    );
                }
            }
        }
    } else if n == 15 {
        loco = vec![p[7], p[8], p[0], p[1]];
        command = &p[2..4];
        parameter = &p[4..6];
        m.tail_id = bcd(&[p[6], p[9], p[10]]);
        m.extra = hex(&p[11..15]);
    } else {
        return false;
    }
    let raw = bcd(&loco);
    if raw.len() == 8 && digits(&raw) {
        m.loco_code = raw[0..3].to_string();
        m.loco_serial = raw[4..].to_string();
        let model = locomotive_model(m.loco_code.parse().unwrap_or(0));
        m.locomotive = format!(
            "{}-{}",
            if model.is_empty() {
                &m.loco_code
            } else {
                model
            },
            m.loco_serial
        );
    } else {
        m.locomotive = raw;
    }
    m.action_code = u32::from(command[1]);
    m.command_reserved = u32::from(command[0]);
    m.action = action(m.action_code)
        .map(String::from)
        .unwrap_or_else(|| format!("Unknown 0x{}", hex(&command[1..2])));
    if !(parameter[0] == 255 && (parameter[1] == 255 || parameter[1] == 0xA5)) {
        m.parameter = bcd(&parameter[0..2]);
    }
    let pressure = matches!(
        m.action_code,
        0x91 | 0x92 | 0x30 | 0x31 | 0x93 | 0x94 | 0xA3 | 0xA4
    );
    if pressure && digits(&m.parameter) {
        m.pressure_kpa = m.parameter.parse().ok();
    }
    true
}

/// CRC-16 CCITT (polynomial 0x1021, start 0, MSB first).
pub fn crc16(p: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &b in p {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = (crc << 1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 };
        }
    }
    crc
}

/// Parses and checks a whole frame (header, length, CRC and the protocol's fields).
pub fn parse_frame(f: &[u8]) -> Option<Message> {
    if f.len() < 13
        || f[0] != 0x0C
        || f.len() != usize::from(f[1]) + 2
        || f.len() != usize::from(f[10]) + 13
        || f[7] != 0x1F
        || f[8] != 0x8C
    {
        return None;
    }
    let n = f.len();
    if crc16(&f[..n - 2]) != (u16::from(f[n - 2]) << 8 | u16::from(f[n - 1])) {
        return None;
    }
    let mut m = Message::default();
    let p = &f[11..];
    if f[2] == 0
        && f[3] == 0x3F
        && f[4] == 0x1F
        && f[5] == 0
        && f[6] == 0
        && f[9] == 0x30
        && f[10] == 32
    {
        m.tdcs = true;
        m.signal_type = u32::from(p[0]);
        m.semaphore_type = u32::from(p[1]);
        m.locomotive_role = u32::from(p[2] & 3);
        for &c in &p[3..7] {
            if c != 0 && c != b' ' {
                if !(32..=126).contains(&c) {
                    return None;
                }
                m.train.push(c as char);
            }
        }
        m.train += &le(&p[7..10]).to_string();
        m.loco_code = format!("{:03}", le(&p[10..12]));
        m.loco_serial = format!("{:04}", le(&p[12..14]));
        let model = locomotive_model(le(&p[10..12]));
        m.locomotive = format!(
            "{}-{}",
            if model.is_empty() {
                &m.loco_code
            } else {
                model
            },
            m.loco_serial
        );
        let mileage = le(&p[14..17]);
        m.test_frame = mileage == 9_999_888 || mileage == 8_888_888;
        if !m.test_frame && mileage != 0xFF_FFFF && mileage != 9_999_999 {
            let sign = if mileage & 0x80_0000 != 0 { -1.0 } else { 1.0 };
            m.kilometer = Some(f64::from(mileage & 0x3F_FFFF) / 1000.0 * sign);
            m.increasing_mileage = mileage & 0x40_0000 != 0;
        }
        m.speed_kmh = le(&p[17..20]) & 0x3FF;
        m.weight_tonnes = le(&p[20..22]);
        m.length = f64::from(le(&p[22..24])) / 10.0;
        m.car_count = u32::from(p[24]);
        m.station = le(&p[25..27]);
        m.track = u32::from(p[27]);
        m.actual_track = u32::from(p[28]);
        m.driver = le(&p[29..32]);
    } else if f[2] == 0x41 && f[3] == 0x3F && f[4] == 0x1F && f[5] == 0 && f[6] <= 1 && f[9] == 0xA5
    {
        if !klw(p, usize::from(f[10]), &mut m) {
            return None;
        }
    } else {
        return None;
    }
    m.raw = f.to_vec();
    Some(m)
}

/// The BCH(26,16) remainder of a 26 bit word (generator 0x5B9).
pub fn syndrome(mut word: u32) -> u32 {
    for i in (0..16).rev() {
        if word & (1 << (i + 10)) != 0 {
            word ^= 0x5B9 << i;
        }
    }
    word
}

/// Every error pattern of up to two bits, by syndrome.
fn errors() -> &'static [Vec<u32>] {
    static T: OnceLock<Vec<Vec<u32>>> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = vec![Vec::new(); 1024];
        t[0].push(0);
        for i in 0..26 {
            let a = 1u32 << i;
            t[syndrome(a) as usize].push(a);
            for j in 0..i {
                let b = a | (1 << j);
                t[syndrome(b) as usize].push(b);
            }
        }
        t
    })
}

/// The sync word.
pub const SYNC: u32 = 0x0DD4_259F;

#[derive(Clone, Debug)]
struct Candidate {
    bytes: Vec<u8>,
    corrected: u32,
}

/// Finds frames in a bit stream. A syndrome can name several error patterns of up to two bits: all bounded candidates
/// are carried, and only a unique frame passing the CRC and the header checks is published.
#[derive(Clone, Debug, Default)]
pub struct FrameFinder {
    pub syncs: u64,
    pub crc_failures: u64,
    pub rejected: u64,
    pub ambiguous: u64,
    shift: u32,
    word: u32,
    seen: u32,
    bits: u32,
    active: bool,
    inverted: bool,
    candidates: Vec<Candidate>,
}

impl FrameFinder {
    pub fn feed(&mut self, bit: bool, out: &mut Vec<Message>) {
        self.shift = (self.shift << 1) | u32::from(bit);
        self.seen = (self.seen + 1).min(32);
        if !self.active {
            if self.seen < 32 {
                return;
            }
            let e = (self.shift ^ SYNC).count_ones();
            if e > 2 && e < 30 {
                return;
            }
            self.active = true;
            self.inverted = e >= 30;
            self.word = 0;
            self.bits = 0;
            self.candidates = vec![Candidate {
                bytes: Vec::new(),
                corrected: 0,
            }];
            self.syncs += 1;
            return;
        }
        self.word = (self.word << 1) | u32::from(bit ^ self.inverted);
        self.bits += 1;
        if self.bits < 26 {
            return;
        }
        let word = self.word & 0x3FF_FFFF;
        let mut pending: BTreeMap<Vec<u8>, u32> = BTreeMap::new();
        let mut valid: BTreeMap<Vec<u8>, Message> = BTreeMap::new();
        for prev in &self.candidates {
            for &mask in &errors()[syndrome(word) as usize] {
                let value = (word ^ mask) >> 10;
                let mut data = prev.bytes.clone();
                data.push((value >> 8) as u8);
                data.push(value as u8);
                let expected = usize::from(data[1]) + 2;
                if data[0] != 0x0C || !(13..=257).contains(&expected) {
                    continue;
                }
                if data.len() >= 12
                    && (usize::from(data[1]) != usize::from(data[10]) + 11
                        || data[7] != 0x1F
                        || data[8] != 0x8C)
                {
                    continue;
                }
                let corrected = prev.corrected + mask.count_ones();
                if data.len() < expected {
                    let e = pending.entry(data).or_insert(corrected);
                    *e = (*e).min(corrected);
                } else {
                    data.truncate(expected);
                    if let Some(mut m) = parse_frame(&data) {
                        m.corrected_bits = corrected;
                        match valid.get(&data) {
                            Some(v) if v.corrected_bits <= corrected => {}
                            _ => {
                                valid.insert(data, m);
                            }
                        }
                    } else {
                        self.crc_failures += 1;
                    }
                }
            }
        }
        self.word = 0;
        self.bits = 0;
        if !valid.is_empty() {
            if valid.len() == 1 {
                out.extend(valid.into_values());
            } else {
                self.ambiguous += 1;
            }
            self.active = false;
            self.candidates.clear();
        } else if pending.is_empty() || pending.len() > 64 {
            self.rejected += 1;
            self.active = false;
            self.candidates.clear();
        } else {
            self.candidates = pending
                .into_iter()
                .map(|(bytes, corrected)| Candidate { bytes, corrected })
                .collect();
        }
    }
}

/// The frame of the built-in test signal.
pub fn demo_frame(protocol: Protocol) -> Vec<u8> {
    let mut f: Vec<u8> = vec![0x0C, 0, 0, 0x3F, 0x1F, 0, 0, 0x1F, 0x8C, 0x30, 32];
    if protocol == Protocol::Tdcs {
        f.resize(43, 0);
        let p = &mut f[11..];
        let mut put = |at: usize, n: u32, bytes: usize| {
            for i in 0..bytes {
                p[at + i] = (n >> (8 * i)) as u8;
            }
        };
        put(7, 112, 3);
        put(10, 242, 2);
        put(12, 521, 2);
        put(14, 1_161_011, 3);
        put(17, 124, 3);
        put(20, 800, 2);
        put(22, 410, 2);
        put(25, 130, 2);
        put(29, 123_456, 3);
        p[0] = 3;
        p[1] = 3;
        p[2] = 1;
        p[3] = b'T';
        p[24] = 18;
        p[27] = 4;
        p[28] = 5;
    } else {
        f[2] = 0x41;
        f[9] = 0xA5;
        f[10] = 11;
        f.extend_from_slice(&[
            0x23, 0x90, 0x03, 0x75, 0, 0x92, 0x12, 0x34, 0x56, 0x04, 0x86,
        ]);
    }
    f[1] = f.len() as u8;
    let c = crc16(&f);
    f.push((c >> 8) as u8);
    f.push(c as u8);
    f
}

/// The bits on the air of a frame: preamble, sync word, BCH words.
pub fn air_bits(frame: &[u8], inverted: bool) -> Vec<u8> {
    let mut bits = Vec::new();
    let inv = u8::from(inverted);
    let append = |bits: &mut Vec<u8>, v: u32, n: u32| {
        for k in (0..n).rev() {
            bits.push(((v >> k) & 1) as u8 ^ inv);
        }
    };
    for i in 0..160u32 {
        append(&mut bits, i & 1, 1);
    }
    append(&mut bits, SYNC, 32);
    for pair in frame.chunks(2) {
        let value = u32::from(pair[0]) << 8 | u32::from(pair.get(1).copied().unwrap_or(0));
        let rem = syndrome(value << 10);
        append(&mut bits, value << 10 | rem, 26);
    }
    bits
}
