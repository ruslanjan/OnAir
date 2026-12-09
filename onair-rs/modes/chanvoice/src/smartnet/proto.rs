// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Motorola Type II (SmartNet, SmartZone) outbound control channel words, band plans and message layer (a port of
//! `smartnet_proto.cpp`).
//!
//! 3600 bit/s FSK; an OSW is 84 bits: the sync 0xAC, then 76 bits read column-wise (19 rows of 4) from 38 (information,
//! parity) pairs, parity[i] = information[i] ^ information[i - 1]. The 38 information bits are 27 data bits (16 address, 1
//! group flag, 10 command), 10 check bits and a flush bit. Layout, CRC, masks and message meanings follow OP25 (boatbod,
//! GPL-3) and trunk-recorder (GPL-3), credited in THIRD_PARTY.md; no Motorola document describes this publicly.

use std::collections::VecDeque;

pub const BAUD: f64 = 3600.0;
pub const FRAME_BITS: usize = 84;
pub const SYNC_BITS: usize = 8;
pub const PAYLOAD_BITS: usize = 76;
pub const SYNC: u32 = 0xAC;
const ADDR_MASK: i32 = 0xCC38;
const CMD_MASK: i32 = 0x0D5;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Osw {
    pub addr: i32,
    pub group: bool,
    pub cmd: i32,
}

pub fn crc(info: &[u8]) -> i32 {
    let (mut acc, mut op) = (0x0393i32, 0x036Ei32);
    for &b in info.iter().take(27) {
        op = if op & 1 == 1 {
            (op >> 1) ^ 0x0225
        } else {
            op >> 1
        };
        if b & 1 == 1 {
            acc ^= op;
        }
    }
    acc & 0x3FF
}

pub fn encode_payload(o: &Osw) -> [u8; PAYLOAD_BITS] {
    let a = (o.addr & 0xFFFF) ^ ADDR_MASK;
    let c = (o.cmd & 0x3FF) ^ CMD_MASK;
    let mut info = [0u8; 38];
    for j in 0..16 {
        info[j] = ((a >> (15 - j)) & 1) as u8;
    }
    info[16] = u8::from(!o.group);
    for j in 0..10 {
        info[17 + j] = ((c >> (9 - j)) & 1) as u8;
    }
    let k = crc(&info);
    for j in 0..10 {
        info[27 + j] = (((k >> (9 - j)) & 1) ^ 1) as u8;
    }
    let mut raw = [0u8; PAYLOAD_BITS];
    for i in 0..38 {
        raw[2 * i] = info[i];
        raw[2 * i + 1] = info[i] ^ if i > 0 { info[i - 1] } else { 0 };
    }
    let mut out = [0u8; PAYLOAD_BITS];
    for r in 0..19 {
        for l in 0..4 {
            out[r + l * 19] = raw[r * 4 + l];
        }
    }
    out
}

/// The OSW of 76 payload bits (None when the check bits fail) and the information bits the parity repaired.
pub fn decode_payload(bits: &[u8]) -> Option<(Osw, u32)> {
    if bits.len() < PAYLOAD_BITS {
        return None;
    }
    let mut raw = [0u8; PAYLOAD_BITS];
    for r in 0..19 {
        for l in 0..4 {
            raw[r * 4 + l] = bits[r + l * 19] & 1;
        }
    }
    let mut syn = [0u8; PAYLOAD_BITS];
    syn[1] = raw[1] ^ raw[0];
    for k in (2..PAYLOAD_BITS).step_by(2) {
        syn[k + 1] = raw[k + 1] ^ raw[k] ^ raw[k - 2];
    }
    let mut info = [0u8; 37];
    let mut fixed = 0;
    for k in 0..37 {
        if syn[2 * k + 1] != 0 && syn[2 * k + 3] != 0 {
            info[k] = raw[2 * k] ^ 1;
            fixed += 1;
        } else {
            info[k] = raw[2 * k];
        }
    }
    let given = (0..10).fold(0, |g, j| (g << 1) | i32::from((info[27 + j] ^ 1) & 1));
    if given != crc(&info) {
        return None;
    }
    let a = (0..16).fold(0, |v, j| (v << 1) | i32::from(info[j]));
    let c = (17..27).fold(0, |v, j| (v << 1) | i32::from(info[j]));
    Some((
        Osw {
            addr: a ^ ADDR_MASK,
            group: info[16] & 1 == 0,
            cmd: c ^ CMD_MASK,
        },
        fixed,
    ))
}

pub fn frame_bits(o: &Osw) -> Vec<u8> {
    let mut b: Vec<u8> = (0..SYNC_BITS)
        .map(|i| ((SYNC >> (SYNC_BITS - 1 - i)) & 1) as u8)
        .collect();
    b.extend_from_slice(&encode_payload(o));
    b
}

// ------------------------------------------------------------------------------------------------ band plans

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Band {
    Domestic800,
    Rebanded800,
    Splinter800,
    International800,
    InternationalSplinter800,
    Us900,
}

pub const BANDS: [(Band, &str); 6] = [
    (Band::Domestic800, "800 MHz domestic"),
    (Band::Rebanded800, "800 MHz rebanded"),
    (Band::Splinter800, "800 MHz domestic splinter"),
    (Band::International800, "800 MHz international"),
    (
        Band::InternationalSplinter800,
        "800 MHz international splinter",
    ),
    (Band::Us900, "900 MHz"),
];

pub fn channel_hz(b: Band, ch: i32) -> f64 {
    if ch < 0 {
        return 0.0;
    }
    let c = f64::from(ch);
    let upper = || -> f64 {
        if (0x2d0..=0x2f7).contains(&ch) {
            866.0e6 + 25000.0 * (c - f64::from(0x2d0))
        } else if (0x32f..=0x33f).contains(&ch) {
            867.0e6 + 25000.0 * (c - f64::from(0x32f))
        } else if (0x3c1..=0x3fe).contains(&ch) {
            867.425e6 + 25000.0 * (c - f64::from(0x3c1))
        } else if ch == 0x3be {
            868.975e6
        } else {
            0.0
        }
    };
    match b {
        Band::Domestic800 => {
            if ch <= 0x2cf {
                851.0125e6 + 25000.0 * c
            } else {
                upper()
            }
        }
        Band::Rebanded800 => {
            if ch <= 0x1b7 {
                851.0125e6 + 25000.0 * c
            } else if (0x1b8..=0x22f).contains(&ch) {
                851.025e6 + 25000.0 * (c - f64::from(0x1b8))
            } else {
                upper()
            }
        }
        Band::Splinter800 => {
            if ch <= 0x257 {
                851.0e6 + 25000.0 * c
            } else if (0x258..=0x2cf).contains(&ch) {
                866.0125e6 + 25000.0 * (c - f64::from(0x258))
            } else {
                upper()
            }
        }
        Band::International800 => {
            if ch <= 0x2f7 {
                851.0125e6 + 25000.0 * c
            } else {
                0.0
            }
        }
        Band::InternationalSplinter800 => {
            if ch <= 0x2f7 {
                851.0e6 + 25000.0 * c
            } else {
                0.0
            }
        }
        Band::Us900 => {
            if ch <= 0x1de {
                935.0125e6 + 12500.0 * c
            } else {
                0.0
            }
        }
    }
}

// ------------------------------------------------------------------------------------------------ messages

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Kind {
    #[default]
    None,
    Idle,
    GroupGrant,
    GroupUpdate,
    PrivateGrant,
    InterconnectGrant,
    ControlChannel,
    AltControl,
    AdjacentControl,
    AdjacentSite,
    AltSite,
    SystemStatus,
    SystemBeacon,
    GroupBusy,
    EmergencyBusy,
    PrivateBusy,
    Regroup,
    Patch,
    PatchCancel,
    Affiliation,
    Deaffiliation,
    EmergencyPtt,
    StatusAck,
    EmergencyAck,
    MessageAck,
    PrivateRing,
    RingAck,
    CallAlert,
    CallAlertAck,
    Denial,
    DateTime,
    Amss,
    Roaming,
    InterconnectReject,
    AffiliationRequest,
    Diagnostic,
    ExtendedFunction,
    Unknown,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Msg {
    pub kind: Kind,
    pub tg: i32,
    pub options: i32,
    pub src: i32,
    pub dst: i32,
    pub system: i32,
    pub site: i32,
    pub band: i32,
    pub features: i32,
    pub chan: i32,
    pub freq_hz: f64,
    pub digital: bool,
    pub group: bool,
    pub encrypted: bool,
    pub emergency: bool,
    pub patch: bool,
    pub multiselect: bool,
    pub type_ii: bool,
    pub opcode: i32,
    pub data: i32,
    pub year: i32,
    pub month: i32,
    pub day: i32,
    pub hour: i32,
    pub minute: i32,
    pub words: i32,
    pub after_bad: bool,
}

impl Default for Msg {
    fn default() -> Self {
        Msg {
            kind: Kind::None,
            tg: -1,
            options: 0,
            src: -1,
            dst: -1,
            system: -1,
            site: -1,
            band: -1,
            features: -1,
            chan: -1,
            freq_hz: 0.0,
            digital: false,
            group: true,
            encrypted: false,
            emergency: false,
            patch: false,
            multiselect: false,
            type_ii: true,
            opcode: -1,
            data: -1,
            year: 0,
            month: 0,
            day: 0,
            hour: 0,
            minute: 0,
            words: 1,
            after_bad: false,
        }
    }
}

pub fn site_band_name(b: i32) -> &'static str {
    match b {
        0 => "800 international splinter",
        1 => "800 international",
        2 => "800 domestic splinter",
        3 => "800 domestic",
        4 => "900",
        5 => "800 rebanded",
        7 => "OBT",
        _ => "?",
    }
}

pub fn features_text(f: i32) -> String {
    if f < 0 {
        return String::new();
    }
    let mut v: Vec<&str> = Vec::new();
    if f & 0x31 == 0 {
        v.push("failsoft");
    } else {
        if f & 0x20 != 0 {
            v.push("VOC");
        }
        v.push(if f & 0x10 != 0 {
            "wide area"
        } else {
            "site trunk"
        });
    }
    for (m, t) in [
        (0x08, "digital"),
        (0x04, "analog"),
        (0x02, "CVSD"),
        (0x01, "active"),
    ] {
        if f & m != 0 {
            v.push(t);
        }
    }
    v.join(", ")
}

const BAD_CMD: i32 = 0xFFE;
const NEED: usize = 5;

/// Reassembles the OSW stream into messages (a message spans up to three OSWs and a lone idle can sit inside one).
pub struct Parser {
    pub band: Band,
    q: VecDeque<Osw>,
}

impl Default for Parser {
    fn default() -> Self {
        Parser {
            band: Band::Domestic800,
            q: VecDeque::new(),
        }
    }
}

mod parse;

mod sys;

impl Parser {
    pub fn feed(&mut self, o: Osw) {
        if self.q.len() < 64 {
            self.q.push_back(o);
        }
    }
    pub fn bad(&mut self) {
        self.feed(Osw {
            cmd: BAD_CMD,
            ..Osw::default()
        });
    }
    pub fn clear(&mut self) {
        self.q.clear();
    }
    fn hz(&self, c: i32) -> f64 {
        channel_hz(self.band, c)
    }
    fn chan(&self, c: i32) -> bool {
        self.hz(c) > 0.0
    }
    fn pop(&mut self) -> Osw {
        self.q.pop_front().unwrap_or_default()
    }
    fn front(&self) -> Osw {
        self.q.front().copied().unwrap_or_default()
    }
    fn options(m: &mut Msg, addr: i32) {
        m.tg = addr & 0xFFF0;
        m.options = addr & 0xF;
        m.encrypted = addr & 8 != 0;
        let o = addr & 7;
        m.emergency = o == 2 || o == 4 || o == 5;
        m.patch = o == 3 || o == 4;
        m.multiselect = o == 5 || o == 7;
    }

    /// The next whole message, once enough words are queued.
    pub fn next_msg(&mut self) -> Option<Msg> {
        if self.q.len() < NEED {
            return None;
        }
        let mut after_bad = false;
        while self.q.front().is_some_and(|o| o.cmd == BAD_CMD) {
            self.q.pop_front();
            after_bad = true;
        }
        if self.q.len() < NEED {
            if after_bad {
                self.q.push_front(Osw {
                    cmd: BAD_CMD,
                    ..Osw::default()
                });
            }
            return None;
        }
        let mut m = Msg {
            after_bad,
            ..Msg::default()
        };
        self.parse_one(&mut m);
        Some(m)
    }
}

mod describe;
pub use describe::*;

#[cfg(test)]
mod tests;
