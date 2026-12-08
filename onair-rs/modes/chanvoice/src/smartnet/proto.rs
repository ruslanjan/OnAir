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

    fn parse_one(&mut self, m: &mut Msg) {
        let a = self.pop();
        if self.chan(a.cmd) && a.group {
            Self::options(m, a.addr);
            m.kind = Kind::GroupUpdate;
            m.chan = a.cmd;
            m.freq_hz = self.hz(a.cmd);
            return;
        }
        if self.chan(a.cmd) && !a.group && (a.addr & 0xFF00) == 0x1F00 {
            m.kind = Kind::ControlChannel;
            m.chan = a.cmd;
            m.freq_hz = self.hz(a.cmd);
            m.data = a.addr & 0xFF;
            return;
        }
        match (a.cmd, a.group) {
            (0x2F8, false) => {
                m.kind = Kind::Idle;
                m.data = a.addr;
            }
            (0x300, true) => {
                m.kind = Kind::GroupBusy;
                Self::options(m, a.addr);
            }
            (0x303, true) => {
                m.kind = Kind::EmergencyBusy;
                Self::options(m, a.addr);
            }
            (0x308, _) => self.parse308(m, a),
            (0x321, _) => self.parse321(m, a),
            (0x324, false) => {
                m.kind = Kind::InterconnectReject;
                m.src = a.addr;
            }
            (0x32A, true) => {
                m.kind = Kind::AffiliationRequest;
                m.data = a.addr;
            }
            (0x32B, false) => {
                m.kind = Kind::SystemBeacon;
                m.system = a.addr;
            }
            (0x32C, false) => {
                m.kind = Kind::Roaming;
                m.src = a.addr;
            }
            (0x360..=0x39F, _) => {
                m.kind = Kind::Amss;
                m.site = a.cmd - 0x360 + 1;
                m.data = a.addr;
            }
            (0x3A0, true) => {
                m.kind = Kind::Diagnostic;
                m.opcode = (a.addr & 0xF000) >> 12;
                m.data = a.addr & 0xFFF;
            }
            (0x3BF | 0x3C0, _) => {
                m.kind = Kind::SystemStatus;
                m.opcode = (a.addr & 0xE000) >> 13;
                m.data = a.addr & 0x1FFF;
                if m.opcode == 1 {
                    m.type_ii = m.data & 0x1000 != 0;
                }
            }
            _ => {
                m.kind = Kind::Unknown;
                m.data = a.addr;
                m.opcode = a.cmd;
            }
        }
    }

    fn unknown(&mut self, m: &mut Msg, a: Osw, b: Osw) {
        self.q.push_front(b);
        m.kind = Kind::Unknown;
        m.opcode = a.cmd;
        m.data = a.addr;
        m.words = 1;
    }

    fn parse_extended(m: &mut Msg, a: Osw, b: Osw, hz: impl Fn(i32) -> f64) {
        m.words = 2;
        let o = a.addr & 7;
        if (b.addr & 0xFC00) == 0x2800 && b.group {
            m.kind = Kind::ControlChannel;
            m.system = a.addr;
            m.chan = b.addr & 0x3FF;
            m.freq_hz = hz(m.chan);
        } else if (b.addr & 0xFC00) == 0x6000 {
            m.kind = if b.group {
                Kind::AdjacentControl
            } else {
                Kind::AltControl
            };
            m.system = a.addr;
            m.chan = b.addr & 0x3FF;
            m.freq_hz = hz(m.chan);
        } else if b.group {
            if b.addr == 0x2021 && matches!(o, 3 | 4 | 5 | 7) {
                m.kind = Kind::PatchCancel;
            } else {
                m.kind = Kind::ExtendedFunction;
                m.opcode = b.addr;
            }
            Self::options(m, a.addr);
        } else {
            m.src = a.addr;
            m.group = false;
            match b.addr {
                0x261C => m.kind = Kind::Deaffiliation,
                0x26E0..=0x26E7 => {
                    m.kind = Kind::StatusAck;
                    m.data = b.addr & 7;
                }
                0x26E8 => m.kind = Kind::EmergencyAck,
                0x26F0..=0x26FF => {
                    m.kind = Kind::MessageAck;
                    m.data = b.addr & 0xF;
                }
                x if (x & 0xFC00) == 0x2C00 => {
                    m.kind = Kind::Denial;
                    m.opcode = x;
                }
                x => {
                    m.kind = Kind::ExtendedFunction;
                    m.opcode = x;
                }
            }
        }
    }

    fn parse308(&mut self, m: &mut Msg, a: Osw) {
        let b = self.pop();
        m.words = 2;
        if self.chan(b.cmd) && !b.group && (b.addr & 0xFF00) == 0x1F00 {
            m.kind = Kind::ControlChannel;
            m.system = a.addr;
            m.chan = b.cmd;
            m.freq_hz = self.hz(b.cmd);
            m.data = b.addr & 0xFF;
            return;
        }
        if self.chan(b.cmd) && b.group && b.addr != 0 && a.addr != 0 {
            Self::options(m, b.addr);
            m.kind = Kind::GroupGrant;
            m.src = a.addr;
            m.chan = b.cmd;
            m.freq_hz = self.hz(b.cmd);
            return;
        }
        if self.chan(b.cmd) && !b.group && b.addr != 0 && a.addr != 0 {
            m.kind = Kind::PrivateGrant;
            m.dst = a.addr;
            m.src = b.addr;
            m.group = false;
            m.chan = b.cmd;
            m.freq_hz = self.hz(b.cmd);
            return;
        }
        if self.chan(b.cmd) && !b.group && b.addr != 0 && a.addr == 0 {
            m.kind = Kind::InterconnectGrant;
            m.src = b.addr;
            m.group = false;
            m.chan = b.cmd;
            m.freq_hz = self.hz(b.cmd);
            return;
        }
        let c = self.front();
        match b.cmd {
            0x2F8 => {
                let cont = matches!(
                    c.cmd,
                    0x30A
                        | 0x30B
                        | 0x30D
                        | 0x310
                        | 0x311
                        | 0x317
                        | 0x318
                        | 0x319
                        | 0x31A
                        | 0x320
                        | 0x322
                        | 0x32E
                        | 0x340
                );
                m.kind = Kind::Idle;
                m.data = b.addr;
                if cont {
                    m.words = 1;
                    self.q.push_front(a);
                } else {
                    m.src = a.addr;
                }
            }
            0x300 if b.group => {
                Self::options(m, b.addr);
                m.kind = Kind::GroupBusy;
                m.src = a.addr;
            }
            0x302 if !b.group => {
                m.kind = Kind::PrivateBusy;
                m.src = a.addr;
                m.dst = b.addr;
                m.group = false;
            }
            0x303 if b.group => {
                Self::options(m, b.addr);
                m.kind = Kind::EmergencyBusy;
                m.src = a.addr;
                m.emergency = true;
            }
            0x308 => {
                if c.cmd == 0x2F8 {
                    let idle = self.pop();
                    m.kind = Kind::Idle;
                    m.src = a.addr;
                    m.data = idle.addr;
                    self.q.push_front(b);
                } else {
                    self.unknown(m, a, b);
                    m.words = 2;
                }
            }
            0x30A if !a.group && !b.group => {
                m.kind = Kind::Regroup;
                m.src = a.addr;
                Self::options(m, b.addr);
                m.encrypted = false;
            }
            0x30B => {
                if c.cmd == 0x2F8 && !c.group {
                    let idle = self.pop();
                    m.kind = Kind::Idle;
                    m.data = idle.addr;
                    m.words = 1;
                    self.q.push_front(b);
                    self.q.push_front(a);
                    return;
                }
                if b.group
                    && !c.group
                    && self.chan(c.cmd)
                    && (c.addr & 0xFF00) == 0x1F00
                    && (b.addr & 0xFC00) == 0x2800
                    && (b.addr & 0x3FF) == c.cmd
                {
                    self.pop();
                    m.kind = Kind::ControlChannel;
                    m.system = a.addr;
                    m.chan = c.cmd;
                    m.freq_hz = self.hz(c.cmd);
                    m.data = c.addr & 0xFF;
                    m.words = 3;
                    return;
                }
                let band = self.band;
                Self::parse_extended(m, a, b, |c| channel_hz(band, c));
            }
            0x30D if !a.group && !b.group => {
                m.src = a.addr;
                Self::options(m, b.addr);
                m.encrypted = false;
                let op = b.addr & 0xF;
                m.kind = if op < 8 {
                    Kind::StatusAck
                } else if op == 8 {
                    Kind::EmergencyAck
                } else {
                    Kind::Regroup
                };
                m.data = op;
            }
            0x310 if !a.group && !b.group => {
                m.kind = Kind::Affiliation;
                m.src = a.addr;
                Self::options(m, b.addr);
                m.encrypted = false;
            }
            0x311 if !a.group && !b.group => {
                m.kind = Kind::MessageAck;
                m.src = a.addr;
                Self::options(m, b.addr);
                m.encrypted = false;
                m.data = b.addr & 0xF;
            }
            0x315 | 0x317 if !a.group && !b.group => {
                m.kind = Kind::PrivateRing;
                m.dst = a.addr;
                m.src = b.addr;
                m.group = false;
                m.encrypted = b.cmd == 0x315;
            }
            0x318 if !a.group && !b.group => {
                m.kind = Kind::RingAck;
                m.dst = a.addr;
                m.src = b.addr;
                m.group = false;
            }
            0x319 if !a.group && !b.group => {
                m.kind = Kind::CallAlert;
                m.dst = a.addr;
                m.src = b.addr;
                m.group = false;
            }
            0x31A if !a.group && !b.group => {
                m.kind = Kind::CallAlertAck;
                m.dst = a.addr;
                m.src = b.addr;
                m.group = false;
            }
            0x31B if !a.group && !b.group => {
                m.kind = Kind::Roaming;
                m.src = a.addr;
                m.system = b.addr;
            }
            0x320 => {
                if c.cmd == 0x2F8 && !c.group {
                    self.pop();
                    m.kind = Kind::Idle;
                    m.data = c.addr;
                    m.words = 1;
                    self.q.push_front(b);
                    self.q.push_front(a);
                } else if c.cmd == 0x30B && (c.addr & 0xFC00) == 0x6000 {
                    self.pop();
                    m.kind = if c.group {
                        Kind::AdjacentSite
                    } else {
                        Kind::AltSite
                    };
                    m.system = a.addr;
                    m.site = ((b.addr & 0xFC00) >> 10) + 1;
                    m.band = (b.addr & 0x380) >> 7;
                    m.features = b.addr & 0x3F;
                    m.chan = c.addr & 0x3FF;
                    m.freq_hz = self.hz(m.chan);
                    m.words = 3;
                } else {
                    self.unknown(m, a, b);
                }
            }
            0x322 if a.group && b.group => {
                m.kind = Kind::DateTime;
                m.year = ((a.addr & 0xFE00) >> 9) + 2000;
                m.month = (a.addr & 0x1E0) >> 5;
                m.day = a.addr & 0x1F;
                m.hour = (b.addr & 0x1F00) >> 8;
                m.minute = b.addr & 0xFF;
            }
            0x32E if a.group && b.group => {
                m.kind = Kind::EmergencyPtt;
                m.src = a.addr;
                Self::options(m, b.addr);
                m.emergency = true;
                m.encrypted = false;
            }
            0x340 if a.group && b.group && matches!(a.addr & 7, 3 | 4 | 5 | 7) => {
                m.kind = Kind::Patch;
                Self::options(m, a.addr);
                m.dst = (b.addr & 0xFFF) << 4;
                m.data = a.addr & 0xF;
            }
            _ => self.unknown(m, a, b),
        }
    }

    fn parse321(&mut self, m: &mut Msg, a: Osw) {
        let b = self.pop();
        m.words = 2;
        if self.chan(b.cmd) && a.group && b.group && b.addr != 0 {
            Self::options(m, b.addr);
            m.kind = Kind::GroupGrant;
            m.src = a.addr;
            m.digital = true;
            m.chan = b.cmd;
            m.freq_hz = self.hz(b.cmd);
            return;
        }
        if self.chan(b.cmd) && !b.group && b.addr != 0 && a.addr != 0 {
            m.kind = Kind::PrivateGrant;
            m.dst = a.addr;
            m.src = b.addr;
            m.group = false;
            m.digital = true;
            m.encrypted = a.group;
            m.chan = b.cmd;
            m.freq_hz = self.hz(b.cmd);
            return;
        }
        if b.cmd == 0x2F8 {
            let c = self.front().cmd;
            m.kind = Kind::Idle;
            m.data = b.addr;
            if c != 0x317 && c != 0x318 {
                m.src = a.addr;
            } else {
                m.words = 1;
                self.q.push_front(a);
            }
            return;
        }
        if (b.cmd == 0x315 || b.cmd == 0x317) && !a.group && !b.group {
            m.kind = Kind::PrivateRing;
            m.dst = a.addr;
            m.src = b.addr;
            m.group = false;
            m.digital = true;
            m.encrypted = b.cmd == 0x315;
            return;
        }
        self.unknown(m, a, b);
    }
}

pub fn describe(m: &Msg) -> String {
    let mode = if m.digital { "digital" } else { "analog" };
    let enc = if m.encrypted { " encrypted" } else { "" };
    let em = if m.emergency { " EMERGENCY" } else { "" };
    let f = m.freq_hz / 1e6;
    match m.kind {
        Kind::Idle => "Idle".into(),
        Kind::GroupGrant => {
            format!(
                "Group grant, {mode}{enc}{em}: TG {} from {} on channel 0x{:03x} ({f:.4} MHz)",
                m.tg, m.src, m.chan
            )
        }
        Kind::GroupUpdate => format!(
            "Call update{enc}{em}: TG {} on channel 0x{:03x} ({f:.4} MHz)",
            m.tg, m.chan
        ),
        Kind::PrivateGrant => {
            format!(
                "Private call, {mode}{enc}: {} to {} on channel 0x{:03x} ({f:.4} MHz)",
                m.src, m.dst, m.chan
            )
        }
        Kind::InterconnectGrant => format!(
            "Interconnect call from {} on channel 0x{:03x} ({f:.4} MHz)",
            m.src, m.chan
        ),
        Kind::ControlChannel => {
            if m.system >= 0 {
                format!(
                    "System 0x{:04X}, control channel 0x{:03x} ({f:.4} MHz)",
                    m.system, m.chan
                )
            } else {
                format!("Control channel 0x{:03x} ({f:.4} MHz)", m.chan)
            }
        }
        Kind::AltControl => format!(
            "System 0x{:04X}, alternate control channel {f:.4} MHz",
            m.system
        ),
        Kind::AdjacentControl => format!(
            "System 0x{:04X}, adjacent control channel {f:.4} MHz",
            m.system
        ),
        Kind::AdjacentSite | Kind::AltSite => format!(
            "{}: system 0x{:04X} site {}, band {}, {}, control {f:.4} MHz",
            if m.kind == Kind::AdjacentSite {
                "Adjacent site"
            } else {
                "Site"
            },
            m.system,
            m.site,
            site_band_name(m.band),
            features_text(m.features)
        ),
        Kind::SystemStatus => {
            if m.opcode == 1 {
                format!("System status: Type {}", if m.type_ii { "II" } else { "I" })
            } else {
                format!("System status opcode {}, data 0x{:04x}", m.opcode, m.data)
            }
        }
        Kind::SystemBeacon => format!("System ID 0x{:04X} (Type II)", m.system),
        Kind::GroupBusy => format!("Busy, queued: TG {}", m.tg),
        Kind::EmergencyBusy => format!("Emergency busy, queued: TG {}", m.tg),
        Kind::PrivateBusy => format!("Private call busy: {} to {}", m.src, m.dst),
        Kind::Regroup => format!("Dynamic regroup: unit {} to TG {}", m.src, m.tg),
        Kind::Patch => {
            format!(
                "{}: TG {} includes TG {}",
                if m.multiselect {
                    "Multiselect"
                } else {
                    "Patch"
                },
                m.tg,
                m.dst
            )
        }
        Kind::PatchCancel => format!("Patch cancelled: TG {}", m.tg),
        Kind::Affiliation => format!("Affiliation: unit {} to TG {}", m.src, m.tg),
        Kind::Deaffiliation => format!("Deaffiliation: unit {}", m.src),
        Kind::EmergencyPtt => format!("Emergency PTT: unit {} on TG {}", m.src, m.tg),
        Kind::StatusAck => format!("Status {} from unit {}", m.data, m.src),
        Kind::EmergencyAck => format!("Emergency acknowledged: unit {}", m.src),
        Kind::MessageAck => format!("Message {} from unit {}", m.data, m.src),
        Kind::PrivateRing => format!("Private call ring{enc}: {} to {}", m.src, m.dst),
        Kind::RingAck => format!("Ring acknowledged: {} to {}", m.src, m.dst),
        Kind::CallAlert => format!("Call alert: {} to {}", m.src, m.dst),
        Kind::CallAlertAck => format!("Call alert acknowledged: {} to {}", m.src, m.dst),
        Kind::Denial => format!("Denied: unit {}, reason 0x{:04x}", m.src, m.opcode),
        Kind::DateTime => {
            format!(
                "Date and time: {:04}-{:02}-{:02} {:02}:{:02}",
                m.year, m.month, m.day, m.hour, m.minute
            )
        }
        Kind::Amss => format!("AMSS: site {}", m.site),
        Kind::Roaming => format!("Roaming: unit {}", m.src),
        Kind::InterconnectReject => format!("Interconnect rejected: unit {}", m.src),
        Kind::AffiliationRequest => "Affiliation request".into(),
        Kind::Diagnostic => format!("Diagnostic opcode {}, data 0x{:03x}", m.opcode, m.data),
        Kind::ExtendedFunction => format!("Extended function 0x{:04x}", m.opcode),
        Kind::Unknown => format!(
            "Unknown OSW: command 0x{:03x}, address 0x{:04x}{}",
            m.opcode,
            m.data,
            if m.after_bad {
                " (after a bad word)"
            } else {
                ""
            }
        ),
        Kind::None => String::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn osw_roundtrip_and_repair() {
        let o = Osw {
            addr: 0x1230,
            group: true,
            cmd: 0x10,
        };
        let mut b = encode_payload(&o);
        assert_eq!(decode_payload(&b), Some((o, 0)));
        b[19 * 2 + 3] ^= 1; // an information bit
        let r = decode_payload(&b);
        assert!(r.is_some_and(|(x, _)| x == o));
    }
}
