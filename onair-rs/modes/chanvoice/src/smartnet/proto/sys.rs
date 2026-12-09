// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Layout, CRC, masks and message meanings follow OP25 (boatbod, GPL-3) and trunk-recorder (GPL-3),
// credited in THIRD_PARTY.md.

//! The message parser: OSW pairs and triples of command 0x308 and 0x321.

use super::*;

impl Parser {
    pub(super) fn parse308(&mut self, m: &mut Msg, a: Osw) {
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

    pub(super) fn parse321(&mut self, m: &mut Msg, a: Osw) {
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
