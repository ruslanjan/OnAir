// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Layout, CRC, masks and message meanings follow OP25 (boatbod, GPL-3) and trunk-recorder (GPL-3),
// credited in THIRD_PARTY.md.

//! The message parser: one message from the OSW queue.

use super::*;

impl Parser {
    pub(super) fn parse_one(&mut self, m: &mut Msg) {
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

    pub(super) fn unknown(&mut self, m: &mut Msg, a: Osw, b: Osw) {
        self.q.push_front(b);
        m.kind = Kind::Unknown;
        m.opcode = a.cmd;
        m.data = a.addr;
        m.words = 1;
    }

    pub(super) fn parse_extended(m: &mut Msg, a: Osw, b: Osw, hz: impl Fn(i32) -> f64) {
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
}
