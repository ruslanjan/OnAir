// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl PesAssembler {
    /// Follow `pid`; `max` bounds one PES packet (a video access unit can be a few MB).
    pub fn new(pid: u16, max: usize) -> Self {
        PesAssembler {
            pid,
            buf: Vec::new(),
            active: false,
            need: 0,
            cc: -1,
            max: max.max(188),
            dropped: 0,
        }
    }

    pub fn pid(&self) -> u16 {
        self.pid
    }

    /// Forget the partial packet.
    pub fn reset(&mut self) {
        self.buf.clear();
        self.active = false;
        self.need = 0;
        self.cc = -1;
    }

    /// Data was lost: the partial packet is dropped.
    pub fn loss(&mut self) {
        if self.active {
            self.dropped += 1;
        }
        self.reset();
    }

    /// Feed one packet (others PIDs are ignored); `done` is called with every complete PES packet.
    pub fn push(&mut self, p: &[u8], mut done: impl FnMut(&[u8])) {
        if p.len() < TS_PACKET || p[0] != 0x47 || pid_of(p) != self.pid || p[1] & 0x80 != 0 {
            return;
        }
        let Some(off) = payload_offset(p) else { return };
        let pusi = p[1] & 0x40 != 0;
        let cc = (p[3] & 15) as i32;
        if self.cc >= 0 && !pusi {
            if cc == self.cc {
                return; // a duplicate packet
            }
            if cc != (self.cc + 1) & 15 && self.active {
                self.dropped += 1;
                self.buf.clear();
                self.active = false;
            }
        }
        self.cc = cc;
        if pusi {
            if self.active && !self.buf.is_empty() {
                done(&self.buf);
            }
            self.buf.clear();
            self.active = true;
            self.need = 0;
        }
        if !self.active {
            return;
        }
        if self.buf.len() + (TS_PACKET - off) > self.max {
            self.dropped += 1;
            self.buf.clear();
            self.active = false;
            return;
        }
        self.buf.extend_from_slice(&p[off..TS_PACKET]);
        if self.need == 0
            && self.buf.len() >= 6
            && self.buf[0] == 0
            && self.buf[1] == 0
            && self.buf[2] == 1
        {
            let l = ((self.buf[4] as usize) << 8) | self.buf[5] as usize;
            if l > 0 {
                self.need = l + 6;
            }
        }
        if self.need > 0 && self.buf.len() >= self.need {
            self.buf.truncate(self.need);
            done(&self.buf);
            self.buf.clear();
            self.active = false;
            self.need = 0;
        }
    }

    /// Hand out the packet being built (at the end of a stream, for a PES of unbounded length).
    pub fn flush(&mut self, mut done: impl FnMut(&[u8])) {
        if self.active && !self.buf.is_empty() {
            done(&self.buf);
        }
        self.buf.clear();
        self.active = false;
    }
}
