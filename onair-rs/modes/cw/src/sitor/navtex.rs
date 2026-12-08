// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! SITOR-B (FEC mode B) decoder (port of NavtexDecoder in core/src/marine/marine_navtex.cpp): the bit phase found from
//! valid 4-of-7 words, the phasing signals and the text repeated five places later; the DX / RX parity; time diversity
//! (both copies combined by soft decision); bit slips repaired; the characters as they come, and the NAVTEX messages
//! (ZCZC .. NNNN) put together.

use super::ccir476::{self as c, ALPHA, BETA, FIGS, LTRS, REP};
use std::collections::VecDeque;

const HOLD: u64 = 16;

#[derive(Debug, Clone, Copy, Default)]
struct Slot {
    code: u8,
    valid: bool,
    bit: [u8; 7],
    conf: [f32; 7],
    end_bit: u64,
}

/// A NAVTEX message.
#[derive(Debug, Clone, Default)]
pub struct NavtexMessage {
    pub header: String,
    pub text: String,
    pub complete: bool,
    pub errors: u32,
}

impl NavtexMessage {
    pub fn station(&self) -> char {
        self.header
            .chars()
            .next()
            .filter(|&c| c != '*')
            .unwrap_or('?')
    }
    pub fn subject(&self) -> char {
        self.header
            .chars()
            .nth(1)
            .filter(|&c| c != '*')
            .unwrap_or('?')
    }
}

pub fn subject_name(b2: char) -> &'static str {
    match b2 {
        'A' => "Navigational warning",
        'B' => "Meteorological warning",
        'C' => "Ice report",
        'D' => "Search and rescue information, piracy warning",
        'E' => "Meteorological forecast",
        'F' => "Pilot service message",
        'G' => "AIS message",
        'H' => "LORAN message",
        'I' => "Spare",
        'J' => "Satellite navigation system message",
        'K' => "Other electronic navaid message",
        'L' => "Navigational warning (additional to A)",
        'V' | 'W' | 'X' | 'Y' => "Special service",
        'Z' => "No messages on hand",
        _ => "Unknown",
    }
}

fn match_word(tail: &[u8], w: &[u8; 4]) -> bool {
    if tail.len() < 4 {
        return false;
    }
    let t = &tail[tail.len() - 4..];
    let ok = (0..4).filter(|&i| t[i] == w[i]).count();
    let star = (0..4).filter(|&i| t[i] != w[i] && t[i] == b'*').count();
    ok >= 3 && ok + star == 4
}

#[derive(Debug, Clone)]
pub struct FecDecoder {
    invert: bool,
    reg: [u8; 7],
    reg_conf: [f32; 7],
    bit_count: u64,
    valid_run: [i32; 7],
    hcode: [[u8; 32]; 7],
    hvalid: [[bool; 32]; 7],
    hconf: [[f32; 32]; 7],
    hpos: [usize; 7],
    locked: bool,
    lock_phase: usize,
    slots: VecDeque<Slot>,
    slot_base: u64,
    slot_next: u64,
    recent_mask: u32,
    evid: [i32; 2],
    parity: Option<usize>,
    next_dx: u64,
    figs: bool,
    pub chars_out: u64,
    pub valid_chars: u64,
    pub bad_chars: u64,
    since_char: u64,
    mstate: u8,
    tail: Vec<u8>,
    hdr: String,
    body: String,
    /// Characters since the last take (b'*' unreadable).
    pub chars: Vec<u8>,
    pub messages: Vec<NavtexMessage>,
}

impl FecDecoder {
    pub fn new(invert: bool) -> FecDecoder {
        FecDecoder {
            invert,
            reg: [0; 7],
            reg_conf: [0.0; 7],
            bit_count: 0,
            valid_run: [0; 7],
            hcode: [[0; 32]; 7],
            hvalid: [[false; 32]; 7],
            hconf: [[0.0; 32]; 7],
            hpos: [0; 7],
            locked: false,
            lock_phase: 0,
            slots: VecDeque::new(),
            slot_base: 0,
            slot_next: 0,
            recent_mask: 0,
            evid: [0; 2],
            parity: None,
            next_dx: 0,
            figs: false,
            chars_out: 0,
            valid_chars: 0,
            bad_chars: 0,
            since_char: 0,
            mstate: 0,
            tail: Vec::new(),
            hdr: String::new(),
            body: String::new(),
            chars: Vec::new(),
            messages: Vec::new(),
        }
    }

    pub fn locked(&self) -> bool {
        self.locked
    }

    pub fn push_bit(&mut self, soft: f32) {
        let soft = if soft.is_finite() { soft } else { 0.0 };
        let bit = (soft > 0.0) as u8 ^ self.invert as u8;
        let conf = soft.abs().min(1.0);
        self.reg.copy_within(1.., 0);
        self.reg_conf.copy_within(1.., 0);
        self.reg[6] = bit;
        self.reg_conf[6] = conf;
        self.bit_count += 1;
        let ph = (self.bit_count % 7) as usize;
        let code = (0..7).fold(0u8, |v, i| v | (self.reg[i] << i));
        let valid = self.bit_count >= 7 && c::valid(code);
        self.valid_run[ph] = if valid { self.valid_run[ph] + 1 } else { 0 };
        let hp = self.hpos[ph] & 31;
        self.hconf[ph][hp] = self.reg_conf.iter().sum::<f32>() / 7.0;
        self.hcode[ph][hp] = code;
        self.hvalid[ph][hp] = valid;
        self.hpos[ph] += 1;
        if !self.locked {
            self.since_char += 1;
            if self.since_char > 1500 {
                self.since_char = 0;
                self.flush();
            }
            if self.phase_good(ph) {
                self.locked = true;
                self.lock_phase = ph;
                self.slots.clear();
                self.slot_base = 0;
                self.slot_next = 0;
                self.recent_mask = 0;
                self.evid = [0; 2];
                self.parity = None;
                self.next_dx = 0;
                self.since_char = 0;
            }
            return;
        }
        if ph != self.lock_phase {
            // a bit slip: another place in the 7-bit cycle gives a long run of good words while ours does not
            let recent = self.recent_mask.count_ones();
            if recent >= 6
                && self.valid_run[ph] >= 9
                && self.phase_score(ph) >= self.phase_score(self.lock_phase) + 12
            {
                let m = self.valid_run[ph].min(24) as usize;
                for a in (0..m).rev() {
                    let hi = (self.hpos[ph] + 32 * 4 - 1 - a) & 31;
                    let mut ns = Slot {
                        code: self.hcode[ph][hi],
                        valid: self.hvalid[ph][hi],
                        end_bit: self.bit_count.saturating_sub(7 * a as u64),
                        ..Slot::default()
                    };
                    for i in 0..7 {
                        ns.bit[i] = (ns.code >> i) & 1;
                        ns.conf[i] = self.hconf[ph][hi];
                    }
                    let mut j: Option<usize> = None;
                    for i in (0..self.slots.len()).rev() {
                        if self.slots[i].end_bit >= ns.end_bit {
                            j = Some(i);
                        } else {
                            break;
                        }
                    }
                    match j {
                        Some(j) => {
                            if ns.valid {
                                self.slots[j] = ns;
                            }
                        }
                        None => {
                            self.slots.push_back(ns);
                            self.slot_next += 1;
                            if self.slots.len() > 256 {
                                self.slots.pop_front();
                                self.slot_base += 1;
                            }
                        }
                    }
                }
                self.lock_phase = ph;
                self.recent_mask = 0;
                self.evid = [0; 2];
            }
            return;
        }
        let mut s = Slot {
            code,
            valid,
            end_bit: self.bit_count,
            ..Slot::default()
        };
        s.bit = self.reg;
        s.conf = self.reg_conf;
        self.on_char(s);
    }

    fn at(&self, ph: usize, back: usize) -> (u8, bool) {
        let i = (self.hpos[ph] + 32 * 4 - 1 - back) & 31;
        (self.hcode[ph][i], self.hvalid[ph][i])
    }

    fn phase_score(&self, ph: usize) -> i32 {
        let ctrl = (0..16)
            .filter(|&j| {
                let (c, v) = self.at(ph, j);
                v && matches!(c, ALPHA | BETA | REP)
            })
            .count() as i32;
        let mtch = (0..20)
            .filter(|&j| {
                let (a, va) = self.at(ph, j);
                let (b, vb) = self.at(ph, j + 5);
                va && vb && a == b && !c::is_control(a)
            })
            .count() as i32;
        self.valid_run[ph] + 4 * ctrl + 4 * mtch
    }

    fn phase_good(&self, ph: usize) -> bool {
        let (mut ctrl, mut nvalid) = (0, 0);
        for j in 0..16 {
            let (c, v) = self.at(ph, j);
            if v {
                nvalid += 1;
            }
            if v && matches!(c, ALPHA | BETA | REP) {
                ctrl += 1;
            }
        }
        if self.hpos[ph] >= 16 && nvalid >= 14 && ctrl >= 12 {
            return true;
        }
        if self.valid_run[ph] < 16 {
            return false;
        }
        let mtch = (0..20)
            .filter(|&j| {
                let (a, va) = self.at(ph, j);
                let (b, vb) = self.at(ph, j + 5);
                va && vb && a == b && !c::is_control(a)
            })
            .count();
        mtch >= 6
    }

    fn on_char(&mut self, s: Slot) {
        self.slots.push_back(s);
        self.slot_next += 1;
        if self.slots.len() > 256 {
            self.slots.pop_front();
            self.slot_base += 1;
        }
        self.recent_mask = ((self.recent_mask << 1) | (!s.valid) as u32) & 0xFF_FFFF;
        if s.valid {
            self.valid_chars += 1;
        } else {
            self.bad_chars += 1;
        }
        let k = self.slot_next - 1;
        if k >= self.slot_base + 5 && s.valid && !c::is_control(s.code) {
            let a = self.slots[(k - 5 - self.slot_base) as usize];
            if a.valid && a.code == s.code {
                self.evid[((k - 5) & 1) as usize] += 1;
            }
        }
        match self.parity {
            None => {
                for p in 0..2 {
                    if self.evid[p] >= 3 && self.evid[p] > 3 * self.evid[1 - p] {
                        self.parity = Some(p);
                        self.next_dx = self.slot_base
                            + if (self.slot_base & 1) as usize == p {
                                0
                            } else {
                                1
                            };
                    }
                }
            }
            Some(p) => {
                if self.evid[1 - p] >= 4 && self.evid[p] == 0 {
                    let p = 1 - p;
                    self.parity = Some(p);
                    self.next_dx = self.next_dx.max(self.slot_base);
                    if (self.next_dx & 1) as usize != p {
                        self.next_dx += 1;
                    }
                }
            }
        }
        if self.parity.is_some() {
            self.process(false);
        }
        if self.recent_mask.count_ones() >= 14 {
            self.process(true);
            self.locked = false;
            self.since_char = 0;
            self.valid_run = [0; 7];
            self.hpos = [0; 7];
            self.hvalid = [[false; 32]; 7];
        }
    }

    fn combine(a: &Slot, b: &Slot) -> Option<u8> {
        if a.valid && b.valid && a.code == b.code {
            return Some(a.code);
        }
        let mut llr = [0f32; 7];
        let mut tot = 0.0;
        for i in 0..7 {
            llr[i] = if a.bit[i] == 1 { a.conf[i] } else { -a.conf[i] }
                + if b.bit[i] == 1 { b.conf[i] } else { -b.conf[i] };
            tot += llr[i].abs();
        }
        if tot <= 0.0 {
            return None;
        }
        let mut best = f32::MIN;
        let mut bc = 0;
        for code in (0u8..128).filter(|&c| c::valid(c)) {
            let m: f32 = (0..7)
                .map(|i| {
                    if (code >> i) & 1 == 1 {
                        llr[i]
                    } else {
                        -llr[i]
                    }
                })
                .sum();
            if m > best {
                best = m;
                bc = code;
            }
        }
        Some(bc)
    }

    fn process(&mut self, force: bool) {
        if self.parity.is_none() {
            return;
        }
        while self.next_dx < self.slot_next {
            if !force && self.next_dx + 5 + HOLD >= self.slot_next {
                break;
            }
            if self.next_dx < self.slot_base {
                self.next_dx += 2;
                continue;
            }
            let a = self.slots[(self.next_dx - self.slot_base) as usize];
            let b = if self.next_dx + 5 < self.slot_next {
                self.slots[(self.next_dx + 5 - self.slot_base) as usize]
            } else {
                Slot::default()
            };
            match Self::combine(&a, &b) {
                Some(code) => {
                    if code == LTRS {
                        self.figs = false;
                    } else if code == FIGS {
                        self.figs = true;
                    } else if !c::is_control(code) {
                        let ch = c::char_of(code, self.figs);
                        if ch != 0 {
                            self.emit(ch);
                        }
                    }
                }
                None => self.emit(b'*'),
            }
            self.next_dx += 2;
        }
    }

    fn emit(&mut self, ch: u8) {
        self.chars_out += 1;
        self.chars.push(ch);
        if self.chars.len() > 8192 {
            self.chars.drain(..4096);
        }
        self.tail.push(ch);
        if self.tail.len() > 4 {
            self.tail.remove(0);
        }
        if self.mstate != 0 && match_word(&self.tail, b"ZCZC") {
            self.finish(false);
            self.mstate = 1;
            self.hdr.clear();
            self.body.clear();
            self.tail.clear();
            return;
        }
        match self.mstate {
            0 => {
                if match_word(&self.tail, b"ZCZC") {
                    self.mstate = 1;
                    self.hdr.clear();
                    self.body.clear();
                    self.tail.clear();
                }
            }
            1 => {
                if self.hdr.is_empty() && matches!(ch, b' ' | b'\r' | b'\n') {
                    return;
                }
                if ch == b'\r' || ch == b'\n' {
                    if self.hdr.len() >= 4 {
                        self.mstate = 2;
                    }
                    return;
                }
                self.hdr.push(ch as char);
                if self.hdr.len() == 4 {
                    self.mstate = 2;
                }
            }
            _ => {
                if ch == b'\r' {
                    return;
                }
                self.body.push(ch as char);
                if match_word(&self.tail, b"NNNN") {
                    let l = self.body.len().saturating_sub(4);
                    self.body.truncate(l);
                    self.finish(true);
                } else if self.body.len() > 20_000 {
                    self.finish(false);
                }
            }
        }
    }

    fn finish(&mut self, complete: bool) {
        if self.mstate == 0 {
            return;
        }
        let had = self.mstate == 2 || !self.hdr.is_empty();
        self.mstate = 0;
        if !had {
            self.tail.clear();
            return;
        }
        let text = self
            .body
            .trim_matches(|c| c == '\n' || c == ' ')
            .to_string();
        let errors = (text.matches('*').count() + self.hdr.matches('*').count()) as u32;
        self.messages.push(NavtexMessage {
            header: std::mem::take(&mut self.hdr),
            text,
            complete,
            errors,
        });
        self.body.clear();
        self.tail.clear();
    }

    pub fn flush(&mut self) {
        self.process(true);
        if self.mstate != 0 {
            self.finish(false);
        }
    }
}
