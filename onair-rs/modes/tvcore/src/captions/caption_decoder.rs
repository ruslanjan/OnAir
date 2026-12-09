// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
/// One caption with its time span (seconds of the presentation clock).
use super::*;

impl CaptionDecoder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Caption data has been seen.
    pub fn any(&self) -> bool {
        self.pairs > 0 || self.pkts > 0
    }

    pub fn cc608_pairs(&self) -> u64 {
        self.pairs
    }

    pub fn cc708_packets(&self) -> u64 {
        self.pkts
    }

    /// All cues so far (bounded).
    pub fn cues(&self) -> &[Cue] {
        &self.cues
    }

    pub(super) fn emit(&mut self, text: &str, start: f64, end: f64, is708: bool) {
        let t = text.trim_end_matches([' ', '\n']).trim_start_matches(' ');
        if t.is_empty() {
            return;
        }
        let c = Cue {
            start,
            end,
            text: t.to_owned(),
        };
        if is708 {
            self.shown708.push(c.clone());
            if self.shown708.len() > MAX_CUES {
                self.shown708.remove(0);
            }
        } else {
            self.shown608.push((c.clone(), self.roll_end));
            if self.shown608.len() > MAX_CUES {
                self.shown608.remove(0);
            }
        }
        self.cues.push(c);
        if self.cues.len() > MAX_CUES {
            self.cues.remove(0);
        }
    }

    pub(super) fn flush_row(&mut self, t: f64) {
        if !self.cur.is_empty() && self.row_start >= 0.0 {
            let c = std::mem::take(&mut self.cur);
            self.emit(&c, self.row_start, t, false);
        }
        self.cur.clear();
        self.row_start = -1.0;
    }

    /// Close what is showing (the end of the stream).
    pub fn finish(&mut self) {
        let t = if self.disp_start >= 0.0 {
            self.disp_start + 3.0
        } else {
            0.0
        };
        if self.disp_start >= 0.0 && !self.disp.is_empty() {
            let d = std::mem::take(&mut self.disp);
            self.emit(&d, self.disp_start, t, false);
            self.disp_start = -1.0;
        }
        if !self.cur.is_empty() {
            self.flush_row(self.row_start + 3.0);
        }
        if !self.line708.is_empty() {
            let l = std::mem::take(&mut self.line708);
            self.emit(&l, self.line708_start, self.line708_start + 3.0, true);
        }
    }

    pub(super) fn target(&mut self, t: f64) -> &mut String {
        if self.mode == Mode::Pop {
            &mut self.nd
        } else {
            if self.cur.is_empty() {
                self.row_start = t;
            }
            &mut self.cur
        }
    }

    pub(super) fn pair608(&mut self, b1: u8, b2: u8, t: f64) {
        self.pairs += 1;
        if b1 == 0 && b2 == 0 {
            return;
        }
        if (b1, b2) == self.last && (0x10..=0x1F).contains(&b1) {
            self.last = (0, 0); // control codes are sent twice
            return;
        }
        self.last = if (0x10..=0x1F).contains(&b1) {
            (b1, b2)
        } else {
            (0, 0)
        };
        if b1 >= 0x20 {
            let to = self.target(t);
            push_bounded(to, map608(b1));
            if b2 >= 0x20 {
                push_bounded(to, map608(b2));
            }
            return;
        }
        if b1 & 0x08 != 0 {
            return; // channel 2
        }
        let c1 = b1 & 0xF7;
        if c1 == 0x11 && (0x30..=0x3F).contains(&b2) {
            let to = self.target(t);
            push_bounded(to, special608(b2));
            return;
        }
        if c1 == 0x14 {
            match b2 {
                0x20 => self.mode = Mode::Pop,
                0x25..=0x27 => {
                    self.roll_end = self.mode == Mode::Roll;
                    self.flush_row(t);
                    self.roll_end = false;
                    self.mode = Mode::Roll;
                }
                0x29 => {
                    self.flush_row(t);
                    self.mode = Mode::Paint;
                }
                0x2C => {
                    if self.disp_start >= 0.0 {
                        let d = std::mem::take(&mut self.disp);
                        self.emit(&d, self.disp_start, t, false);
                        self.disp_start = -1.0;
                    }
                    self.flush_row(t);
                }
                0x2D => {
                    if self.mode != Mode::Pop {
                        self.roll_end = true;
                        self.flush_row(t);
                        self.roll_end = false;
                    }
                }
                0x2E => self.nd.clear(),
                0x2F => {
                    if self.disp_start >= 0.0 {
                        let d = self.disp.clone();
                        self.emit(&d, self.disp_start, t, false);
                    }
                    self.disp = std::mem::take(&mut self.nd);
                    self.disp_start = t;
                    if self.mode == Mode::Roll {
                        self.mode = Mode::Pop;
                    }
                }
                0x21 => {
                    let to = if self.mode == Mode::Pop {
                        &mut self.nd
                    } else {
                        &mut self.cur
                    };
                    to.pop();
                }
                _ => {}
            }
            return;
        }
        // preamble address codes: a new position starts a new line
        if (0x10..=0x17).contains(&b1) && (0x40..=0x7F).contains(&b2) {
            let pop = self.mode == Mode::Pop;
            let to = if pop { &mut self.nd } else { &mut self.cur };
            if !to.is_empty() && !to.ends_with('\n') {
                to.push(if pop { '\n' } else { ' ' });
            }
        }
    }

    pub(super) fn text708(&mut self, c: char, t: f64) {
        if self.line708.is_empty() {
            self.line708_start = t;
        }
        push_bounded(&mut self.line708, c);
        self.text708 = true;
    }

    pub(super) fn end708(&mut self, t: f64) {
        if !self.line708.is_empty() {
            let l = std::mem::take(&mut self.line708);
            self.emit(&l, self.line708_start, t, true);
        }
    }

    pub(super) fn packet708(&mut self, p: &[u8], t: f64) {
        self.pkts += 1;
        let mut i = 1;
        while i < p.len() {
            let mut svc = (p[i] >> 5) as usize;
            let blk = (p[i] & 31) as usize;
            i += 1;
            if svc == 7 && blk > 0 && i < p.len() {
                svc = (p[i] & 63) as usize;
                i += 1;
            }
            if svc == 0 && blk == 0 {
                break;
            }
            let end = p.len().min(i + blk);
            if svc != 1 {
                i = end;
                continue;
            }
            let mut q = i;
            while q < end {
                let c = p[q];
                q += 1;
                match c {
                    0x10 => {
                        if q < end {
                            let e = p[q];
                            q += 1;
                            if (0x20..0x80).contains(&e) && e != 0x7F {
                                self.text708(' ', t);
                            }
                        }
                    }
                    0x18 => q += 2,
                    0x0D | 0x03 | 0x0C | 0x0E => self.end708(t),
                    0x08 => {
                        self.line708.pop();
                    }
                    0x11..=0x17 => q += 1,
                    0x19..=0x1F => q += 2,
                    0x00..=0x1F => {}
                    0x80..=0x9F => {
                        const ARGS: [usize; 32] = [
                            0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 0, 2, 3, 2, 0, 0, 0, 0, 4,
                            6, 6, 6, 6, 6, 6, 6, 6,
                        ];
                        q += ARGS[(c - 0x80) as usize];
                        if c == 0x89 || c >= 0x98 {
                            self.end708(t);
                        }
                    }
                    0x7F => self.text708('♪', t),
                    0x20..=0x7E => self.text708(c as char, t),
                    _ => self.text708(c as char, t),
                }
            }
            i = end;
        }
    }

    /// cc_data triplets (cc_valid / cc_type byte, two data bytes) of one picture presented at `t` seconds.
    pub fn feed(&mut self, cc: &[u8], t: f64) {
        for d in cc.chunks_exact(3) {
            if d[0] & 4 == 0 {
                continue;
            }
            match d[0] & 3 {
                0 => {
                    if parity_ok(d[1]) && parity_ok(d[2]) {
                        self.pair608(d[1] & 0x7F, d[2] & 0x7F, t);
                    }
                }
                1 => {}
                typ => {
                    if typ == 3 {
                        let code = (d[1] & 63) as usize;
                        self.pkt_need = if code == 0 { 127 } else { code * 2 - 1 };
                        self.pkt.clear();
                        self.pkt.extend_from_slice(&d[1..3]);
                    } else if !self.pkt.is_empty() {
                        self.pkt.extend_from_slice(&d[1..3]);
                    }
                    if !self.pkt.is_empty() && self.pkt.len() > self.pkt_need {
                        let p = std::mem::take(&mut self.pkt);
                        self.packet708(&p, t);
                    }
                }
            }
        }
    }

    /// What is on screen at time `t`: lines separated by '\n', empty when nothing shows. One format only: CEA-608
    /// once the stream has sent any, else 708.
    pub fn at(&self, t: f64) -> String {
        let use608 = !self.shown608.is_empty() || !self.disp.is_empty() || !self.cur.is_empty();
        if !use608 {
            for c in self.shown708.iter().rev() {
                if c.end < t - 30.0 {
                    break;
                }
                if c.start <= t && t < c.end {
                    return c.text.clone();
                }
            }
            return if self.line708_start >= 0.0 && self.line708_start <= t {
                self.line708.clone()
            } else {
                String::new()
            };
        }
        let cues = &self.shown608;
        let rolled_up = |k: usize| cues[k].1 && cues[k].0.end <= t && t - cues[k].0.end < 10.0;
        let above = |k: usize| -> Option<&Cue> {
            if k == 0 || !cues[k - 1].1 {
                return None;
            }
            let p = &cues[k - 1].0;
            (p.end <= cues[k].0.start && cues[k].0.start - p.end < 2.0).then_some(p)
        };
        if self.disp_start >= 0.0 && self.disp_start <= t && !self.disp.is_empty() {
            let mut newer = false;
            for c in cues.iter().rev() {
                if c.0.start < self.disp_start || newer {
                    break;
                }
                newer = c.0.start <= t;
            }
            if !newer {
                return self.disp.clone();
            }
        }
        let mut j = cues.len();
        for i in (0..cues.len()).rev() {
            if cues[i].0.end < t - 30.0 {
                break;
            }
            if cues[i].0.start <= t {
                j = i;
                break;
            }
        }
        let building = self.row_start >= 0.0 && self.row_start <= t && !self.cur.is_empty();
        if building && (j == cues.len() || cues[j].0.end <= self.row_start) {
            if j < cues.len() && rolled_up(j) && self.row_start - cues[j].0.end < 2.0 {
                return format!("{}\n{}", cues[j].0.text, self.cur);
            }
            return self.cur.clone();
        }
        if j == cues.len() {
            return String::new();
        }
        let c = &cues[j].0;
        if t < c.end || rolled_up(j) {
            return match above(j) {
                Some(p) => format!("{}\n{}", p.text, c.text),
                None => c.text.clone(),
            };
        }
        String::new()
    }
}
