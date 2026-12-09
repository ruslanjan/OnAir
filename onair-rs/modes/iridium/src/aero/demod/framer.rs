// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// the 32 bits of the arm that holds bit `first` of a 64-bit window (bit 63 = oldest)
pub(super) fn arm_word(w: u64, first: u32) -> u32 {
    let mut r = 0u32;
    for i in (0..32).rev() {
        r = (r << 1) | ((w >> (2 * i + first)) & 1) as u32;
    }
    r
}

impl Fir {
    pub(super) fn new(h: Vec<f32>) -> Fir {
        let n = h.len();
        Fir {
            h,
            line: vec![C::new(0.0, 0.0); 2 * n],
            pos: 0,
        }
    }
    pub(super) fn clear(&mut self) {
        self.line.iter_mut().for_each(|v| *v = C::new(0.0, 0.0));
        self.pos = 0;
    }
    pub(super) fn len(&self) -> usize {
        self.h.len()
    }
    pub(super) fn push(&mut self, x: C) {
        let l = self.h.len();
        if l == 0 {
            return;
        }
        self.line[self.pos] = x;
        self.line[self.pos + l] = x;
        self.pos = if self.pos + 1 == l { 0 } else { self.pos + 1 };
    }
    pub(super) fn out(&self) -> C {
        let l = self.h.len();
        let d = &self.line[self.pos..self.pos + l];
        let (mut re, mut im) = (0f32, 0f32);
        for k in 0..l {
            let h = self.h[l - 1 - k];
            re += h * d[k].re;
            im += h * d[k].im;
        }
        C::new(re, im)
    }
}

pub(super) fn oqpsk_rate(r: u32) -> bool {
    r == 10500 || r == 8400
}

pub(super) fn rrc_alpha(r: u32) -> f64 {
    if r == 8400 { 0.6 } else { 1.0 }
}

impl Framer {
    pub fn new(rate: u32) -> Framer {
        let fmt = frame_format(rate).unwrap_or(frame_format(600).unwrap_or(FrameFormat {
            bit_rate: 600,
            uw_bits: 32,
            header_bits: 16,
            skip_bits: 0,
            coded_bits: 1152,
            cols: 6,
            blocks: 3,
        }));
        Framer {
            fmt,
            dec: FrameDecoder::new(fmt),
            hist: vec![0.0; HIST],
            idx: 0,
            hard: 0,
            st: FState::Search,
            frame_start: 0,
            next_uw_end: 0,
            from_search: false,
            inv: [false; 2],
            last_uw_err: 0,
            misses: 0,
            bad_frames: 0,
            dcd: 0,
            frames: 0,
            uw_misses: 0,
            uw_bit_errors: 0,
            false_syncs: 0,
            coded: vec![0.0; fmt.coded_bits],
        }
    }
    pub fn reset(&mut self) {
        *self = Framer::new(self.fmt.bit_rate);
    }
    pub fn synced(&self) -> bool {
        self.st != FState::Search
    }
    pub fn data_lock(&self) -> bool {
        self.synced() && self.dcd > 2
    }
    pub(super) fn at(&self, i: u64) -> f32 {
        self.hist[(i as usize) & (HIST - 1)]
    }
    pub(super) fn need(&self) -> u64 {
        (self.fmt.header_bits + self.fmt.skip_bits + self.fmt.coded_bits) as u64
    }
    pub(super) fn uw_errors(&self, end: u64) -> (i32, [bool; 2]) {
        let mut w = 0u64;
        for k in (0..self.fmt.uw_bits as u64).rev() {
            w = (w << 1) | (self.at(end.wrapping_sub(k)) > 0.0) as u64;
        }
        self.uw_errors_word(w, end)
    }
    pub(super) fn uw_errors_word(&self, w: u64, end: u64) -> (i32, [bool; 2]) {
        if !self.fmt.oqpsk() {
            let e = ((w as u32) ^ UW).count_ones() as i32;
            let i = e > 16;
            return (if i { 32 - e } else { e }, [i, i]);
        }
        let eb = (arm_word(w, 0) ^ UW).count_ones() as i32;
        let ea = (arm_word(w, 1) ^ UW).count_ones() as i32;
        let (ib, ia) = (eb > 16, ea > 16);
        let mut inv = [false; 2];
        inv[(end & 1) as usize] = ib;
        inv[((end + 1) & 1) as usize] = ia;
        let e = (if ia { 32 - ea } else { ea }).max(if ib { 32 - eb } else { eb });
        (e, inv)
    }

    /// One channel bit, positive = 1. A completed frame comes back.
    pub fn push(&mut self, s: f32) -> Option<FrameEvent> {
        let s = if s.is_finite() { s } else { 0.0 };
        self.hist[(self.idx as usize) & (HIST - 1)] = s;
        self.hard = (self.hard << 1) | (s > 0.0) as u64;
        let cur = self.idx;
        self.idx += 1;
        if self.st == FState::Search {
            if self.try_sync(cur) {
                self.dec.reset();
            }
            return None;
        }
        if self.st == FState::Expect {
            if cur < self.next_uw_end + 1 {
                return None;
            }
            let mut best = 99;
            let mut bi = [false; 2];
            let mut best_end = self.next_uw_end;
            for d in [-1i64, 0, 1] {
                let end = (self.next_uw_end as i64 + d) as u64;
                let (e, inv) = self.uw_errors(end);
                if e < best || (e == best && d == 0) {
                    best = e;
                    best_end = end;
                    bi = inv;
                }
            }
            if best <= 7 {
                self.inv = bi;
                self.last_uw_err = best;
                self.uw_bit_errors += best as u64;
                self.frame_start = best_end + 1;
                self.misses = 0;
            } else {
                self.last_uw_err = -1;
                self.uw_misses += 1;
                self.frame_start = self.next_uw_end + 1;
                self.misses += 1;
                if self.misses > 3 {
                    self.st = FState::Search;
                    return None;
                }
            }
            self.from_search = false;
            self.st = FState::Collect;
        }
        if self.last_uw_err < 0 && cur + 1 > self.frame_start && self.try_sync(cur) {
            return None;
        }
        if cur + 1 < self.frame_start + self.need() {
            return None;
        }
        self.frame()
    }

    pub(super) fn try_sync(&mut self, cur: u64) -> bool {
        if cur + 1 < self.fmt.uw_bits as u64 {
            return false;
        }
        let w = if self.fmt.oqpsk() {
            self.hard
        } else {
            self.hard & 0xffff_ffff
        };
        let (e, inv) = self.uw_errors_word(w, cur);
        if e > 3 {
            return false;
        }
        self.inv = inv;
        self.last_uw_err = e;
        self.frame_start = cur + 1;
        self.from_search = true;
        self.misses = 0;
        self.st = FState::Collect;
        true
    }

    pub(super) fn frame(&mut self) -> Option<FrameEvent> {
        let bit_at = |me: &Framer, i: u64| {
            let v = me.at(i);
            if me.inv[(i & 1) as usize] { -v } else { v }
        };
        let mut header = 0u16;
        let mut p = self.frame_start;
        for _ in 0..self.fmt.header_bits {
            header = (header << 1) | (bit_at(self, p) > 0.0) as u16;
            p += 1;
        }
        p += self.fmt.skip_bits as u64;
        for k in 0..self.fmt.coded_bits {
            self.coded[k] = bit_at(self, p);
            p += 1;
        }
        let df = self.dec.decode(&self.coded, header);
        let format_id = header >> 12;
        if self.from_search && format_id != 1 && df.sus_ok == 0 {
            self.false_syncs += 1;
            self.st = FState::Search;
            return None;
        }
        for _ in 0..df.sus_ok {
            self.dcd = (self.dcd + 2).min(12);
        }
        for _ in 0..df.sus_bad {
            self.dcd = (self.dcd - 3).max(0);
        }
        self.bad_frames = if df.sus_ok > 0 {
            0
        } else {
            self.bad_frames + 1
        };
        self.frames += 1;
        let ev = FrameEvent {
            bit_rate: self.fmt.bit_rate,
            header,
            bytes: df.bytes,
            sus_ok: df.sus_ok,
            sus_bad: df.sus_bad,
            uw_errors: self.last_uw_err,
            channel_ber: df.channel_ber,
            ebn0_db: 0.0,
            freq_hz: 0.0,
            bit_index: self.frame_start,
        };
        self.next_uw_end = self.frame_start + self.need() - 1 + self.fmt.uw_bits as u64;
        self.st = if self.bad_frames >= 4 {
            FState::Search
        } else {
            FState::Expect
        };
        Some(ev)
    }
}
