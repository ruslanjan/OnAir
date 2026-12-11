// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Jt6mDecoder {
    pub fn new(fs: f64) -> Self {
        Jt6mDecoder {
            fs,
            buf: Vec::new(),
            base: 0,
            frame_to: -1.0,
            offset: 0.0,
            pend: Vec::new(),
            out: Vec::new(),
            last: None,
        }
    }
    pub fn reset(&mut self) {
        *self = Jt6mDecoder::new(self.fs);
    }
    pub fn take(&mut self) -> Vec<Ping> {
        std::mem::take(&mut self.out)
    }
    pub fn feed(&mut self, x: &[f32]) {
        self.buf.extend_from_slice(x);
        self.analyse(false);
    }
    /// Decodes what is buffered (end of a recording).
    pub fn flush(&mut self) {
        self.analyse(true);
    }

    pub(super) fn close_pings(&mut self, all: bool) {
        let last_good = self.pend.iter().rposition(|f| f.good);
        let Some(lg) = last_good else {
            if self.pend.len() > 8 {
                let n = self.pend.len() - 4;
                self.pend.drain(..n);
            }
            return;
        };
        let (Some(back), Some(front)) = (self.pend.last(), self.pend.first()) else {
            return;
        };
        if !all
            && back.start_sec - self.pend[lg].start_sec < 3.5 * FRAME_SEC
            && back.start_sec - front.start_sec < 10.0
        {
            return;
        }
        for mut p in group_pings(&self.pend, FRAME_SEC) {
            p.freq_offset_hz = self.offset;
            self.out.push(p);
        }
        self.pend.clear();
    }

    pub(super) fn analyse(&mut self, flush: bool) {
        let fs = self.fs;
        let win = (6.0 * fs) as usize;
        let step = (3.0 * fs) as usize;
        while self.buf.len() >= win || (flush && !self.buf.is_empty()) {
            let n = win.min(self.buf.len());
            let fin = flush && self.buf.len() <= win;
            let t0 = self.base as f64 / fs;
            let lo = if self.base == 0 { 0.0 } else { 1.5 };
            let hi = if fin { 1e9 } else { 4.5 };
            let res = if n > (0.7 * fs) as usize {
                decode_block(&self.buf[..n], fs, 200.0)
            } else {
                None
            };
            if let Some(b) = res {
                self.offset = b.freq_offset_hz;
                for f in &b.frames {
                    if f.start_sec < lo || f.start_sec >= hi {
                        continue;
                    }
                    let mut f = f.clone();
                    f.start_sec += t0;
                    if f.start_sec < self.frame_to {
                        continue;
                    }
                    self.frame_to = f.start_sec + 0.5 * FRAME_SEC;
                    self.pend.push(f);
                    self.close_pings(false);
                }
                if !b.averaged.is_empty() {
                    self.last = Some(b);
                }
            } else {
                self.close_pings(true);
            }
            if fin {
                self.base += self.buf.len() as u64;
                self.buf.clear();
                break;
            }
            self.buf.drain(..step.min(self.buf.len()));
            self.base += step as u64;
        }
        if flush {
            self.close_pings(true);
        }
    }
}
