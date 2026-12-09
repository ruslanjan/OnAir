// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The binary range coder.

// ---------------------------------------------------------------- range coder
#[derive(Clone, Copy)]
pub(super) struct Prob {
    pub(super) a: u16,
    pub(super) b: u16,
}

impl Default for Prob {
    fn default() -> Self {
        Prob { a: 16384, b: 16384 }
    }
}

impl Prob {
    pub(super) fn p(&self) -> u32 {
        ((u32::from(self.a) + u32::from(self.b)) >> 1).clamp(48, 32720)
    }
    pub(super) fn upd(&mut self, bit: u32) {
        if bit != 0 {
            self.a -= self.a >> 4;
            self.b -= self.b >> 7;
        } else {
            self.a += (32768 - self.a) >> 4;
            self.b += (32768 - self.b) >> 7;
        }
    }
}

pub(super) trait Coder {
    const DEC: bool;
    fn code(&mut self, pr: &mut Prob, bit: u32) -> u32;
    fn stopped(&self) -> bool;
}

pub(super) struct Enc {
    pub(super) low: u64,
    pub(super) range: u32,
    pub(super) cache: u8,
    pub(super) cache_size: u64,
    pub(super) out: Vec<u8>,
    pub(super) max_bytes: usize,
    pub(super) stopped: bool,
    pub(super) decisions: u32,
}

impl Enc {
    pub(super) fn new(max_bytes: usize) -> Self {
        Enc {
            low: 0,
            range: 0xFFFF_FFFF,
            cache: 0,
            cache_size: 1,
            out: Vec::new(),
            max_bytes,
            stopped: false,
            decisions: 0,
        }
    }
    pub(super) fn shift_low(&mut self) {
        if (self.low as u32) < 0xFF00_0000 || (self.low >> 32) != 0 {
            let carry = (self.low >> 32) as u8;
            let mut temp = self.cache;
            loop {
                self.out.push(temp.wrapping_add(carry));
                temp = 0xFF;
                self.cache_size -= 1;
                if self.cache_size == 0 {
                    break;
                }
            }
            self.cache = ((self.low >> 24) & 0xFF) as u8;
        }
        self.cache_size += 1;
        self.low = (self.low & 0x00FF_FFFF) << 8;
    }
    pub(super) fn finish(mut self) -> Vec<u8> {
        for _ in 0..5 {
            self.shift_low();
        }
        let mut r: Vec<u8> = self.out.get(1..).unwrap_or(&[]).to_vec();
        while r.last() == Some(&0) {
            r.pop();
        }
        r.truncate(self.max_bytes);
        r
    }
}

impl Coder for Enc {
    const DEC: bool = false;
    fn code(&mut self, pr: &mut Prob, bit: u32) -> u32 {
        if self.stopped {
            return bit;
        }
        if self.out.len() as u64 + self.cache_size + 8 > self.max_bytes as u64 + 1 {
            self.stopped = true;
            return bit;
        }
        let bound = (self.range >> 15) * pr.p();
        if bit == 0 {
            self.range = bound;
        } else {
            self.low += u64::from(bound);
            self.range -= bound;
        }
        pr.upd(bit);
        while self.range < (1 << 24) {
            self.range <<= 8;
            self.shift_low();
        }
        self.decisions += 1;
        bit
    }
    fn stopped(&self) -> bool {
        self.stopped
    }
}

pub(super) struct Dec<'a> {
    pub(super) d: &'a [u8],
    pub(super) pos: usize,
    pub(super) range: u32,
    pub(super) cd: u32,
    pub(super) stopped: bool,
    pub(super) decisions: u32,
    pub(super) limit: u32,
}

impl<'a> Dec<'a> {
    pub(super) fn new(d: &'a [u8], limit: u32) -> Self {
        let mut s = Dec {
            d,
            pos: 0,
            range: 0xFFFF_FFFF,
            cd: 0,
            stopped: false,
            decisions: 0,
            limit,
        };
        for _ in 0..4 {
            s.cd = (s.cd << 8) | s.next();
        }
        s
    }
    pub(super) fn next(&mut self) -> u32 {
        self.pos += 1;
        self.d.get(self.pos - 1).map_or(0, |&v| u32::from(v))
    }
}

impl Coder for Dec<'_> {
    const DEC: bool = true;
    fn code(&mut self, pr: &mut Prob, _bit: u32) -> u32 {
        if self.stopped {
            return 0;
        }
        if self.decisions >= self.limit {
            self.stopped = true;
            return 0;
        }
        while self.range < (1 << 24) {
            self.range <<= 8;
            self.cd = (self.cd << 8) | self.next();
        }
        if self.pos > self.d.len() {
            self.stopped = true;
            return 0;
        }
        let bound = (self.range >> 15) * pr.p();
        let bit = if self.cd < bound {
            self.range = bound;
            0
        } else {
            self.cd -= bound;
            self.range -= bound;
            1
        };
        pr.upd(bit);
        self.decisions += 1;
        bit
    }
    fn stopped(&self) -> bool {
        self.stopped
    }
}
