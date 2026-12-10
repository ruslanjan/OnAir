// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A bit writer, most significant bit first.

#[derive(Default)]
pub struct BitWriter {
    pub buf: Vec<u8>,
    acc: u64,
    n: u32,
}

impl BitWriter {
    pub fn with_capacity(bytes: usize) -> Self {
        BitWriter {
            buf: Vec::with_capacity(bytes),
            acc: 0,
            n: 0,
        }
    }

    /// The lowest `bits` bits of `val` (at most 32).
    #[inline]
    pub fn put(&mut self, val: u32, bits: u32) {
        debug_assert!(bits <= 32);
        self.acc = (self.acc << bits) | (val as u64 & ((1u64 << bits) - 1));
        self.n += bits;
        while self.n >= 8 {
            self.n -= 8;
            self.buf.push((self.acc >> self.n) as u8);
        }
    }

    /// Zero bits up to the next byte.
    pub fn align(&mut self) {
        if self.n > 0 {
            self.put(0, 8 - self.n);
        }
    }

    /// 00 00 01 `code`, byte aligned.
    pub fn start_code(&mut self, code: u8) {
        self.align();
        self.buf.extend_from_slice(&[0, 0, 1, code]);
    }
}
