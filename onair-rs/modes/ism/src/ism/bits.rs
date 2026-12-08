// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The bit buffer and the check functions the device decoders share.
//!
//! Written from rtl_433 (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>): `src/bitbuffer.c` (rows of bits, search,
//! extract, Manchester and differential Manchester decoding, repeated rows) and `src/bit_util.c` (CRC-4, CRC-8, CRC-16, LFSR
//! digests). Port of core/src/ism/ism_internal.h and the bit_util part of ism_proto.cpp.

/// Most rows a buffer keeps (rtl_433's BITBUF_ROWS).
pub const MAX_ROWS: usize = 50;
/// Most bits a row keeps.
pub const MAX_BITS: usize = 4096;

/// Rows of bits, most significant bit first in each byte, as rtl_433's bitbuffer.
#[derive(Clone, Debug)]
pub struct Bits {
    pub bb: Vec<Vec<u8>>,
    pub n: Vec<usize>,
}

impl Default for Bits {
    fn default() -> Self {
        Bits {
            bb: vec![Vec::new()],
            n: vec![0],
        }
    }
}

impl Bits {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn rows(&self) -> usize {
        self.bb.len()
    }
    pub fn clear(&mut self) {
        self.bb.clear();
        self.bb.push(Vec::new());
        self.n.clear();
        self.n.push(0);
    }
    pub fn has_data(&self) -> bool {
        self.n[0] > 0 || self.rows() > 1
    }
    pub fn add_bit(&mut self, b: bool) {
        let last = self.n.len() - 1;
        let k = self.n[last];
        if k >= MAX_BITS {
            return;
        }
        let r = &mut self.bb[last];
        if (k >> 3) >= r.len() {
            r.push(0);
        }
        if b {
            r[k >> 3] |= 0x80 >> (k & 7);
        }
        self.n[last] = k + 1;
    }
    /// As bitbuffer_add_row: empty rows count.
    pub fn add_row(&mut self) {
        if self.rows() < MAX_ROWS {
            self.bb.push(Vec::new());
            self.n.push(0);
        } else {
            let last = self.n.len() - 1;
            self.bb[last].clear();
            self.n[last] = 0;
        }
    }
    pub fn add_sync(&mut self) {
        if *self.n.last().unwrap_or(&0) > 0 {
            self.add_row();
        }
    }
    /// The bit at `pos` of `row` (0 outside the row).
    pub fn bit(&self, row: usize, pos: usize) -> u8 {
        if row >= self.rows() || pos >= self.n[row] {
            return 0;
        }
        (self.bb[row][pos >> 3] >> (7 - (pos & 7))) & 1
    }
    pub fn byte_at(&self, row: usize, i: usize) -> u8 {
        if row < self.rows() {
            self.bb[row].get(i).copied().unwrap_or(0)
        } else {
            0
        }
    }
    /// A copy of the row padded with zeros to at least 64 bytes, as rtl_433's fixed rows.
    pub fn row(&self, r: usize) -> Vec<u8> {
        let mut v = if r < self.rows() {
            self.bb[r].clone()
        } else {
            Vec::new()
        };
        if v.len() < 64 {
            v.resize(64, 0);
        }
        v
    }
    pub fn len(&self, r: usize) -> usize {
        self.n.get(r).copied().unwrap_or(0)
    }
    pub fn invert(&mut self) {
        for r in 0..self.rows() {
            let n = self.n[r];
            if n == 0 {
                continue;
            }
            let last_col = (n - 1) / 8;
            let last_bits = (n - 1) % 8 + 1;
            let row = &mut self.bb[r];
            for c in 0..=last_col.min(row.len().saturating_sub(1)) {
                row[c] = !row[c];
            }
            if last_col < row.len() {
                row[last_col] ^= 0xFFu8.checked_shr(last_bits as u32).unwrap_or(0);
            }
        }
    }
    /// bitbuffer_search: the position of the pattern (`plen` bits of `pat`) in the row from `start`, or the row length.
    pub fn search(&self, r: usize, start: usize, pat: &[u8], plen: usize) -> usize {
        let len = self.len(r);
        let plen = plen.min(pat.len() * 8);
        if plen == 0 {
            return len;
        }
        let (mut ipos, mut ppos) = (start, 0usize);
        while ipos < len && ppos < plen {
            if self.bit(r, ipos) == (pat[ppos >> 3] >> (7 - (ppos & 7))) & 1 {
                ppos += 1;
                ipos += 1;
                if ppos == plen {
                    return ipos - plen;
                }
            } else {
                ipos -= ppos;
                ipos += 1;
                ppos = 0;
            }
        }
        len
    }
    /// `nbits` bits from `pos` into `out` (cleared first), most significant bit first.
    pub fn extract(&self, r: usize, pos: usize, out: &mut [u8], nbits: usize) {
        let nbytes = nbits.div_ceil(8).min(out.len());
        for v in out.iter_mut().take(nbytes) {
            *v = 0;
        }
        for i in 0..nbits.min(out.len() * 8) {
            if self.bit(r, pos + i) != 0 {
                out[i >> 3] |= 0x80 >> (i & 7);
            }
        }
    }
    /// How many rows hold the same bits as row `r`.
    pub fn repeats(&self, r: usize) -> usize {
        let mut c = 0;
        for j in 0..self.rows() {
            if self.n[j] != self.n[r] {
                continue;
            }
            let nb = self.n[r].div_ceil(8);
            if (0..nb).all(|i| self.byte_at(j, i) == self.byte_at(r, i)) {
                c += 1;
            }
        }
        c
    }
    /// The first row of at least `min_bits` that is repeated `min_repeats` times.
    pub fn find_repeated_row(&self, min_repeats: usize, min_bits: usize) -> Option<usize> {
        (0..self.rows()).find(|&i| self.n[i] >= min_bits && self.repeats(i) >= min_repeats)
    }
    /// One row of these bits (for tests and the generator).
    pub fn from_bits(bits: &[u8]) -> Bits {
        let mut b = Bits::new();
        for &x in bits {
            b.add_bit(x != 0);
        }
        b
    }
}

/// bitbuffer_manchester_decode: pairs 01 -> 1, 10 -> 0 (the second bit), stops at the first pair without a transition.
/// Returns the input position where it stopped.
pub fn manchester(inp: &Bits, row: usize, start: usize, out: &mut Bits, max: usize) -> usize {
    let mut len = inp.len(row);
    if max > 0 && len > start + max * 2 {
        len = start + max * 2;
    }
    let mut ipos = start;
    while ipos < len {
        let b1 = inp.bit(row, ipos);
        let b2 = inp.bit(row, ipos + 1);
        ipos += 2;
        if b1 == b2 {
            break;
        }
        out.add_bit(b2 != 0);
    }
    ipos
}

/// bitbuffer_differential_manchester_decode.
pub fn diff_manchester(inp: &Bits, row: usize, start: usize, out: &mut Bits, max: usize) -> usize {
    let mut len = inp.len(row);
    if max > 0 && len > start + max * 2 {
        len = start + max * 2;
    }
    let mut ipos = start;
    let mut b2 = 0;
    // the first symbol: a transition at the start
    while ipos < len {
        let b1 = inp.bit(row, ipos);
        b2 = inp.bit(row, ipos + 1);
        ipos += 2;
        let b3 = inp.bit(row, ipos);
        if b1 != b2 {
            if b2 != b3 {
                out.add_bit(false);
            } else {
                b2 = b1;
                ipos -= 1;
                break;
            }
        } else {
            b2 = 1 - b1;
            ipos -= 2;
            break;
        }
    }
    while ipos < len {
        let b1 = inp.bit(row, ipos);
        ipos += 1;
        if b1 == b2 {
            break;
        }
        b2 = inp.bit(row, ipos);
        ipos += 1;
        out.add_bit(b1 == b2);
    }
    ipos
}

// ---------------------------------------------------------------- bit_util.c

pub fn crc8(m: &[u8], poly: u8, init: u8) -> u8 {
    let mut r = init;
    for &b in m {
        r ^= b;
        for _ in 0..8 {
            r = if r & 0x80 != 0 {
                (r << 1) ^ poly
            } else {
                r << 1
            };
        }
    }
    r
}

/// crc4 of bit_util.c: the remainder in the low nibble of the result.
pub fn crc4(m: &[u8], poly: u8, init: u8) -> u8 {
    let mut rem = (init as u32) << 4;
    let p = (poly as u32) << 4;
    for &b in m {
        rem ^= b as u32;
        for _ in 0..8 {
            rem = if rem & 0x80 != 0 {
                ((rem << 1) ^ p) & 0xff
            } else {
                (rem << 1) & 0xff
            };
        }
    }
    ((rem >> 4) & 0x0f) as u8
}

pub fn crc16(m: &[u8], poly: u16, init: u16) -> u16 {
    let mut r = init;
    for &b in m {
        r ^= (b as u16) << 8;
        for _ in 0..8 {
            r = if r & 0x8000 != 0 {
                (r << 1) ^ poly
            } else {
                r << 1
            };
        }
    }
    r
}

pub fn lfsr_digest8(m: &[u8], poly: u8, mut key: u8) -> u8 {
    let mut sum = 0u8;
    for &b in m {
        for i in (0..8).rev() {
            if (b >> i) & 1 != 0 {
                sum ^= key;
            }
            key = if key & 1 != 0 {
                (key >> 1) ^ poly
            } else {
                key >> 1
            };
        }
    }
    sum
}

pub fn lfsr_digest8_reflect(m: &[u8], poly: u8, mut key: u8) -> u8 {
    let mut sum = 0u8;
    for &b in m.iter().rev() {
        for i in 0..8 {
            if (b >> i) & 1 != 0 {
                sum ^= key;
            }
            key = if key & 0x80 != 0 {
                (key << 1) ^ poly
            } else {
                key << 1
            };
        }
    }
    sum
}

pub fn lfsr_digest16(m: &[u8], poly: u16, mut key: u16) -> u16 {
    let mut sum = 0u16;
    for &b in m {
        for i in (0..8).rev() {
            if (b >> i) & 1 != 0 {
                sum ^= key;
            }
            key = if key & 1 != 0 {
                (key >> 1) ^ poly
            } else {
                key >> 1
            };
        }
    }
    sum
}

pub fn add_bytes(m: &[u8]) -> u32 {
    m.iter().map(|&b| b as u32).sum()
}

pub fn xor_bytes(m: &[u8]) -> u8 {
    m.iter().fold(0, |a, &b| a ^ b)
}

pub fn parity8(b: u8) -> u8 {
    (b.count_ones() & 1) as u8
}

pub fn parity_bytes(m: &[u8]) -> u8 {
    m.iter().fold(0, |a, &b| a ^ parity8(b))
}

/// Swap the bit order inside each nibble.
pub fn reflect4(x: u8) -> u8 {
    let x = ((x & 0xCC) >> 2) | ((x & 0x33) << 2);
    ((x & 0xAA) >> 1) | ((x & 0x55) << 1)
}

pub fn reverse8(x: u8) -> u8 {
    x.reverse_bits()
}

pub fn bcd(x: u8) -> i32 {
    (x >> 4) as i32 * 10 + (x & 0xf) as i32
}

pub fn hex_lower(v: u64, digits: usize) -> String {
    format!("{v:0digits$x}")
}

pub fn hex_upper(v: u64, digits: usize) -> String {
    format!("{v:0digits$X}")
}

pub fn bytes_hex(p: &[u8]) -> String {
    p.iter().map(|b| format!("{b:02X}")).collect()
}
