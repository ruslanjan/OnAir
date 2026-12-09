// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// LZHUF (B2 framing) for Winlink. Ported from the OnAir C++ `core/src/winlink/lzhuf.cpp`, which is ported from wl2k-go lzhuf
// (Copyright 2016 Martin Hebnes Pedersen LA5NTA, MIT licence), a port of lzhuf.c of JNOS 2 (LZSS by Haruhiko Okumura, adaptive Huffman
// coding by Haruyasu Yoshizaki, edited by Kenji Rikitake; "use, distribute, and modify this program freely"). The order of tree updates
// follows wl2k-go so that the output matches it byte for byte.
//
// Parts ported from wl2k-go (https://github.com/la5nta/wl2k-go), under this notice:
//
// The MIT License (MIT)
// Copyright (c) 2014-2017 Martin Hebnes Pedersen (LA5NTA)
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the
// "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish,
// distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to
// the following conditions:
// The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
// MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
// CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
// SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

//! LZHUF compression, as Winlink B2 uses it.
//!
//! The B2 form is: CRC-16 (XMODEM, low byte first), then the length (4 bytes, little endian), then the LZHUF bits.

mod codec;
mod tree;

pub use codec::{compress, decompress};
pub use tree::b2_crc16;
use tree::{crc_tab, d_tables};

const N: usize = 2048;
const F: usize = 60;
const THRESHOLD: usize = 2;
const NIL: usize = N;
const NUM_CHAR: usize = 256 - THRESHOLD + F;
const T: usize = NUM_CHAR * 2 - 1;
const R: usize = T - 1;
const MAX_FREQ: u32 = 0x8000;

/// The largest output that [`decompress`] accepts by default.
pub const DEFAULT_MAX_LEN: usize = 64 << 20;

const P_CODE: [u8; 64] = [
    0x00, 0x20, 0x30, 0x40, 0x50, 0x58, 0x60, 0x68, 0x70, 0x78, 0x80, 0x88, 0x90, 0x94, 0x98, 0x9C,
    0xA0, 0xA4, 0xA8, 0xAC, 0xB0, 0xB4, 0xB8, 0xBC, 0xC0, 0xC2, 0xC4, 0xC6, 0xC8, 0xCA, 0xCC, 0xCE,
    0xD0, 0xD2, 0xD4, 0xD6, 0xD8, 0xDA, 0xDC, 0xDE, 0xE0, 0xE2, 0xE4, 0xE6, 0xE8, 0xEA, 0xEC, 0xEE,
    0xF0, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE, 0xFF,
];
const P_LEN: [u8; 64] = [
    3, 4, 4, 4, 5, 5, 5, 5, 5, 5, 5, 5, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 7, 7, 7, 7, 7, 7, 7, 7,
    7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
];

static CRC_TAB: [u16; 256] = crc_tab();

struct Tree {
    freq: Vec<u32>,
    prnt: Vec<usize>,
    son: Vec<usize>,
    dad: Vec<usize>,
    lson: Vec<usize>,
    rson: Vec<usize>,
    text: Vec<u8>,
    match_length: usize,
    match_position: usize,
}

struct Encoder {
    z: Tree,
    out: Vec<u8>,
    putbuf: u32,
    putlen: u32,
    len: usize,
    r: usize,
    s: usize,
    last_match_length: isize,
    pre_filled: bool,
}

struct BitReader<'a> {
    d: &'a [u8],
    pos: usize,
    acc: u64,
    bits: u32,
    eof: bool,
}

#[cfg(test)]
mod tests;
