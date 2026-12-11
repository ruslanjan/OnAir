// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A lossless JPEG 2000 codestream writer for the test signals (port of `j2k::encodeLossless` in core/src/image/j2k.cpp, written
//! from ISO 15444-1): one tile, one component, reversible 5/3 with `levels` decomposition levels, 64 x 64 code-blocks, one
//! layer, LRCP. The MQ coder (Annex C), the bit-plane coding passes (Annex D), tag trees and packet headers (Annex B).

mod encode_lossless;
mod t1;

pub use encode_lossless::*;

const QE: [(u16, u8, u8, u8); 47] = [
    (0x5601, 1, 1, 1),
    (0x3401, 2, 6, 0),
    (0x1801, 3, 9, 0),
    (0x0AC1, 4, 12, 0),
    (0x0521, 5, 29, 0),
    (0x0221, 38, 33, 0),
    (0x5601, 7, 6, 1),
    (0x5401, 8, 14, 0),
    (0x4801, 9, 14, 0),
    (0x3801, 10, 14, 0),
    (0x3001, 11, 17, 0),
    (0x2401, 12, 18, 0),
    (0x1C01, 13, 20, 0),
    (0x1601, 29, 21, 0),
    (0x5601, 15, 14, 1),
    (0x5401, 16, 14, 0),
    (0x5101, 17, 15, 0),
    (0x4801, 18, 16, 0),
    (0x3801, 19, 17, 0),
    (0x3401, 20, 18, 0),
    (0x3001, 21, 19, 0),
    (0x2801, 22, 19, 0),
    (0x2401, 23, 20, 0),
    (0x2201, 24, 21, 0),
    (0x1C01, 25, 22, 0),
    (0x1801, 26, 23, 0),
    (0x1601, 27, 24, 0),
    (0x1401, 28, 25, 0),
    (0x1201, 29, 26, 0),
    (0x1101, 30, 27, 0),
    (0x0AC1, 31, 28, 0),
    (0x09C1, 32, 29, 0),
    (0x08A1, 33, 30, 0),
    (0x0521, 34, 31, 0),
    (0x0441, 35, 32, 0),
    (0x02A1, 36, 33, 0),
    (0x0221, 37, 34, 0),
    (0x0141, 38, 35, 0),
    (0x0111, 39, 36, 0),
    (0x0085, 40, 37, 0),
    (0x0049, 41, 38, 0),
    (0x0025, 42, 39, 0),
    (0x0015, 43, 40, 0),
    (0x0009, 44, 41, 0),
    (0x0005, 45, 42, 0),
    (0x0001, 45, 43, 0),
    (0x5601, 46, 46, 0),
];

struct MqEnc {
    out: Vec<u8>,
    bp: usize,
    a: u32,
    c: u32,
    ct: i32,
    st: [u8; 19],
    mps: [u8; 19],
}

#[derive(Default)]
struct BitWriter {
    out: Vec<u8>,
    cur: u32,
    nbits: u32,
    limit: u32,
}

#[derive(Clone)]
struct TagNode {
    value: i32,
    low: i32,
    parent: i32,
    known: bool,
}

struct TagEnc {
    n: Vec<TagNode>,
}

/// The bit-plane coder (encoder side): flags bit0 significant, bit1 negative, bit2 refined, bit3 visited.
struct T1<'a> {
    mq: MqEnc,
    src: &'a [i32],
    w: usize,
    h: usize,
    s: usize,
    fl: Vec<u8>,
    orient: u8,
}

struct Sb {
    orient: u8,
    w: usize,
    h: usize,
    v: Vec<i32>,
}
