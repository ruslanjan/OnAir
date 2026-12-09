// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! JPEG 2000 (ISO/IEC 15444-1) for the xRIT pictures of GK-2A and FengYun-4.
//!
//! Decoding uses the `hayro-jpeg2000` crate (pure safe Rust, Apache-2.0 OR MIT, built without its SIMD
//! feature, so no `unsafe` anywhere). The C++ app decodes GK-2A with its own decoder
//! (core/src/image/j2k.cpp) and FY-4 with OpenJPEG; both are replaced by the crate here.
//!
//! The test encoder is a port of `encodeLossless` in core/src/image/j2k.cpp (written from the standard):
//! one tile, one component, reversible 5/3, 64 x 64 code-blocks, one layer, LRCP. The test signals of
//! GK-2A and FY-4 send their pictures with it.

mod encode_lossless;
mod t1;

pub use encode_lossless::*;
pub use t1::*;

/// A decoded component: `width` x `height` samples, unsigned, at `precision` bits.
#[derive(Clone, Debug, Default)]
pub struct Picture {
    pub width: usize,
    pub height: usize,
    pub precision: u32,
    pub pix: Vec<u16>,
}

/// Largest picture decoded (pixels).
const MAX_PIXELS: u64 = 64 * 1000 * 1000;

// ------------------------------------------------------------------------------------------ encoder

/// Probability estimation table of the MQ coder (Annex C).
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

/// The bit-plane coder of one code-block (Annex D), encoding direction.
struct T1<'a> {
    mq: MqEnc,
    src: &'a [i32],
    w: usize,
    h: usize,
    s: usize,
    /// bit 0 significant, bit 1 negative, bit 2 refined, bit 3 visited
    fl: Vec<u8>,
    orient: u8,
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
    parent: Option<usize>,
    known: bool,
}

struct TagEnc {
    n: Vec<TagNode>,
}

struct Sb {
    orient: u8,
    w: usize,
    h: usize,
    v: Vec<i32>,
}

#[cfg(test)]
mod tests;
