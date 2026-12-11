// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The variable length codes of ISO/IEC 13818-2 annex B that the encoder uses: macroblock address increment
//! (table B.1), DC size (B.12, B.13) and the DCT coefficients (B.14, its 47 shortest codes; any other run and level
//! goes out as an escape code, which the standard allows for every pair).
use super::bits::BitWriter;

/// Zigzag scan (figure 7-2): position in the scan -> index in the block (row * 8 + column).
pub const ZIGZAG: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20,
    13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59,
    52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

/// The default intra quantiser matrix (clause 6.3.11), in block order.
pub const INTRA_MATRIX: [u8; 64] = [
    8, 16, 19, 22, 26, 27, 29, 34, 16, 16, 22, 24, 27, 29, 34, 37, 19, 22, 26, 27, 29, 34, 34, 38,
    22, 22, 26, 27, 29, 34, 37, 40, 22, 26, 27, 29, 32, 35, 40, 48, 26, 27, 29, 32, 35, 40, 48, 58,
    26, 27, 29, 34, 38, 46, 56, 69, 27, 29, 35, 38, 46, 56, 69, 83,
];

/// macroblock_address_increment (table B.1).
pub fn put_increment(w: &mut BitWriter, mut n: u32) {
    while n > 33 {
        w.put(0b000_0000_1000, 11); // macroblock_escape
        n -= 33;
    }
    match n {
        1 => w.put(1, 1),
        2 | 3 => w.put(5 - n, 3),
        4 | 5 => w.put(7 - n, 4),
        6 | 7 => w.put(9 - n, 5),
        8 | 9 => w.put(15 - n, 7),
        10..=15 => w.put(21 - n, 8),
        16..=21 => w.put(39 - n, 10),
        _ => w.put(57 - n, 11),
    }
}

/// dct_dc_size and dct_dc_differential (tables B.12 and B.13, clause 7.2.1).
pub fn put_dc(w: &mut BitWriter, luma: bool, diff: i32) {
    const LUMA: [(u32, u32); 12] = [
        (0b100, 3),
        (0b00, 2),
        (0b01, 2),
        (0b101, 3),
        (0b110, 3),
        (0b1110, 4),
        (0b11110, 5),
        (0b111110, 6),
        (0b1111110, 7),
        (0b11111110, 8),
        (0b111111110, 9),
        (0b111111111, 9),
    ];
    const CHROMA: [(u32, u32); 12] = [
        (0b00, 2),
        (0b01, 2),
        (0b10, 2),
        (0b110, 3),
        (0b1110, 4),
        (0b11110, 5),
        (0b111110, 6),
        (0b1111110, 7),
        (0b11111110, 8),
        (0b111111110, 9),
        (0b1111111110, 10),
        (0b1111111111, 10),
    ];
    let size = 32 - diff.unsigned_abs().leading_zeros();
    let (code, len) = if luma {
        LUMA[size as usize]
    } else {
        CHROMA[size as usize]
    };
    w.put(code, len);
    if size > 0 {
        let v = if diff > 0 {
            diff
        } else {
            diff + (1 << size) - 1
        };
        w.put(v as u32, size);
    }
}

/// (run, level, code, length without the sign bit) of table B.14.
const AC: [(u8, u8, u16, u8); 47] = [
    (0, 1, 0b11, 2),
    (1, 1, 0b011, 3),
    (0, 2, 0b0100, 4),
    (2, 1, 0b0101, 4),
    (0, 3, 0b00101, 5),
    (3, 1, 0b00111, 5),
    (4, 1, 0b00110, 5),
    (1, 2, 0b000110, 6),
    (5, 1, 0b000111, 6),
    (6, 1, 0b000101, 6),
    (7, 1, 0b000100, 6),
    (0, 4, 0b0000110, 7),
    (2, 2, 0b0000100, 7),
    (8, 1, 0b0000111, 7),
    (9, 1, 0b0000101, 7),
    (0, 5, 0b00100110, 8),
    (0, 6, 0b00100001, 8),
    (1, 3, 0b00100101, 8),
    (3, 2, 0b00100100, 8),
    (10, 1, 0b00100111, 8),
    (11, 1, 0b00100011, 8),
    (12, 1, 0b00100010, 8),
    (13, 1, 0b00100000, 8),
    (0, 7, 0b0000001010, 10),
    (1, 4, 0b0000001100, 10),
    (2, 3, 0b0000001011, 10),
    (4, 2, 0b0000001111, 10),
    (5, 2, 0b0000001001, 10),
    (14, 1, 0b0000001110, 10),
    (15, 1, 0b0000001101, 10),
    (16, 1, 0b0000001000, 10),
    (0, 8, 0b000000011101, 12),
    (0, 9, 0b000000011000, 12),
    (0, 10, 0b000000010011, 12),
    (0, 11, 0b000000010000, 12),
    (1, 5, 0b000000011011, 12),
    (2, 4, 0b000000010100, 12),
    (3, 3, 0b000000011100, 12),
    (4, 3, 0b000000010010, 12),
    (6, 2, 0b000000011110, 12),
    (7, 2, 0b000000010101, 12),
    (8, 2, 0b000000010001, 12),
    (17, 1, 0b000000011111, 12),
    (18, 1, 0b000000011010, 12),
    (19, 1, 0b000000011001, 12),
    (20, 1, 0b000000010111, 12),
    (21, 1, 0b000000010110, 12),
];

/// [run][level - 1] -> (code, length), length 0 = no short code.
type AcLut = [[(u16, u8); 11]; 22];

const fn ac_lut() -> AcLut {
    let mut t = [[(0u16, 0u8); 11]; 22];
    let mut i = 0;
    while i < AC.len() {
        let (run, level, code, len) = AC[i];
        t[run as usize][level as usize - 1] = (code, len);
        i += 1;
    }
    t
}

static AC_LUT: AcLut = ac_lut();

/// A coefficient of an intra block after the DC: `run` zeros and then `level` (not 0, -2047..=2047). With
/// `escape_only` every pair is an escape code (for the tests of the table).
#[inline]
pub fn put_ac(w: &mut BitWriter, run: u32, level: i32, escape_only: bool) {
    let a = level.unsigned_abs();
    if !escape_only && run < 22 && a <= 11 {
        let (code, len) = AC_LUT[run as usize][a as usize - 1];
        if len > 0 {
            w.put(((code as u32) << 1) | (level < 0) as u32, len as u32 + 1);
            return;
        }
    }
    w.put(0b000001, 6);
    w.put(run, 6);
    w.put(level as u32 & 0xFFF, 12);
}

/// How many pairs of table B.14 have a short code here.
#[cfg(test)]
pub fn short_codes() -> usize {
    AC.len()
}
