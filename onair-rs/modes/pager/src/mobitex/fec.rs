// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MOBITEX building blocks (after core/src/mobitex/mobitex_fec.cpp): Hamming(12,8) as MOBITEX sends it, the 240-bit block interleaver and
//! CRC-16 X.25.

const FEC8: [u8; 4] = [0xEC, 0xD3, 0xBA, 0x75];
const FEC12: [u16; 4] = [0xEC8, 0xD34, 0xBA2, 0x751];

fn par(v: u32) -> u16 {
    (v.count_ones() & 1) as u16
}

/// The 8 data bits in bits 11..4 of the 12-bit word, the 4 parity bits in bits 3..0.
pub fn encode12(m: u8) -> u16 {
    let mut fec = 0u16;
    for (i, &f) in FEC8.iter().enumerate() {
        fec |= par(u32::from(m & f)) << (3 - i);
    }
    (u16::from(m) << 4) | fec
}

fn syndrome(cw: u16) -> u16 {
    let mut s = 0u16;
    for (i, &f) in FEC12.iter().enumerate() {
        s |= par(u32::from(cw & f)) << (3 - i);
    }
    s
}

/// The data byte and 0 (no error), 1 (one bit corrected) or 2 (uncorrectable: the raw data bits).
pub fn decode12(cw: u16) -> (u8, u8) {
    let cw = cw & 0xFFF;
    let syn = syndrome(cw);
    if syn == 0 {
        return ((cw >> 4) as u8, 0);
    }
    for pos in 0..12 {
        if syndrome(1 << pos) == syn {
            return (((cw ^ (1 << pos)) >> 4) as u8, 1);
        }
    }
    ((cw >> 4) as u8, 2)
}

/// Transmit bit `i` of a block is sent at position `interleave_index(i)` (a 12 x 20 transpose).
pub fn interleave_index(i: usize) -> usize {
    (i % 12) * 20 + i / 12
}

/// CRC-16 X.25 (reflected 0x1021, start 0xFFFF, final XOR 0xFFFF).
pub fn crc16_x25(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in d {
        c ^= u16::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    c ^ 0xFFFF
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn hamming_corrects_one_bit() {
        for m in 0..=255u8 {
            let w = encode12(m);
            assert_eq!(decode12(w), (m, 0));
            for b in 0..12 {
                assert_eq!(decode12(w ^ (1 << b)), (m, 1));
            }
        }
    }
    #[test]
    fn crc_check_value() {
        assert_eq!(crc16_x25(b"123456789"), 0x906E);
    }
    #[test]
    fn interleaver_is_a_permutation() {
        let mut seen = [false; 240];
        for i in 0..240 {
            seen[interleave_index(i)] = true;
        }
        assert!(seen.iter().all(|&s| s));
    }
}
