// SPDX-License-Identifier: GPL-3.0-or-later
//! The block code and the data entity group of AMSS (ETSI TS 102 386).
//! Port of the code functions of `core/src/amss/amss.cpp`.

/// Offset word d(x) of block 1 (table 3 of the standard).
pub const OFFSET_BLOCK1: u16 = 0x2D5;
/// Offset word d(x) of block 2.
pub const OFFSET_BLOCK2: u16 = 0x5AB;

/// g(x) = x^11 + x^8 + x^6 + 1.
const G: u32 = 0x941;
const MASK36: u64 = (1 << 36) - 1;

/// CRC-16 of the SDC (x^16 + x^12 + x^5 + 1, register starts all ones; the
/// transmitter sends it inverted).
pub fn crc16_sdc(d: &[u8]) -> u16 {
    let mut r: u16 = 0xFFFF;
    for &b in d {
        r ^= u16::from(b) << 8;
        for _ in 0..8 {
            r = if r & 0x8000 != 0 {
                (r << 1) ^ 0x1021
            } else {
                r << 1
            };
        }
    }
    r
}

/// The remainder of a 47-bit block (bit 46 first) modulo g(x). A valid block
/// has a remainder equal to its offset word.
pub fn block_remainder(b: u64) -> u16 {
    let mut r: u32 = 0;
    for i in (0..47).rev() {
        r = (r << 1) | ((b >> i) & 1) as u32;
        if r & 0x800 != 0 {
            r ^= G;
        }
    }
    (r & 0x7FF) as u16
}

pub fn block_valid(block47: u64, offset: u16) -> bool {
    block_remainder(block47) == offset
}

/// The block with at most one bit error corrected; `None` when the block
/// cannot be fixed.
pub fn block_correct(b: u64, offset: u16) -> Option<u64> {
    let s = u32::from(block_remainder(b) ^ offset);
    if s == 0 {
        return Some(b);
    }
    let mut p: u32 = 1; // x^i mod g(x): the syndrome of an error at bit i
    for i in 0..47 {
        if p == s {
            let fixed = b ^ (1 << i);
            return block_valid(fixed, offset).then_some(fixed);
        }
        p <<= 1;
        if p & 0x800 != 0 {
            p ^= G;
        }
    }
    None
}

/// A block from its 36-bit payload (the test transmitter).
pub fn block_encode(payload36: u64, offset: u16) -> u64 {
    let hi = (payload36 & MASK36) << 11;
    hi | u64::from(block_remainder(hi) ^ offset)
}

/// Walk the data entity group (entities, padding, CRC) and take the label of
/// the entity of type 1. `None` when the CRC fails; an empty label when the
/// group has no label entity.
pub fn parse_entity_group(d: &[u8]) -> Option<String> {
    let n = d.len();
    if n < 4 {
        return None;
    }
    let want = u16::from_be_bytes([d[n - 2], d[n - 1]]);
    if crc16_sdc(&d[..n - 2]) ^ 0xFFFF != want {
        return None;
    }
    let end = n - 2;
    let mut pos = 0;
    let mut label = Vec::new();
    while pos + 2 <= end {
        let len = usize::from(d[pos] >> 1); // 7 bits: the body bytes
        let kind = d[pos + 1] >> 4; // 4 bits; the 4 bits after it are the Short Id and rfu
        let body = pos + 2;
        if body + len > end {
            break;
        }
        if kind == 1 && len > 0 {
            // a text control byte can come first
            let start = if d[body] < 0x10 { body + 1 } else { body };
            label.extend(
                d[start..body + len]
                    .iter()
                    .filter(|&&c| c >= 0x20 && c != 0x7F),
            );
            break;
        }
        pos = body + len;
    }
    Some(String::from_utf8_lossy(&label).into_owned())
}
