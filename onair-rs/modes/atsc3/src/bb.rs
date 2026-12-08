// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 baseband packets (A/322 5.2): the header with the pointer to the first ALP packet, the optional and
//! extension fields. After `core/src/atsc3/atsc3_bb.cpp`.

/// A baseband packet header.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BbHeader {
    /// Offset of the first ALP packet that begins in the packet; 8191 = none.
    pub pointer: usize,
    pub two_byte_base: bool,
    /// 0 none, 1 short, 2 long, 3 mixed extension.
    pub ofi: u8,
    pub ext_type: u8,
    pub ext_len: usize,
    /// The counter extension, if any.
    pub counter: Option<u16>,
    pub header_bytes: usize,
}

pub const NO_POINTER: usize = 8191;

pub fn make_bb_header(h: &BbHeader) -> Vec<u8> {
    let ptr = h.pointer;
    let two = h.two_byte_base || h.ofi != 0 || ptr >= 128;
    if !two {
        return vec![(ptr & 0x7F) as u8];
    }
    let mut out = vec![
        0x80 | (ptr & 0x7F) as u8,
        ((((ptr >> 7) & 0x3F) << 2) as u8) | (h.ofi & 3),
    ];
    match h.ofi {
        1 => out.push(((h.ext_type & 7) << 5) | (h.ext_len & 31) as u8),
        2 => {
            out.push(((h.ext_type & 7) << 5) | (h.ext_len & 31) as u8);
            out.push(((h.ext_len >> 5) & 0xFF) as u8);
        }
        3 => return Vec::new(),
        _ => {}
    }
    if h.ofi == 1 || h.ofi == 2 {
        for i in 0..h.ext_len {
            let mut b = 0u8;
            if h.ext_type == 0
                && let Some(c) = h.counter
            {
                b = match i {
                    0 => (c >> 8) as u8,
                    1 => c as u8,
                    _ => 0,
                };
            }
            out.push(b);
        }
    }
    out
}

/// Reads a header; None when it is malformed or runs past the end.
pub fn parse_bb_header(d: &[u8]) -> Option<BbHeader> {
    let mut h = BbHeader::default();
    let b0 = *d.first()?;
    if b0 & 0x80 == 0 {
        h.pointer = (b0 & 0x7F) as usize;
        h.header_bytes = 1;
        return Some(h);
    }
    let b1 = *d.get(1)?;
    h.two_byte_base = true;
    h.pointer = (b0 & 0x7F) as usize | (((b1 >> 2) as usize) << 7);
    h.ofi = b1 & 3;
    let pos = match h.ofi {
        0 => {
            h.header_bytes = 2;
            return Some(h);
        }
        1 => {
            let b2 = *d.get(2)?;
            h.ext_type = b2 >> 5;
            h.ext_len = (b2 & 31) as usize;
            3
        }
        _ => {
            let (b2, b3) = (*d.get(2)?, *d.get(3)?);
            h.ext_type = if h.ofi == 3 { 8 } else { b2 >> 5 };
            h.ext_len = (b2 & 31) as usize | ((b3 as usize) << 5);
            4
        }
    };
    if pos + h.ext_len > d.len() {
        return None;
    }
    if h.ofi != 3 && h.ext_type == 0 && h.ext_len >= 2 {
        h.counter = Some(((d[pos] as u16) << 8) | d[pos + 1] as u16);
    }
    h.header_bytes = pos + h.ext_len;
    Some(h)
}

/// A whole baseband packet of `bytes` bytes: header, `payload` (as much as fits), the header grown by a padding
/// extension when the payload is short. `pointer`: offset in `payload` of the first ALP packet, None if none starts.
/// Returns the packet and the payload bytes taken.
pub fn make_bb_packet(bytes: usize, payload: &[u8], pointer: Option<usize>) -> (Vec<u8>, usize) {
    let mut h = BbHeader {
        pointer: pointer.unwrap_or(NO_POINTER),
        two_byte_base: pointer.is_none(),
        ..Default::default()
    };
    let natural = make_bb_header(&h).len();
    let need = bytes as i64 - payload.len() as i64;
    if need >= 3 && need as usize > natural {
        let need = need as usize;
        h.two_byte_base = true;
        if need - 3 <= 31 {
            h.ofi = 1;
            h.ext_len = need - 3;
        } else {
            h.ofi = 2;
            h.ext_len = need - 4;
        }
        h.ext_type = 7;
    } else if need == 2 && natural == 1 {
        h.two_byte_base = true;
    }
    let mut out = make_bb_header(&h);
    let take = bytes.saturating_sub(out.len()).min(payload.len());
    out.extend_from_slice(&payload[..take]);
    out.resize(bytes, 0);
    (out, take)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packets_parse_back() {
        for (len, ptr) in [
            (0usize, None),
            (5, Some(0)),
            (300, Some(200)),
            (1000, Some(3)),
            (999, None),
            (998, Some(1)),
        ] {
            let p: Vec<u8> = (0..len).map(|i| i as u8).collect();
            let (pk, used) = make_bb_packet(1000, &p, ptr);
            assert_eq!(pk.len(), 1000);
            let h = parse_bb_header(&pk).expect("header");
            assert_eq!(h.pointer, ptr.unwrap_or(NO_POINTER));
            assert_eq!(&pk[h.header_bytes..h.header_bytes + used], &p[..used]);
            if len <= 990 {
                assert_eq!(used, len);
                assert_eq!(h.header_bytes + used, 1000);
            }
        }
    }
}
