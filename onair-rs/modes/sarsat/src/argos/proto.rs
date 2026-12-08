// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Argos message layers, from what is public (port of `core/src/argos/argos_proto.cpp`).
//!
//! Uplink PTT-A2: 160 ms of unmodulated carrier, then 400 bit/s Manchester phase modulation of +-1.1 rad. The message: 24 bits of
//! synchronisation (their pattern is in a CNES document that is not public: shown as received, not checked), a 4 bit length field,
//! a 28 bit platform ID, then 24 + 32 k bits of user data (k = 0 .. 7): 80 to 304 bits. The length comes from the burst duration.
//! Downlink (465.9875 MHz): 400 bit/s Manchester carrying an HDLC bit stream; the frames are shown as hex with the FCS checked.

use crate::util::{bits_hex, bytes_hex};

pub const BIT_RATE: f64 = 400.0;
pub const CARRIER_SEC: f64 = 0.160;
pub const PHASE_DEV_RAD: f64 = 1.1;
pub const SYNC_BITS: usize = 24;
pub const LEN_BITS: usize = 4;
pub const ID_BITS: usize = 28;
pub const MIN_BITS: usize = 80;
pub const MAX_BITS: usize = 304;
/// The stand-in synchronisation pattern of the test signal.
pub const TEST_SYNC: u32 = 0x5A_5A5A;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct A2Message {
    pub sync_hex: String,
    pub len_field: u32,
    pub id: u32,
    pub id_hex: String,
    pub id20: u32,
    pub data_bits: usize,
    pub data: Vec<u8>,
    pub raw_hex: String,
    pub total_bits: usize,
}

/// The A2 length nearest to a count of bits (within tol), 0 when none is that close.
pub fn nearest_a2_length(bits: usize, tol: usize) -> usize {
    let mut best = 0;
    let mut bd = tol + 1;
    for k in 0..=7 {
        let l = MIN_BITS + 32 * k;
        let d = bits.abs_diff(l);
        if d < bd {
            bd = d;
            best = l;
        }
    }
    best
}

pub fn parse_a2(b: &[u8]) -> Option<A2Message> {
    let n = b.len();
    if !(MIN_BITS..=MAX_BITS).contains(&n) || !(n - MIN_BITS).is_multiple_of(32) {
        return None;
    }
    let get =
        |from: usize, cnt: usize| (0..cnt).fold(0u32, |v, i| v << 1 | (b[from + i] & 1) as u32);
    let id = get(SYNC_BITS + LEN_BITS, ID_BITS);
    let d0 = SYNC_BITS + LEN_BITS + ID_BITS;
    let data_bits = n - d0;
    Some(A2Message {
        sync_hex: bits_hex(b, 0, SYNC_BITS),
        len_field: get(SYNC_BITS, LEN_BITS),
        id,
        id_hex: format!("{id:07X}"),
        id20: id >> 8,
        data_bits,
        data: (0..data_bits / 8)
            .map(|i| get(d0 + 8 * i, 8) as u8)
            .collect(),
        raw_hex: bits_hex(b, 0, n),
        total_bits: n,
    })
}

pub fn build_a2(sync24: u32, len_field: u32, id28: u32, data: &[u8], data_bits: usize) -> Vec<u8> {
    let mut b = Vec::with_capacity(MIN_BITS + data_bits);
    let mut put = |v: u64, cnt: usize| {
        for i in (0..cnt).rev() {
            b.push((v >> i & 1) as u8);
        }
    };
    put(sync24 as u64, SYNC_BITS);
    put((len_field & 0xF) as u64, LEN_BITS);
    put((id28 & 0x0FFF_FFFF) as u64, ID_BITS);
    for i in 0..data_bits {
        b.push(data.get(i / 8).map_or(0, |v| v >> (7 - i % 8) & 1));
    }
    b
}

/// CRC-16/X.25 (the HDLC FCS).
pub fn fcs16(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &v in p {
        c ^= v as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    !c
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct HdlcFrame {
    pub bytes: Vec<u8>,
    pub fcs_ok: bool,
}

/// HDLC bit stream deframer: flags, zero-bit deletion, seven ones abort; bytes LSB first; FCS CRC-16/X.25.
#[derive(Clone, Debug, Default)]
pub struct HdlcDeframer {
    ones: u32,
    sr: u32,
    in_frame: bool,
    bits: Vec<u8>,
    last: HdlcFrame,
    pub flags: u64,
    pub aborts: u64,
}

impl HdlcDeframer {
    pub fn frame(&self) -> &HdlcFrame {
        &self.last
    }
    /// One bit; true when a frame ended with it.
    pub fn push(&mut self, bit: u8) -> bool {
        let bit = bit & 1;
        self.sr = (self.sr << 1 | bit as u32) & 0xFF;
        if self.sr == 0x7E {
            self.flags += 1;
            let mut done = false;
            if self.in_frame && self.bits.len() >= 7 {
                let n = self.bits.len() - 7;
                self.bits.truncate(n);
                if n.is_multiple_of(8) && n >= 32 {
                    let mut by = vec![0u8; n / 8];
                    for (i, &b) in self.bits.iter().enumerate() {
                        by[i / 8] |= b << (i % 8);
                    }
                    let m = by.len();
                    let ok = fcs16(&by[..m - 2]) == (by[m - 2] as u16 | (by[m - 1] as u16) << 8);
                    if ok {
                        by.truncate(m - 2);
                    }
                    self.last = HdlcFrame {
                        bytes: by,
                        fcs_ok: ok,
                    };
                    done = true;
                }
            }
            self.in_frame = true;
            self.bits.clear();
            self.ones = 0;
            return done;
        }
        if bit != 0 {
            self.ones += 1;
            if self.ones >= 7 {
                if self.in_frame && !self.bits.is_empty() {
                    self.aborts += 1;
                }
                self.in_frame = false;
                self.bits.clear();
                return false;
            }
        } else {
            if self.ones == 5 {
                self.ones = 0;
                return false;
            }
            self.ones = 0;
        }
        if self.in_frame {
            self.bits.push(bit);
            if self.bits.len() > 8 * 1100 {
                self.in_frame = false;
                self.bits.clear();
            }
        }
        false
    }
}

/// The bits (LSB first, zero-bit insertion, flags around) of one HDLC frame with its FCS.
pub fn hdlc_frame_bits(payload: &[u8]) -> Vec<u8> {
    let mut bytes = payload.to_vec();
    let f = fcs16(payload);
    bytes.push(f as u8);
    bytes.push((f >> 8) as u8);
    let mut b = Vec::new();
    let flag = |b: &mut Vec<u8>| {
        for i in 0..8 {
            b.push((0x7E >> i & 1) as u8);
        }
    };
    flag(&mut b);
    let mut ones = 0;
    for v in bytes {
        for i in 0..8 {
            let bit = v >> i & 1;
            b.push(bit);
            if bit != 0 {
                ones += 1;
                if ones == 5 {
                    b.push(0);
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
    }
    flag(&mut b);
    b
}

pub fn hex(b: &[u8]) -> String {
    bytes_hex(b)
}

/// Made-up platforms of the test signal: (ID, data, data bits, offset from the dial).
pub fn test_ptts() -> Vec<(u32, Vec<u8>, usize, f64)> {
    vec![
        (0x0AB_CDE1, vec![0x12, 0x34, 0x56], 24, -12_000.0),
        (
            0x123_4567,
            vec![0xCA, 0xFE, 0x00, 0x42, 0x13, 0x37, 0x99],
            56,
            3000.0,
        ),
        (0x7FE_DCBA, (1..=31).collect(), 248, 21_000.0),
    ]
}

/// The payloads of the downlink test signal.
pub fn test_downlink_frames() -> Vec<Vec<u8>> {
    vec![
        b"ONAIR TEST".to_vec(),
        vec![
            0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0xFF, 0xFF, 0x7E, 0x7E, 0x00,
        ],
        vec![0xA5, 0x5A, 0x00, 0x11, 0x22, 0x33],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a2_and_hdlc_round_trip() {
        for (id, data, nb, _) in test_ptts() {
            let b = build_a2(TEST_SYNC, ((nb - 24) / 32) as u32, id, &data, nb);
            assert_eq!(nearest_a2_length(b.len() + 2, 3), b.len());
            let m = parse_a2(&b).unwrap();
            assert_eq!(m.id, id);
            assert_eq!(m.data, data);
        }
        let mut d = HdlcDeframer::default();
        let mut got = Vec::new();
        for f in test_downlink_frames() {
            for b in hdlc_frame_bits(&f) {
                if d.push(b) {
                    got.push(d.frame().clone());
                }
            }
        }
        assert_eq!(got.len(), 3);
        assert!(got.iter().all(|f| f.fcs_ok));
        assert_eq!(got[1].bytes, test_downlink_frames()[1]);
        assert_eq!(fcs16(b"123456789"), 0x906E);
    }
}
