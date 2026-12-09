// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RTCM3 framing helpers: the CRC-24Q, the message names and the bit readers.

use super::*;

/// CRC-24Q (polynomial 0x1864CFB, init 0).
pub fn crc24q(p: &[u8]) -> u32 {
    let mut c = 0u32;
    for &b in p {
        c ^= (b as u32) << 16;
        for _ in 0..8 {
            c <<= 1;
            if c & 0x100_0000 != 0 {
                c ^= 0x186_4CFB;
            }
        }
    }
    c & 0xFF_FFFF
}

/// What an RTCM 3 message type carries.
pub fn message_name(m: u32) -> String {
    if (1071..=1137).contains(&m) {
        let (s, t) = ((m - 1071) / 10, (m - 1071) % 10);
        if s <= 6 && (1..=7).contains(&t) {
            return format!(
                "{} MSM{}{}",
                SYS[s as usize],
                t,
                if t >= 4 {
                    " observations"
                } else {
                    " observations (low resolution)"
                }
            );
        }
    }
    let s = match m {
        1001 => "GPS L1 observations",
        1002 => "GPS L1 observations (extended)",
        1003 => "GPS L1/L2 observations",
        1004 => "GPS L1/L2 observations (extended)",
        1005 => "Reference station position (ARP)",
        1006 => "Reference station position (ARP) and antenna height",
        1007 => "Antenna descriptor",
        1008 => "Antenna descriptor and serial number",
        1009 => "GLONASS L1 observations",
        1010 => "GLONASS L1 observations (extended)",
        1011 => "GLONASS L1/L2 observations",
        1012 => "GLONASS L1/L2 observations (extended)",
        1013 => "System parameters",
        1019 => "GPS ephemeris",
        1020 => "GLONASS ephemeris",
        1029 => "Text string",
        1033 => "Receiver and antenna descriptors",
        1042 => "BeiDou ephemeris",
        1044 => "QZSS ephemeris",
        1045 => "Galileo F/NAV ephemeris",
        1046 => "Galileo I/NAV ephemeris",
        1230 => "GLONASS code-phase biases",
        4072 => "Vendor message (u-blox proprietary)",
        4001..=4095 => "Vendor message (proprietary)",
        _ => "Other message",
    };
    s.into()
}

pub(super) fn get_bits(p: &[u8], start: usize, n: usize) -> u64 {
    let mut v = 0u64;
    for i in 0..n {
        let b = start + i;
        let bit = p.get(b >> 3).map_or(0, |x| (x >> (7 - (b & 7))) & 1);
        v = v << 1 | bit as u64;
    }
    v
}

pub(super) fn get_signed(p: &[u8], start: usize, n: usize) -> i64 {
    let mut v = get_bits(p, start, n);
    if (v >> (n - 1)) & 1 != 0 {
        v |= !0u64 << n;
    }
    v as i64
}
