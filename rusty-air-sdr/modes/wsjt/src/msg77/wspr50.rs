// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The 50-bit beacon message of FST4W: the "WSPR type" of the 77-bit message family (i3.n3 = 0.6), of which FST4W
//! sends only the first 50 bits. It is not the message of WSPR itself (`crate::wsprmsg`), which packs a call another way.
//!
//! Type 1, "K1ABC FN42 37": 28 bits call, 15 bits square, 5 bits power (dBm x 3 / 10), two zero bits.
//! Type 2, "PJ4/K1ABC 37": 28 bits call, 16 bits prefix or suffix, 5 bits power, a one bit.
//! Type 3, "<PJ4/K1ABC> FK52UD": 22 bits hash of the call, 25 bits locator, bits 0 1 0.

use super::{A2, CallHash, MAXGRID4, NTOKENS, is_grid4, pack28, unpack28};

/// The first suffix number; below it the 16 bits are a prefix of up to three characters.
const NZZZ: u32 = 46_656;

fn a2(c: u8) -> Option<u32> {
    A2.iter().position(|&x| x == c).map(|i| i as u32)
}

fn power(pwr: &str) -> Option<u64> {
    if pwr.is_empty() || pwr.len() > 2 || !pwr.bytes().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let dbm: u64 = pwr.parse().ok()?;
    Some((dbm.min(60) * 3 + 5) / 10)
}

fn plain_call(call: &str) -> bool {
    !(call.starts_with('<')
        || call.starts_with("CQ")
        || call == "DE"
        || call == "QRZ"
        || call.is_empty())
}

fn to_bits(v: u64) -> [u8; 50] {
    let mut bits = [0u8; 50];
    for (i, b) in bits.iter_mut().enumerate() {
        *b = ((v >> (49 - i)) & 1) as u8;
    }
    bits
}

/// The 16 bits of the part before or after the stroke, and the call without it.
fn affix(call: &str) -> Option<(u32, &str)> {
    let (l, r) = call.split_once('/')?;
    let digits = |s: &str, radix: [u32; 3]| -> Option<u32> {
        s.bytes()
            .zip(&radix[3 - s.len()..])
            .try_fold(0, |n, (c, &m)| Some(n * m + a2(c).filter(|&v| v < m)?))
    };
    if (1..=3).contains(&l.len()) {
        return Some((digits(l, [36, 36, 36])?, r));
    }
    match r.len() {
        1 | 2 => Some((NZZZ + digits(r, [36, 36, 36])?, l)),
        3 => Some((NZZZ + digits(r, [36, 36, 10])?, l)),
        _ => None,
    }
}

/// "CALL GRID dBm", "PFX/CALL dBm" or "<CALL> GRID6" -> 50 bits, most significant first.
pub fn pack(msg: &str) -> Option<[u8; 50]> {
    let w: Vec<&str> = msg.split_whitespace().collect();
    match w[..] {
        [call, grid, pwr] if plain_call(call) && is_grid4(grid) => {
            let g = grid.as_bytes();
            let sq = (u64::from(g[0] - b'A') * 18 + u64::from(g[1] - b'A')) * 100
                + u64::from(g[2] - b'0') * 10
                + u64::from(g[3] - b'0');
            Some(to_bits(
                (u64::from(pack28(call)?) << 22) | (sq << 7) | (power(pwr)? << 2),
            ))
        }
        [call, pwr] if plain_call(call) => {
            let (n16, base) = affix(call)?;
            let n28 = pack28(base).filter(|_| plain_call(base))?;
            Some(to_bits(
                (u64::from(n28) << 22) | (u64::from(n16) << 6) | (power(pwr)? << 1) | 1,
            ))
        }
        [call, grid] if call.starts_with('<') => {
            let g = grid.as_bytes();
            let fine = match g.len() {
                4 => 24 * 25 + 24,
                6 if g[4..].iter().all(|c| (b'A'..=b'X').contains(c)) => {
                    u64::from(g[4] - b'A') * 25 + u64::from(g[5] - b'A')
                }
                _ => return None,
            };
            if !is_grid4(&grid[..4]) {
                return None;
            }
            let sq = (u64::from(g[0] - b'A') * 18 + u64::from(g[1] - b'A')) * 100
                + u64::from(g[2] - b'0') * 10
                + u64::from(g[3] - b'0');
            let n22 = u64::from(pack28(call)? - NTOKENS);
            Some(to_bits((n22 << 28) | ((sq * 625 + fine) << 3) | 2))
        }
        _ => None,
    }
}

fn square(sq: u32) -> String {
    let g = [
        b'A' + (sq / 1800) as u8,
        b'A' + (sq / 100 % 18) as u8,
        b'0' + (sq / 10 % 10) as u8,
        b'0' + (sq % 10) as u8,
    ];
    String::from_utf8_lossy(&g).into_owned()
}

/// 50 bits -> the text and the power in dBm (type 3 has none); `None` for anything that is not a message. Calls heard
/// go into `hash`, where type 3 looks its call up.
pub fn unpack(bits: &[u8], hash: &mut CallHash) -> Option<(String, Option<i32>)> {
    if bits.len() < 50 {
        return None;
    }
    let v = bits[..50]
        .iter()
        .fold(0u64, |a, &b| (a << 1) | u64::from(b & 1));
    let call = unpack28((v >> 22) as u32, None);
    let ch = |i: u32| char::from(A2[i as usize]);
    if v & 1 == 1 {
        let n16 = ((v >> 6) & 0xffff) as u32;
        let dbm = (((v >> 1) & 31) as i32 * 10 + 1) / 3;
        let full = if n16 < NZZZ {
            let p: String = [n16 / 1296, n16 / 36 % 36, n16 % 36]
                .map(ch)
                .iter()
                .collect();
            let p = if n16 == 0 {
                "0"
            } else {
                p.trim_start_matches('0')
            };
            format!("{p}/{call}")
        } else {
            let n = n16 - NZZZ;
            match n {
                0..=35 => format!("{call}/{}", ch(n)),
                36..=1295 => format!("{call}/{}{}", ch(n / 36), ch(n % 36)),
                1296..=12_959 => format!("{call}/{}{}{}", ch(n / 360), ch(n / 10 % 36), ch(n % 10)),
                _ => return None,
            }
        };
        if !plain_call(&call) || dbm > 60 {
            return None;
        }
        hash.add(&full);
        Some((format!("{full} {dbm}"), Some(dbm)))
    } else if v & 2 == 0 {
        let sq = ((v >> 7) & 0x7fff) as u32;
        let dbm = (((v >> 2) & 31) as i32 * 10 + 1) / 3;
        if sq >= MAXGRID4 || !plain_call(&call) || dbm > 60 {
            return None;
        }
        hash.add(&call);
        Some((format!("{call} {} {dbm}", square(sq)), Some(dbm)))
    } else if v & 4 == 0 {
        let n22 = (v >> 28) as u32;
        let g = ((v >> 3) & 0x1ff_ffff) as u32;
        let (sq, fine) = (g / 625, g % 625);
        if sq >= MAXGRID4 {
            return None;
        }
        let call = unpack28(NTOKENS + n22, Some(hash));
        let sub = match (fine / 25, fine % 25) {
            (24, 24) => String::new(),
            (a, b) if a < 24 && b < 24 => format!(
                "{}{}",
                char::from(b'A' + a as u8),
                char::from(b'A' + b as u8)
            ),
            _ => return None,
        };
        Some((format!("{call} {}{sub}", square(sq)), None))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The bits of the one FST4W-1800 signal in the WSJT-X sample 201230_0300.wav, which WSJT-X reads as below.
    #[test]
    fn a_message_received_off_air() {
        let s = "01101000100001011100100111111000100111111000100100";
        let bits: Vec<u8> = s.bytes().map(|c| c - b'0').collect();
        let mut h = CallHash::default();
        assert_eq!(
            unpack(&bits, &mut h),
            Some(("DL0HOT JO60 30".to_owned(), Some(30)))
        );
        assert_eq!(pack("DL0HOT JO60 30").map(|b| b.to_vec()), Some(bits));
    }

    #[test]
    fn every_kind_survives() {
        let mut h = CallHash::default();
        for dbm in [
            0, 3, 7, 10, 13, 17, 20, 23, 27, 30, 33, 37, 40, 43, 47, 50, 53, 57, 60,
        ] {
            let m = format!("K1ABC FN42 {dbm}");
            assert_eq!(unpack(&pack(&m).unwrap(), &mut h), Some((m, Some(dbm))));
        }
        for m in [
            "PJ4/K1ABC 30",
            "P/K1ABC 7",
            "ZA/G4XYZ 0",
            "K1ABC/P 37",
            "K1ABC/QR 20",
            "K1ABC/AB1 60",
            "K1ABC/7 23",
        ] {
            let got = unpack(&pack(m).unwrap(), &mut h);
            assert_eq!(got.map(|g| g.0).as_deref(), Some(m));
        }
        // the hashed call is known from the type 2 message before it
        for m in ["<PJ4/K1ABC> FK52UD", "<PJ4/K1ABC> FK52"] {
            assert_eq!(
                unpack(&pack(m).unwrap(), &mut h),
                Some((m.to_owned(), None))
            );
        }
        let mut none = CallHash::default();
        let got = unpack(&pack("<PJ4/K1ABC> FK52UD").unwrap(), &mut none);
        assert_eq!(got, Some(("<...> FK52UD".to_owned(), None)));
        for m in [
            "CQ FN42 37",
            "K1ABC FN42AB 37",
            "K1ABC/ABCD 30",
            "K1ABC FN42 -3",
            "K1ABC/AAB 30",
        ] {
            assert_eq!(pack(m), None, "{m}");
        }
    }
}
