// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Bit stream analysis for the Datawell buoy HF link (4FSK): the over-the-air HVA format is not public, so this only
//! finds structure that is there: a repetition period, a constant pattern at the start of each period, and which
//! standard CRC (if any) the periods agree with. Everything it reports is a measurement of the bits, never knowledge
//! of the Datawell format. Port of core/src/datawell/datawell_frames.cpp.

#[derive(Debug, Clone, Copy)]
pub struct CrcSpec {
    pub name: &'static str,
    pub width: u32,
    pub poly: u32,
    pub init: u32,
    pub xorout: u32,
    pub refin: bool,
    pub refout: bool,
}

const SUM8: u32 = 0xFFFF_FFFF;
const XOR8: u32 = 0xFFFF_FFFE;

pub const SPECS: &[CrcSpec] = &[
    CrcSpec {
        name: "CRC-16/CCITT-FALSE",
        width: 16,
        poly: 0x1021,
        init: 0xFFFF,
        xorout: 0,
        refin: false,
        refout: false,
    },
    CrcSpec {
        name: "CRC-16/XMODEM",
        width: 16,
        poly: 0x1021,
        init: 0,
        xorout: 0,
        refin: false,
        refout: false,
    },
    CrcSpec {
        name: "CRC-16/KERMIT",
        width: 16,
        poly: 0x1021,
        init: 0,
        xorout: 0,
        refin: true,
        refout: true,
    },
    CrcSpec {
        name: "CRC-16/X-25",
        width: 16,
        poly: 0x1021,
        init: 0xFFFF,
        xorout: 0xFFFF,
        refin: true,
        refout: true,
    },
    CrcSpec {
        name: "CRC-16/AUG-CCITT",
        width: 16,
        poly: 0x1021,
        init: 0x1D0F,
        xorout: 0,
        refin: false,
        refout: false,
    },
    CrcSpec {
        name: "CRC-16/ARC",
        width: 16,
        poly: 0x8005,
        init: 0,
        xorout: 0,
        refin: true,
        refout: true,
    },
    CrcSpec {
        name: "CRC-16/MODBUS",
        width: 16,
        poly: 0x8005,
        init: 0xFFFF,
        xorout: 0,
        refin: true,
        refout: true,
    },
    CrcSpec {
        name: "CRC-16/BUYPASS",
        width: 16,
        poly: 0x8005,
        init: 0,
        xorout: 0,
        refin: false,
        refout: false,
    },
    CrcSpec {
        name: "CRC-16/DNP",
        width: 16,
        poly: 0x3D65,
        init: 0,
        xorout: 0xFFFF,
        refin: true,
        refout: true,
    },
    CrcSpec {
        name: "CRC-32/ISO-HDLC",
        width: 32,
        poly: 0x04C1_1DB7,
        init: 0xFFFF_FFFF,
        xorout: 0xFFFF_FFFF,
        refin: true,
        refout: true,
    },
    // 8 bit checks: weak, one in 256 frames passes by chance
    CrcSpec {
        name: "CRC-8",
        width: 8,
        poly: 0x07,
        init: 0,
        xorout: 0,
        refin: false,
        refout: false,
    },
    CrcSpec {
        name: "CRC-8/MAXIM",
        width: 8,
        poly: 0x31,
        init: 0,
        xorout: 0,
        refin: true,
        refout: true,
    },
    CrcSpec {
        name: "sum of bytes (8 bit)",
        width: 8,
        poly: SUM8,
        init: 0,
        xorout: 0,
        refin: false,
        refout: false,
    },
    CrcSpec {
        name: "xor of bytes (8 bit)",
        width: 8,
        poly: XOR8,
        init: 0,
        xorout: 0,
        refin: false,
        refout: false,
    },
];

fn reflect(v: u32, w: u32) -> u32 {
    let mut r = 0;
    for i in 0..w {
        if v & (1 << i) != 0 {
            r |= 1 << (w - 1 - i);
        }
    }
    r
}

pub fn pack(bits: &[u8], lsb: bool, inv: bool) -> Vec<u8> {
    let mut b = vec![0u8; bits.len().div_ceil(8)];
    for (i, &x) in bits.iter().enumerate() {
        if (x != 0) ^ inv {
            b[i / 8] |= if lsb { 1 << (i % 8) } else { 0x80 >> (i % 8) };
        }
    }
    b
}

pub fn crc_compute(s: &CrcSpec, d: &[u8]) -> u32 {
    if s.poly == SUM8 {
        return d.iter().fold(0u32, |a, &x| a.wrapping_add(x as u32)) & 0xFF;
    }
    if s.poly == XOR8 {
        return d.iter().fold(0u32, |a, &x| a ^ x as u32) & 0xFF;
    }
    let w = s.width;
    let mask = if w == 32 { u32::MAX } else { (1u32 << w) - 1 };
    let top = 1u32 << (w - 1);
    let mut reg = s.init & mask;
    for &byte in d {
        let b = if s.refin {
            reflect(byte as u32, 8)
        } else {
            byte as u32
        };
        reg ^= b << (w - 8);
        for _ in 0..8 {
            reg = if reg & top != 0 {
                (reg << 1) ^ s.poly
            } else {
                reg << 1
            };
        }
        reg &= mask;
    }
    if s.refout {
        reg = reflect(reg, w);
    }
    (reg ^ s.xorout) & mask
}

/// The lag with the most agreement between the periods, and how many standard deviations above chance.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Period {
    pub lag: usize,
    pub z: f64,
}

pub fn find_period(bits: &[u8], min_lag: usize, max_lag: usize) -> Period {
    let mut best = Period::default();
    let n = bits.len();
    if n < 4 * min_lag + 64 || min_lag == 0 {
        return best;
    }
    let ones = bits.iter().filter(|&&b| b != 0).count();
    if ones < n / 10 || ones > n - n / 10 {
        return best; // a constant stream repeats at every lag
    }
    let max_lag = max_lag.min(n / 5);
    // per lag L the stream is cut into K periods; the sum over columns of (2 ones - K)^2 / K is chi-squared with L
    // degrees of freedom for random bits; columns that carry the same bit in every period push it up
    let mut col = Vec::new();
    for lag in min_lag..=max_lag {
        let k = n / lag;
        col.clear();
        col.resize(lag, 0i32);
        for p in bits[..k * lag].chunks_exact(lag) {
            for (c, &b) in col.iter_mut().zip(p) {
                *c += b as i32;
            }
        }
        let s: f64 = col
            .iter()
            .map(|&c| {
                let d = 2.0 * c as f64 - k as f64;
                d * d / k as f64
            })
            .sum();
        let z = (s - lag as f64) / (2.0 * lag as f64).sqrt();
        if z > best.z {
            best = Period { lag, z };
        }
    }
    best
}

pub fn bits_to_hex(bits: &[u8], lsb: bool, inv: bool) -> String {
    pack(bits, lsb, inv)
        .iter()
        .map(|b| format!("{b:02X}"))
        .collect()
}

/// The longest run of columns (mod lag) where every period carries the same bit.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sync {
    pub found: bool,
    pub start: usize,
    pub len: usize,
    pub hex: String,
    pub bits: Vec<u8>,
}

pub fn find_sync(bits: &[u8], lag: usize) -> Sync {
    let mut r = Sync::default();
    if lag < 16 {
        return r;
    }
    let k = bits.len() / lag;
    if k < 5 {
        return r;
    }
    let mut col = vec![false; lag];
    let mut val = vec![0u8; lag];
    for c in 0..lag {
        let ones = (0..k).filter(|&i| bits[i * lag + c] != 0).count();
        let top = ones.max(k - ones);
        col[c] = top >= k - k / 12; // one dissenting period in twelve is a symbol error, not a data column
        val[c] = (ones * 2 > k) as u8;
    }
    let (mut best_len, mut best_start) = (0, 0);
    for s in 0..lag {
        if col[s] && col[(s + lag - 1) % lag] {
            continue;
        }
        let mut len = 0;
        while len < lag && col[(s + len) % lag] {
            len += 1;
        }
        if len > best_len {
            best_len = len;
            best_start = s;
        }
    }
    if best_len < 8 || best_len > lag / 2 {
        return r;
    }
    r.found = true;
    r.start = best_start;
    r.len = best_len;
    r.bits = (0..best_len).map(|i| val[(best_start + i) % lag]).collect();
    r.hex = bits_to_hex(&r.bits, false, false);
    r
}

/// The CRC attempt that most frames agree with.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CrcHit {
    pub name: String,
    pub pass: usize,
    pub total: usize,
    pub inverted: bool,
    pub lsb_first: bool,
    pub crc_little: bool,
    pub skip_bytes: usize,
    pub spec: Option<usize>,
}

fn passes(bytes: &[u8], s: &CrcSpec, skip: usize, little: bool) -> bool {
    let w = (s.width / 8) as usize;
    if bytes.len() < skip + w + 1 {
        return false;
    }
    let dn = bytes.len() - w - skip;
    let c = crc_compute(s, &bytes[skip..skip + dn]);
    let mut got = 0u32;
    for (i, &v) in bytes[bytes.len() - w..].iter().enumerate() {
        if little {
            got |= (v as u32) << (8 * i);
        } else {
            got = (got << 8) | v as u32;
        }
    }
    got == c
}

/// Frames of equal length (bits, starting at the sync pattern, `sync_bits` long). Needs at least 3 passes and half
/// the frames (8 bit checks: all of at least 8) before it reports a name.
pub fn best_crc(frames: &[Vec<u8>], sync_bits: usize) -> CrcHit {
    let mut best = CrcHit::default();
    if frames.len() < 3 {
        return best;
    }
    let total = frames.len();
    for inv in [false, true] {
        for lsb in [false, true] {
            let bytes: Vec<Vec<u8>> = frames
                .iter()
                .map(|f| pack(&f[..f.len() - f.len() % 8], lsb, inv))
                .collect();
            for (si, s) in SPECS.iter().enumerate() {
                for skip_sync in [false, true] {
                    if skip_sync && (sync_bits < 8 || !sync_bits.is_multiple_of(8)) {
                        continue;
                    }
                    let skip = if skip_sync { sync_bits / 8 } else { 0 };
                    for little in [false, true] {
                        if little && s.width <= 8 {
                            continue;
                        }
                        let p = bytes.iter().filter(|b| passes(b, s, skip, little)).count();
                        let strong = s.width >= 16;
                        let enough = if strong {
                            p >= 3 && p * 2 >= total
                        } else {
                            p == total && total >= 8
                        };
                        if !enough {
                            continue;
                        }
                        let better_width = strong && best.spec.is_some_and(|b| SPECS[b].width < 16);
                        if p > best.pass || (p == best.pass && better_width) {
                            best = CrcHit {
                                name: s.name.into(),
                                pass: p,
                                total,
                                inverted: inv,
                                lsb_first: lsb,
                                crc_little: little,
                                skip_bytes: skip,
                                spec: Some(si),
                            };
                        }
                    }
                }
            }
        }
    }
    best
}

pub fn frame_crc_ok(frame: &[u8], h: &CrcHit) -> bool {
    let Some(si) = h.spec else { return false };
    let b = pack(
        &frame[..frame.len() - frame.len() % 8],
        h.lsb_first,
        h.inverted,
    );
    passes(&b, &SPECS[si], h.skip_bytes, h.crc_little)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::Rng;

    #[test]
    fn crc_check_values() {
        // the "123456789" check values of the catalogue
        let d = b"123456789";
        let want = [
            0x29B1,
            0x31C3,
            0x2189,
            0x906E,
            0xE5CC,
            0xBB3D,
            0x4B37,
            0xFEE8,
            0xEA82,
            0xCBF4_3926,
            0xF4,
            0xA1,
        ];
        for (s, w) in SPECS.iter().zip(want) {
            assert_eq!(crc_compute(s, d), w, "{}", s.name);
        }
    }

    #[test]
    fn period_sync_and_crc_of_test_frames() {
        let mut rng = Rng::new(5);
        let mut bits = Vec::new();
        let mut frames = Vec::new();
        for _ in 0..30 {
            let mut by = vec![0xD3u8, 0x91];
            let pay: Vec<u8> = (0..12).map(|_| rng.next_u64() as u8).collect();
            let c = crc_compute(&SPECS[0], &pay);
            by.extend(&pay);
            by.push((c >> 8) as u8);
            by.push(c as u8);
            let f: Vec<u8> = by
                .iter()
                .flat_map(|b| (0..8).rev().map(move |k| (b >> k) & 1))
                .collect();
            bits.extend(&f);
            frames.push(f);
        }
        let p = find_period(&bits[37..], 32, 2048);
        assert_eq!(p.lag, 128);
        assert!(p.z > 9.0);
        let s = find_sync(&bits, 128);
        assert!(
            s.found && s.start == 0 && s.len >= 16 && s.hex.starts_with("D391"),
            "{s:?}"
        );
        let h = best_crc(&frames, 16);
        assert_eq!(h.name, "CRC-16/CCITT-FALSE");
        assert_eq!(h.skip_bytes, 2);
        assert!(frames.iter().all(|f| frame_crc_ok(f, &h)));
        let mut bad = frames[0].clone();
        bad[40] ^= 1;
        assert!(!frame_crc_ok(&bad, &h));
        assert_eq!(find_period(&[1; 5000], 32, 2048).lag, 0);
    }
}
