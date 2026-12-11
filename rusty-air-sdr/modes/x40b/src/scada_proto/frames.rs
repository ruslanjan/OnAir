// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frame finder.

use super::*;

/// The Modbus lengths a frame starting with p can have: requests and responses. Empty for an unknown function.
pub fn modbus_lengths(p: &[u8]) -> Vec<usize> {
    let n = p.len();
    let mut l = Vec::new();
    if n < 2 {
        return l;
    }
    let fc = p[1] as i32;
    if fc & 0x80 != 0 {
        return vec![5];
    }
    match fc {
        1..=4 => {
            l.push(8);
            if n >= 3 && p[2] > 0 && (fc <= 2 || p[2].is_multiple_of(2)) {
                l.push(5 + p[2] as usize);
            }
        }
        5 | 6 | 8 => l.push(8),
        7 => l.extend([4, 5]),
        11 => l.extend([4, 8]),
        12 | 17 => {
            l.push(4);
            if n >= 3 {
                l.push(5 + p[2] as usize);
            }
        }
        15 | 16 => {
            l.push(8);
            if n >= 7 {
                let (qty, bc) = (be16(&p[4..]), p[6] as i32);
                if qty > 0 && bc == if fc == 15 { (qty + 7) / 8 } else { 2 * qty } {
                    l.push(9 + bc as usize);
                }
            }
        }
        20 | 21 => {
            if n >= 3 && p[2] > 0 {
                l.push(5 + p[2] as usize);
            }
        }
        22 => l.push(10),
        23 => {
            if n >= 11 && p[10] > 0 && p[10] as i32 == 2 * be16(&p[8..]) {
                l.push(13 + p[10] as usize);
            }
            if n >= 3 && p[2] > 0 && p[2].is_multiple_of(2) {
                l.push(5 + p[2] as usize);
            }
        }
        24 => {
            l.push(6);
            if n >= 4 {
                l.push(6 + be16(&p[2..]) as usize);
            }
        }
        _ => {}
    }
    l.sort_unstable();
    l.dedup();
    l
}

/// Finds Modbus RTU and DNP3 frames in a burst, left to right. A Modbus frame needs a valid CRC, an address of 0 - 247, a
/// known function code and the exact length that function gives; a frame of another function counts only when it is the
/// whole burst. A DNP3 frame needs 0x05 0x64 and a valid header CRC; its data blocks may fail. When nothing is found and
/// the whole burst has the exact length a Modbus header announces, it comes back once with crc_ok false.
pub fn find_frames(p: &[u8]) -> Vec<Found> {
    let n = p.len();
    let mut out = Vec::new();
    let mut s = 0;
    while s + 4 <= n {
        if p[s] == 0x05
            && p[s + 1] == 0x64
            && s + 10 <= n
            && p[s + 2] >= 5
            && crc_dnp(&p[s..s + 8]) as i32 == le16(&p[s + 8..])
        {
            let ul = p[s + 2] as usize - 5;
            let total = 10 + ul + 2 * ul.div_ceil(16);
            if s + total <= n {
                let mut f = Found {
                    proto: Proto::Dnp3,
                    start: s,
                    len: total,
                    crc_ok: true,
                    bad_block: -1,
                };
                let (mut q, mut left, mut blk) = (s + 10, ul, 0);
                while left > 0 {
                    let b = left.min(16);
                    if crc_dnp(&p[q..q + b]) as i32 != le16(&p[q + b..]) {
                        f.crc_ok = false;
                        f.bad_block = blk;
                        break;
                    }
                    q += b + 2;
                    left -= b;
                    blk += 1;
                }
                out.push(f);
                s += total;
                continue;
            }
        }
        let (a, fc) = (p[s] as i32, p[s + 1] as i32);
        let mut hit = false;
        if a <= 247 {
            if fc & 0x80 != 0 {
                let ex = if s + 3 <= n { p[s + 2] as i32 } else { 0 };
                if a > 0
                    && modbus_known_function(fc & 0x7F)
                    && ((1..=8).contains(&ex) || ex == 10 || ex == 11)
                    && s + 5 <= n
                    && crc_modbus(&p[s..s + 5]) == 0
                {
                    out.push(Found {
                        proto: Proto::Modbus,
                        start: s,
                        len: 5,
                        crc_ok: true,
                        bad_block: -1,
                    });
                    s += 5;
                    hit = true;
                }
            } else if modbus_known_function(fc) && (a > 0 || matches!(fc, 5 | 6 | 15 | 16 | 8)) {
                for l in modbus_lengths(&p[s..]) {
                    if l >= 4 && s + l <= n && crc_modbus(&p[s..s + l]) == 0 {
                        out.push(Found {
                            proto: Proto::Modbus,
                            start: s,
                            len: l,
                            crc_ok: true,
                            bad_block: -1,
                        });
                        s += l;
                        hit = true;
                        break;
                    }
                }
            }
        }
        if !hit {
            s += 1;
        }
    }
    if out.is_empty() && (4..=256).contains(&n) && (1..=247).contains(&p[0]) {
        let fc = p[1] as i32;
        let whole = |ok| Found {
            proto: Proto::Modbus,
            start: 0,
            len: n,
            crc_ok: ok,
            bad_block: -1,
        };
        if crc_modbus(p) == 0 {
            // a function this reader does not know: the CRC covers the whole burst
            out.push(whole(true));
        } else if fc & 0x80 == 0 && modbus_known_function(fc) && modbus_lengths(p).contains(&n) {
            out.push(whole(false));
        }
    }
    out
}
