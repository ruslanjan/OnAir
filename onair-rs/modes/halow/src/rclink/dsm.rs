// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Spektrum DSM2 / DSMX (Cypress CYRF6936 64 chip 8DR DSSS at 1 Mchip/s): PN codes, despreading, the data packet, the DSMX hop list.
//! Port of core/src/rclink/rc_dsm.cpp. Sources: DIY-Multiprotocol-TX-Module DSM.ino / DSM_cyrf6936.ino (Pascal Langer and
//! contributors, GPL-3.0: the DSM_pncodes table below is copied as data, code selection, packet layout, DSMX channel list);
//! gr-dsmx-rc (L. Cardoso, GPL-3.0: how a symbol carries a byte, SOP and body order); the CYRF6936 datasheet. The over-the-air CRC is
//! not published, so it is not checked: a packet is taken when all symbols despread within the limit and the words pass a format check.

use super::proto::{DSM, Decoded};

const PN: [[u8; 8]; 41] = [
    [0x83, 0xF7, 0xA8, 0x2D, 0x7A, 0x44, 0x64, 0xD3],
    [0x3F, 0x2C, 0x4E, 0xAA, 0x71, 0x48, 0x7A, 0xC9],
    [0x17, 0xFF, 0x9E, 0x21, 0x36, 0x90, 0xC7, 0x82],
    [0xBC, 0x5D, 0x9A, 0x5B, 0xEE, 0x7F, 0x42, 0xEB],
    [0x24, 0xF5, 0xDD, 0xF8, 0x7A, 0x77, 0x74, 0xE7],
    [0x3D, 0x70, 0x7C, 0x94, 0xDC, 0x84, 0xAD, 0x95],
    [0x1E, 0x6A, 0xF0, 0x37, 0x52, 0x7B, 0x11, 0xD4],
    [0x62, 0xF5, 0x2B, 0xAA, 0xFC, 0x33, 0xBF, 0xAF],
    [0x40, 0x56, 0x32, 0xD9, 0x0F, 0xD9, 0x5D, 0x97],
    [0x8E, 0x4A, 0xD0, 0xA9, 0xA7, 0xFF, 0x20, 0xCA],
    [0x4C, 0x97, 0x9D, 0xBF, 0xB8, 0x3D, 0xB5, 0xBE],
    [0x0C, 0x5D, 0x24, 0x30, 0x9F, 0xCA, 0x6D, 0xBD],
    [0x50, 0x14, 0x33, 0xDE, 0xF1, 0x78, 0x95, 0xAD],
    [0x0C, 0x3C, 0xFA, 0xF9, 0xF0, 0xF2, 0x10, 0xC9],
    [0xF4, 0xDA, 0x06, 0xDB, 0xBF, 0x4E, 0x6F, 0xB3],
    [0x9E, 0x08, 0xD1, 0xAE, 0x59, 0x5E, 0xE8, 0xF0],
    [0xC0, 0x90, 0x8F, 0xBB, 0x7C, 0x8E, 0x2B, 0x8E],
    [0x80, 0x69, 0x26, 0x80, 0x08, 0xF8, 0x49, 0xE7],
    [0x7D, 0x2D, 0x49, 0x54, 0xD0, 0x80, 0x40, 0xC1],
    [0xB6, 0xF2, 0xE6, 0x1B, 0x80, 0x5A, 0x36, 0xB4],
    [0x42, 0xAE, 0x9C, 0x1C, 0xDA, 0x67, 0x05, 0xF6],
    [0x9B, 0x75, 0xF7, 0xE0, 0x14, 0x8D, 0xB5, 0x80],
    [0xBF, 0x54, 0x98, 0xB9, 0xB7, 0x30, 0x5A, 0x88],
    [0x35, 0xD1, 0xFC, 0x97, 0x23, 0xD4, 0xC9, 0x88],
    [0xE1, 0xD6, 0x31, 0x26, 0x5F, 0xBD, 0x40, 0x93],
    [0xDC, 0x68, 0x08, 0x99, 0x97, 0xAE, 0xAF, 0x8C],
    [0xC3, 0x0E, 0x01, 0x16, 0x0E, 0x32, 0x06, 0xBA],
    [0xE0, 0x83, 0x01, 0xFA, 0xAB, 0x3E, 0x8F, 0xAC],
    [0x5C, 0xD5, 0x9C, 0xB8, 0x46, 0x9C, 0x7D, 0x84],
    [0xF1, 0xC6, 0xFE, 0x5C, 0x9D, 0xA5, 0x4F, 0xB7],
    [0x58, 0xB5, 0xB3, 0xDD, 0x0E, 0x28, 0xF1, 0xB0],
    [0x5F, 0x30, 0x3B, 0x56, 0x96, 0x45, 0xF4, 0xA1],
    [0x03, 0xBC, 0x6E, 0x8A, 0xEF, 0xBD, 0xFE, 0xF8],
    [0x88, 0x17, 0x13, 0x3B, 0x2D, 0xBF, 0x06, 0xD6],
    [0xF1, 0x94, 0x30, 0x21, 0xA1, 0x1C, 0x88, 0xA9],
    [0xD0, 0xD2, 0x8E, 0xBC, 0x82, 0x2F, 0xE3, 0xB4],
    [0x8C, 0xFA, 0x47, 0x9B, 0x83, 0xA5, 0x66, 0xD0],
    [0x07, 0xBD, 0x9F, 0x26, 0xC8, 0x31, 0x0F, 0xB8],
    [0xEF, 0x03, 0x95, 0x89, 0xB4, 0x71, 0x61, 0x9D],
    [0x40, 0xBA, 0x97, 0xD5, 0x86, 0x4F, 0xCC, 0xD1],
    [0xD7, 0xA1, 0x54, 0xB1, 0x5E, 0x89, 0xAE, 0x86],
];

fn code64(idx: usize) -> u64 {
    u64::from_le_bytes(PN[idx])
}
fn block_of(row: usize) -> usize {
    if row == 0 { 4 } else { row - 1 }
}
/// Chip j of the result = chip (j + s) of c.
fn rot(c: u64, s: u32) -> u64 {
    c.rotate_right(s)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DsmCodes {
    pub sop: u64,
    pub data0: u64,
    pub data1: u64,
}

/// pn row 0..4, SOP column 0..7 (bit j = chip j, sent first).
pub fn dsm_codes(row: usize, sop_col: usize) -> DsmCodes {
    let b = block_of(row % 5) * 8;
    let c = sop_col & 7;
    DsmCodes {
        sop: code64(b + c),
        data0: code64(b + 7 - c),
        data1: code64(b + 8 - c),
    }
}

pub fn dsm_symbol(k: &DsmCodes, v: u8) -> u64 {
    let c = rot(
        if v & 0x80 != 0 { k.data1 } else { k.data0 },
        u32::from(v & 63),
    );
    if v & 0x40 != 0 { c } else { !c }
}

/// The byte whose symbol is closest, and its chip errors.
pub fn dsm_despread(k: &DsmCodes, chips: u64) -> (u8, u32) {
    let (mut best, mut bv) = (99, 0u8);
    for code in 0..2u8 {
        let base = if code == 1 { k.data1 } else { k.data0 };
        for s in 0..64u8 {
            let e = (rot(base, u32::from(s)) ^ chips).count_ones();
            if e < best {
                best = e;
                bv = code << 7 | 0x40 | s;
            }
            if 64 - e < best {
                best = 64 - e;
                bv = code << 7 | s;
            }
        }
    }
    (bv, best)
}

/// CRC-16 0x8005 with a seed (the generator's choice; never checked).
pub fn dsm_crc(p: &[u8], seed: u16) -> u16 {
    let mut c = seed;
    for &b in p {
        c ^= u16::from(b) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x8005
            } else {
                c << 1
            };
        }
    }
    c
}

pub fn dsm_sop_column(id: &[u8; 4]) -> usize {
    (usize::from(id[0]) + usize::from(id[1]) + usize::from(id[2]) + 2) & 7
}
pub fn dsm_pn_row(rf: i32, dsmx: bool) -> usize {
    (if dsmx { rf - 2 } else { rf }).rem_euclid(5) as usize
}

/// The 23 hop channels of a DSMX transmitter (2400 + n MHz).
pub fn dsmx_channels(id: &[u8; 4]) -> Vec<i32> {
    let mut ch: Vec<i32> = Vec::new();
    let mut t = !u32::from_be_bytes(*id);
    while ch.len() < 23 {
        t = t.wrapping_mul(0x0019_660D).wrapping_add(0x3C6E_F35F);
        let next = ((t >> 8) % 0x49) as i32 + 3;
        if (next ^ i32::from(id[3])) & 1 != 0 || ch.contains(&next) {
            continue;
        }
        let lo = ch.iter().filter(|&&c| c <= 27).count();
        let mid = ch.iter().filter(|&&c| (28..=51).contains(&c)).count();
        let hi = ch.len() - lo - mid;
        if (next < 28 && lo < 8) || ((28..52).contains(&next) && mid < 7) || (next >= 52 && hi < 8)
        {
            ch.push(next);
        }
    }
    ch
}

/// The 16 byte data packet; idx[i] < 0: an unused word.
pub fn dsm_data_packet(
    id: &[u8; 4],
    dsmx: bool,
    upper: bool,
    bits: u32,
    idx: &[i32; 7],
    val: &[u16; 7],
) -> Vec<u8> {
    let mut p = vec![0u8; 16];
    p[0] = if dsmx { id[2] } else { !id[2] };
    p[1] = if dsmx { id[3] } else { !id[3] };
    for i in 0..7 {
        let v: u16 = if idx[i] >= 0 {
            (if upper && i == 0 { 0x8000 } else { 0 })
                | (idx[i] as u16) << bits
                | (val[i] & ((1 << bits) - 1))
        } else {
            0xFFFF
        };
        p[2 + 2 * i..4 + 2 * i].copy_from_slice(&v.to_be_bytes());
    }
    p
}

/// The chips of a packet: preamble 33 33 04, SOP code and complement, length, packet, CRC.
pub fn dsm_chips(k: &DsmCodes, packet: &[u8], crc_seed: u16) -> Vec<u8> {
    let mut c = Vec::new();
    let put = |c: &mut Vec<u8>, s: u64| c.extend((0..64).map(|j| (s >> j & 1) as u8));
    for b in [0x33u8, 0x33, 0x04] {
        c.extend((0..8).map(|j| b >> j & 1));
    }
    put(&mut c, k.sop);
    put(&mut c, !k.sop);
    let mut body = vec![packet.len() as u8];
    body.extend_from_slice(packet);
    let crc = dsm_crc(&body, crc_seed);
    body.extend_from_slice(&crc.to_be_bytes());
    for v in body {
        put(&mut c, dsm_symbol(k, v));
    }
    c
}

/// The 16 despread data bytes; rf channel and pn row (None: unknown) tell DSM2 from DSMX.
pub fn dsm_parse(p: &[u8], rf: Option<i32>, row: Option<usize>) -> Decoded {
    let mut d = Decoded {
        proto: DSM,
        ..Decoded::default()
    };
    if p.len() < 16 {
        return d;
    }
    let w: Vec<u16> = (0..7)
        .map(|i| u16::from(p[2 + 2 * i]) << 8 | u16::from(p[3 + 2 * i]))
        .collect();
    let mut bits = 0;
    let mut used = 0;
    for b in [11u32, 10] {
        let (mut ok, mut seen, mut u) = (true, 0u32, 0);
        for (i, &wi) in w.iter().enumerate() {
            if wi == 0xFFFF {
                continue;
            }
            let x = if i == 0 { wi & 0x7FFF } else { wi };
            if x & 0x8000 != 0 {
                ok = false;
                break;
            }
            let ix = u32::from(x) >> b;
            if ix > 12 || seen >> ix & 1 != 0 {
                ok = false;
            }
            seen |= 1 << ix.min(31);
            u += 1;
        }
        if ok && u >= 3 {
            bits = b;
            used = u;
            break;
        }
    }
    if bits == 0 {
        return d;
    }
    d.ok = true;
    d.id = format!("{:02X}{:02X}", p[0], p[1]);
    let kind = match (rf, row) {
        (Some(rf), Some(row)) if dsm_pn_row(rf, true) == row => "DSMX",
        (Some(rf), Some(row)) if dsm_pn_row(rf, false) == row => "DSM2",
        _ => "DSM",
    };
    d.kind = format!("{kind} channels");
    let s: Vec<String> = w
        .iter()
        .filter(|&&x| x != 0xFFFF)
        .map(|&x| {
            let x = x & 0x7FFF;
            format!("ch{} {}", (x >> bits) + 1, x & ((1 << bits) - 1))
        })
        .collect();
    d.detail = format!(
        "{} ({bits} bit, {used} words{}); CRC not checked",
        s.join(" "),
        if w[0] & 0x8000 != 0 {
            ", second frame"
        } else {
            ""
        }
    );
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_and_packets() {
        let mut r = crate::util::Rng::new(39);
        for row in 0..5 {
            for col in 0..8 {
                let k = dsm_codes(row, col);
                for v in 0..=255u8 {
                    let s = dsm_symbol(&k, v);
                    assert_eq!(dsm_despread(&k, s), (v, 0));
                    let mut n = s;
                    let mut flipped = 0;
                    while flipped < 8 {
                        let j = r.next_u32() % 64;
                        if (n ^ s) >> j & 1 == 0 {
                            n ^= 1 << j;
                            flipped += 1;
                        }
                    }
                    assert_eq!(dsm_despread(&k, n).0, v);
                }
            }
        }
        let id = [0x12, 0x34, 0x56, 0x79];
        let hops = dsmx_channels(&id);
        assert_eq!(hops.len(), 23);
        assert!(
            hops.iter()
                .all(|&c| (3..=75).contains(&c) && (c ^ 0x79) & 1 == 0)
        );
        let ix = [1, 5, 2, 3, 0, 4, -1];
        let val = [0x156, 0x400, 0x6AA, 0x400, 0x300, 0x500, 0];
        let d = dsm_parse(
            &dsm_data_packet(&id, true, false, 11, &ix, &val),
            None,
            None,
        );
        assert!(
            d.ok && d.id == "5679"
                && d.detail.starts_with(
                    "ch2 342 ch6 1024 ch3 1706 ch4 1024 ch1 768 ch5 1280 (11 bit, 6 words"
                ),
            "{d:?}"
        );
        let mut junk = [0u8; 16];
        let mut acc = 0;
        for _ in 0..2000 {
            junk.iter_mut().for_each(|b| *b = r.next_u32() as u8);
            acc += usize::from(dsm_parse(&junk, None, None).ok);
        }
        assert!(acc < 20, "{acc}");
    }
}
