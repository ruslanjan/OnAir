// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! nRF24L01(+) Enhanced ShockBurst (ESB) frames, as the Nordic datasheet describes them (public), and the address
//! sniffer. Port of core/src/nrf24/nrf24_proto.cpp. Bits are sent most significant first:
//!
//!   preamble (0xAA or 0x55, whichever alternates into the first address bit) | address (3..5 bytes) |
//!   packet control field (9 bits: payload length 6, PID 2, NO_ACK 1) | payload (0..32 bytes) | CRC (1 or 2 bytes)
//!
//! The CRC covers address, control field and payload: CRC-16 (CCITT, 0x1021, init 0xFFFF) or CRC-8 (0x07, init 0xFF),
//! bit by bit (the control field is 9 bits, so the frame is not byte aligned).

pub const MIN_ADDR: usize = 3;
pub const MAX_ADDR: usize = 5;
pub const MAX_PAYLOAD: usize = 32;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Frame {
    pub address: Vec<u8>,
    pub pid: u8,
    pub no_ack: bool,
    pub payload: Vec<u8>,
    /// 8 or 16.
    pub crc_bits: u32,
    /// Where the address starts in the bits given to `sniff`.
    pub start_bit: usize,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Candidate {
    pub frame: Frame,
    /// A CRC-8 match: 1 in 256 by chance, needs confirmation.
    pub weak: bool,
}

pub fn crc16(bits: &[u8]) -> u16 {
    let mut c = 0xFFFFu16;
    for &b in bits {
        let top = c & 0x8000 != 0;
        c <<= 1;
        if top != (b != 0) {
            c ^= 0x1021;
        }
    }
    c
}

pub fn crc8(bits: &[u8]) -> u8 {
    let mut c = 0xFFu8;
    for &b in bits {
        let top = c & 0x80 != 0;
        c <<= 1;
        if top != (b != 0) {
            c ^= 0x07;
        }
    }
    c
}

fn put_bits(v: &mut Vec<u8>, x: u32, n: u32) {
    for i in (0..n).rev() {
        v.push(((x >> i) & 1) as u8);
    }
}

fn get_bits(b: &[u8], n: usize) -> u32 {
    b[..n].iter().fold(0, |v, &x| v << 1 | x as u32)
}

/// The bits on air of a frame (preamble first); empty for a frame that cannot be.
pub fn encode(f: &Frame) -> Vec<u8> {
    let mut b = Vec::new();
    if !(MIN_ADDR..=MAX_ADDR).contains(&f.address.len()) || f.payload.len() > MAX_PAYLOAD {
        return b;
    }
    put_bits(&mut b, if f.address[0] >> 7 != 0 { 0xAA } else { 0x55 }, 8);
    let body = b.len();
    for &a in &f.address {
        put_bits(&mut b, a as u32, 8);
    }
    put_bits(&mut b, f.payload.len() as u32, 6);
    put_bits(&mut b, (f.pid & 3) as u32, 2);
    b.push(f.no_ack as u8);
    for &p in &f.payload {
        put_bits(&mut b, p as u32, 8);
    }
    if f.crc_bits == 8 {
        let c = crc8(&b[body..]);
        put_bits(&mut b, c as u32, 8);
    } else {
        let c = crc16(&b[body..]);
        put_bits(&mut b, c as u32, 16);
    }
    b
}

fn span(c: &Candidate) -> (usize, usize) {
    let s = c.frame.start_bit;
    (
        s,
        s + 8 * c.frame.address.len() + 9 + 8 * c.frame.payload.len() + c.frame.crc_bits as usize,
    )
}

/// Every frame in `bits` (the slicer's output of one burst): the address may start at bits 1..16 after a run of
/// alternating preamble bits; every address length 3..5 is tried, and a frame is a candidate when its CRC-16 or CRC-8
/// is right. CRC-16 frames are kept once per place; a CRC-8 candidate is dropped when it overlaps a CRC-16 frame.
pub fn sniff(bits: &[u8]) -> Vec<Candidate> {
    let n = bits.len();
    let mut out = Vec::new();
    let mut c16: Vec<u16> = Vec::new();
    let mut c8: Vec<u8> = Vec::new();
    let mut s = 1;
    while s + 8 * MIN_ADDR + 9 + 8 <= n && s <= 16 {
        let start = s;
        s += 1;
        let mut r = 1;
        while r < start && bits[start - 1 - r] != bits[start - r] {
            r += 1;
        }
        // the preamble is 8 alternating bits (the first may be lost to the slicer), alternating into the address
        if r < 6 || bits[start] == bits[start - 1] {
            continue;
        }
        let max_end = n.min(start + 8 * MAX_ADDR + 9 + 8 * MAX_PAYLOAD + 16);
        c16.clear();
        c8.clear();
        let (mut a, mut b8) = (0xFFFFu16, 0xFFu8);
        c16.push(a);
        c8.push(b8);
        for &bit in &bits[start..max_end] {
            let bit = bit != 0;
            let (t16, t8) = (a & 0x8000 != 0, b8 & 0x80 != 0);
            a <<= 1;
            b8 <<= 1;
            if t16 != bit {
                a ^= 0x1021;
            }
            if t8 != bit {
                b8 ^= 0x07;
            }
            c16.push(a);
            c8.push(b8);
        }
        for l in (MIN_ADDR..=MAX_ADDR).rev() {
            let pcf = start + 8 * l;
            if pcf + 9 > n {
                continue;
            }
            let len = get_bits(&bits[pcf..], 6) as usize;
            if len > MAX_PAYLOAD {
                continue;
            }
            let end = pcf + 9 + 8 * len;
            for cb in [16usize, 8] {
                if end + cb > n || end - start >= c16.len() {
                    continue;
                }
                let ok = if cb == 16 {
                    c16[end - start] as u32 == get_bits(&bits[end..], 16)
                } else {
                    c8[end - start] as u32 == get_bits(&bits[end..], 8)
                };
                if !ok {
                    continue;
                }
                let frame = Frame {
                    address: (0..l)
                        .map(|i| get_bits(&bits[start + 8 * i..], 8) as u8)
                        .collect(),
                    pid: get_bits(&bits[pcf + 6..], 2) as u8,
                    no_ack: bits[pcf + 8] != 0,
                    payload: (0..len)
                        .map(|i| get_bits(&bits[pcf + 9 + 8 * i..], 8) as u8)
                        .collect(),
                    crc_bits: cb as u32,
                    start_bit: start,
                };
                out.push(Candidate {
                    frame,
                    weak: cb == 8,
                });
            }
        }
    }
    let overlaps = |x: &Candidate, y: &Candidate| {
        let (cs, ce) = span(x);
        let (rs, re) = span(y);
        cs < re && rs < ce
    };
    let mut res: Vec<Candidate> = Vec::new();
    for c in out.iter().filter(|c| !c.weak) {
        if !res.iter().any(|r| overlaps(c, r)) {
            res.push(c.clone());
        }
    }
    let n_strong = res.len();
    for c in out.iter().filter(|c| c.weak) {
        if !res[..n_strong].iter().any(|r| overlaps(c, r)) {
            res.push(c.clone());
        }
    }
    res
}

/// "E7E7E7E7E7".
pub fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02X}")).collect()
}

/// Printable ASCII, '.' for the rest.
pub fn printable(b: &[u8]) -> String {
    b.iter()
        .map(|&x| {
            if (32..127).contains(&x) {
                x as char
            } else {
                '.'
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encode_and_sniff() {
        for (addr, crc) in [
            (vec![0xE7u8, 0xE7, 0xE7, 0xE7, 0xE7], 16u32),
            (vec![0x12, 0x34, 0x56], 8),
        ] {
            let f = Frame {
                address: addr.clone(),
                pid: 2,
                no_ack: true,
                payload: b"hello".to_vec(),
                crc_bits: crc,
                start_bit: 0,
            };
            let mut bits = vec![1u8, 0, 1];
            bits.extend(encode(&f));
            bits.extend([0, 1, 1, 0]);
            let c = sniff(&bits);
            let hit = c
                .iter()
                .find(|c| c.frame.address == addr)
                .expect("frame found");
            assert_eq!(hit.frame.payload, b"hello");
            assert_eq!(
                (hit.frame.pid, hit.frame.no_ack, hit.weak),
                (2, true, crc == 8)
            );
        }
        assert!(sniff(&[]).is_empty());
        assert!(encode(&Frame::default()).is_empty());
        // a known value: CRC-16/CCITT-FALSE of "123456789"
        let bits: Vec<u8> = b"123456789"
            .iter()
            .flat_map(|b| (0..8).rev().map(move |i| (b >> i) & 1))
            .collect();
        assert_eq!(crc16(&bits), 0x29B1);
    }
}
