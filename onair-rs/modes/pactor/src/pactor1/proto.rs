// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PACTOR-I packet layer (port of core/src/pactor/pactor_proto.cpp), from the public descriptions (ARRL "PACTOR",
//! SCS / Wavecom / amateur articles).
//!
//! Given by the public descriptions: FSK with 200 Hz shift at 100 or 200 baud, a cycle of 1.25 s (packet 0.96 s,
//! pause 0.17 s, 12-bit control signal at 100 baud 0.12 s), packet = header byte (55 hex, inverted with every new
//! information packet) + 8 (100 baud) or 20 (200 baud) data bytes + status byte + CRC-16 (CCITT) over everything
//! except the header; control signals CS1 = 4D5, CS2 = AB2, CS3 = 34B, CS4 = D2C; Huffman or plain ASCII; connect
//! packets carry the called callsign padded with 0F hex.
//!
//! ASSUMED (not in the public texts): the bit positions in the status byte, the CRC start value and bit order, which
//! bit of a byte goes first, and the Huffman table beyond the printed examples.

pub const CYCLE_SEC: f64 = 1.25;
pub const CS_START_SEC: f64 = 1.13;
pub const DATA_SLOW: usize = 8;
pub const DATA_FAST: usize = 20;
pub const BITS_SLOW: usize = 96;
pub const BITS_FAST: usize = 192;
pub const HEADER_A: u8 = 0x55;
pub const HEADER_B: u8 = 0xAA;
/// CS1 acknowledge, CS2 reject / busy, CS3 changeover, CS4 speed change.
pub const CS: [u16; 4] = [0x4D5, 0xAB2, 0x34B, 0xD2C];
pub const CALL_PAD: u8 = 0x0F;

/// CRC-16 CCITT (x^16 + x^12 + x^5 + 1), start FFFF, most significant bit first.
pub fn crc16(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in p {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Status {
    pub count: u8,
    pub huffman: bool,
    pub break_in: bool,
    pub qrt: bool,
}

/// Bits 0-1 count, 2 Huffman, 3 break-in, 4 QRT (assumed layout).
pub fn status_byte(s: &Status) -> u8 {
    (s.count & 3)
        | if s.huffman { 4 } else { 0 }
        | if s.break_in { 8 } else { 0 }
        | if s.qrt { 16 } else { 0 }
}

pub fn status_parse(b: u8) -> Status {
    Status {
        count: b & 3,
        huffman: b & 4 != 0,
        break_in: b & 8 != 0,
        qrt: b & 16 != 0,
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Packet {
    pub header: u8,
    /// 8 or 20 bytes.
    pub data: Vec<u8>,
    pub status: u8,
}

impl Packet {
    pub fn is_fast(&self) -> bool {
        self.data.len() == DATA_FAST
    }
}

/// Bytes to bits, least significant bit first.
pub fn bytes_to_bits(b: &[u8]) -> Vec<u8> {
    b.iter()
        .flat_map(|&x| (0..8).map(move |k| (x >> k) & 1))
        .collect()
}

/// Bits (LSB first) to whole bytes.
pub fn bits_to_bytes(bits: &[u8]) -> Vec<u8> {
    let mut b = vec![0u8; bits.len() / 8];
    for i in 0..b.len() * 8 {
        if bits[i] != 0 {
            b[i / 8] |= 1 << (i % 8);
        }
    }
    b
}

/// The bits as sent: every byte LSB first, the CRC high byte first.
pub fn packet_bits(p: &Packet) -> Vec<u8> {
    let mut body = p.data.clone();
    body.push(p.status);
    let c = crc16(&body);
    let mut all = vec![p.header];
    all.extend_from_slice(&body);
    all.push((c >> 8) as u8);
    all.push(c as u8);
    bytes_to_bits(&all)
}

/// A received packet that passed its CRC.
pub struct Parsed {
    pub packet: Packet,
    /// Bit errors of the header against 55 / AA.
    pub header_err: u32,
    /// 0 plain CRC, 1 complemented.
    pub crc_mode: u8,
}

/// Checks a received bit string (96 or 192 hard bits).
pub fn packet_parse(bits: &[u8]) -> Option<Parsed> {
    if bits.len() != BITS_SLOW && bits.len() != BITS_FAST {
        return None;
    }
    let b = bits_to_bytes(bits);
    let n = b.len();
    let he = (b[0] ^ HEADER_A)
        .count_ones()
        .min((b[0] ^ HEADER_B).count_ones());
    let rx = ((b[n - 2] as u16) << 8) | b[n - 1] as u16;
    let c = crc16(&b[1..n - 2]);
    let mode = if rx == c {
        0
    } else if rx == !c {
        1
    } else {
        return None;
    };
    Some(Parsed {
        packet: Packet {
            header: b[0],
            data: b[1..n - 3].to_vec(),
            status: b[n - 3],
        },
        header_err: he,
        crc_mode: mode,
    })
}

/// 12-bit control signal n (1 .. 4), first bit sent = most significant.
pub fn cs_bits(n: usize) -> Vec<u8> {
    if !(1..=4).contains(&n) {
        return Vec::new();
    }
    (0..12)
        .rev()
        .map(|k| ((CS[n - 1] >> k) & 1) as u8)
        .collect()
}

/// The nearest control signal (1 .. 4) and its distance; n = 0 when none is within 2 bit errors.
pub fn cs_match(bits12: &[u8]) -> (usize, u32) {
    let (mut best, mut bd) = (0usize, 99u32);
    for n in 1..=4 {
        let d = (0..12)
            .filter(|&k| (bits12[k] & 1) as u16 != (CS[n - 1] >> (11 - k)) & 1)
            .count() as u32;
        if d < bd {
            bd = d;
            best = n;
        }
    }
    (if bd <= 2 { best } else { 0 }, bd)
}

/// Callsign packet data: up to 8 characters padded with 0F.
pub fn call_data(call: &str) -> Vec<u8> {
    let mut d: Vec<u8> = call.bytes().take(8).collect();
    d.resize(8, CALL_PAD);
    d
}

/// A callsign of 3 .. 7 characters padded with 0F.
pub fn call_parse(d: &[u8]) -> Option<String> {
    if d.len() < 8 {
        return None;
    }
    let ok = |c: u8| c.is_ascii_digit() || c.is_ascii_uppercase() || c == b'-' || c == b'/';
    let n = d[..8].iter().take_while(|&&c| ok(c)).count();
    if !(3..8).contains(&n) || d[n..8].iter().any(|&c| c != CALL_PAD) {
        return None;
    }
    Some(String::from_utf8_lossy(&d[..n]).into_owned())
}

/// The Huffman entries the public ARRL description prints as examples (character, code bits in sending order).
/// The rest of the table is not known here; a code that is not in it stops the decoder with '~'.
const HUFF: &[(u8, &str)] = &[
    (b' ', "10"),
    (b'e', "011"),
    (b't', "00000"),
    (b's', "00100"),
    (b'a', "01000"),
    (13, "001100"),
    (10, "001101"),
];

/// Huffman bits of a text; None when a character is not in the table.
pub fn huff_encode(text: &str) -> Option<Vec<u8>> {
    let mut bits = Vec::new();
    for c in text.bytes() {
        let (_, code) = HUFF.iter().find(|(ch, _)| *ch == c)?;
        bits.extend(code.bytes().map(|b| (b == b'1') as u8));
    }
    Some(bits)
}

/// Huffman text from bits in sending order (a code the table does not know ends it with '~').
pub fn huff_decode(bits: &[u8]) -> String {
    let max_len = HUFF.iter().map(|(_, c)| c.len()).max().unwrap_or(1);
    let mut out = String::new();
    let mut cur = String::new();
    for &b in bits {
        cur.push(if b != 0 { '1' } else { '0' });
        if let Some((ch, _)) = HUFF.iter().find(|(_, c)| *c == cur) {
            match *ch {
                13 => {}
                10 => out.push('\n'),
                c => out.push(c as char),
            }
            cur.clear();
        } else if cur.len() >= max_len {
            out.push('~');
            return out;
        }
    }
    out
}

/// Printable ASCII, line ends as '\n', others '.'.
pub fn ascii_text(data: &[u8]) -> String {
    data.iter()
        .map(|&c| match c {
            b'\n' | b'\r' => '\n',
            0x20..=0x7E => c as char,
            _ => '.',
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packet_roundtrip() {
        let p = Packet {
            header: HEADER_B,
            data: b"HELLO WORLD 12345678".to_vec(),
            status: 0x05,
        };
        let bits = packet_bits(&p);
        assert_eq!(bits.len(), BITS_FAST);
        let r = packet_parse(&bits).unwrap();
        assert_eq!(r.packet, p);
        assert_eq!(r.header_err, 0);
        let mut bad = bits.clone();
        bad[40] ^= 1;
        assert!(packet_parse(&bad).is_none());
    }

    #[test]
    fn cs_and_calls() {
        for n in 1..=4 {
            let mut b = cs_bits(n);
            assert_eq!(cs_match(&b), (n, 0));
            b[3] ^= 1;
            assert_eq!(cs_match(&b).0, n);
        }
        assert_eq!(call_parse(&call_data("LY1XYZ")).as_deref(), Some("LY1XYZ"));
        assert!(call_parse(b"HELLO WO").is_none());
        let bits = huff_encode("tea set").unwrap();
        assert_eq!(huff_decode(&bits), "tea set");
    }
}
