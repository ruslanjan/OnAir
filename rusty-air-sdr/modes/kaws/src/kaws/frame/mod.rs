// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAWS framing (spec KAWS-SPEC-v0.1 section 5), ported from `core/src/kaws/kaws_frame.cpp`: callsign (base 40, 9 characters, 48 bits), grid (6
//! characters, 25 bits), the 6-bit text alphabet, block packing (8-bit block header + payload + CRC-16), the short and full beacon, the chat message,
//! the ack and the data frame. Bits are one per byte, MSB first.

use rusty_air_sdr_kaws::crc::{crc16_bits, crc24};

pub type Bits = Vec<u8>;

/// Writes bit fields MSB first.
#[derive(Default)]
pub struct BitWriter {
    pub bits: Bits,
}

impl BitWriter {
    pub fn put(&mut self, v: u64, n: u32) {
        for i in (0..n).rev() {
            self.bits.push(((v >> i) & 1) as u8);
        }
    }
    pub fn pad(&mut self, total: usize) {
        if self.bits.len() < total {
            self.bits.resize(total, 0);
        }
    }
}

/// Reads bit fields MSB first; past the end it reads zeros.
pub struct BitReader<'a> {
    b: &'a [u8],
    pub pos: usize,
}

impl<'a> BitReader<'a> {
    pub fn new(b: &'a [u8], at: usize) -> Self {
        BitReader { b, pos: at }
    }
    pub fn get(&mut self, n: u32) -> u64 {
        let mut r = 0u64;
        for _ in 0..n {
            let bit = self.b.get(self.pos).map_or(0, |v| u64::from(v & 1));
            r = (r << 1) | bit;
            self.pos += 1;
        }
        r
    }
}

const CALL_ALPHABET: &[u8; 40] = b" ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-/.";
pub const CALL_CHARS: usize = 9;
const MASK48: u64 = (1 << 48) - 1;

fn call_index(c: u8) -> Option<u64> {
    let c = c.to_ascii_uppercase();
    CALL_ALPHABET.iter().position(|&a| a == c).map(|i| i as u64)
}

/// 1..9 characters of the callsign alphabet (lower case folded), not blank.
pub fn callsign_valid(cs: &str) -> bool {
    if cs.is_empty() || cs.len() > CALL_CHARS {
        return false;
    }
    let mut any = false;
    for c in cs.bytes() {
        match call_index(c) {
            None => return false,
            Some(i) => any |= i != 0,
        }
    }
    any
}

/// Base 40, first character most significant; None for an invalid callsign.
pub fn callsign_encode(cs: &str) -> Option<u64> {
    if !callsign_valid(cs) {
        return None;
    }
    let b = cs.as_bytes();
    let mut v = 0u64;
    for i in 0..CALL_CHARS {
        let d = b.get(i).and_then(|&c| call_index(c)).unwrap_or(0);
        v = v * 40 + d;
    }
    Some(v)
}

pub fn callsign_decode(mut v: u64) -> String {
    let mut buf = [b' '; CALL_CHARS];
    for i in (0..CALL_CHARS).rev() {
        buf[i] = CALL_ALPHABET[(v % 40) as usize];
        v /= 40;
    }
    String::from_utf8_lossy(&buf).trim_end().to_string()
}

/// 22-bit recipient hash: FNV-1a over the 9 padded characters, xor-folded.
pub fn recipient_hash(cs: &str) -> u32 {
    let b = cs.as_bytes();
    let mut h: u32 = 2_166_136_261;
    for i in 0..CALL_CHARS {
        let c = b.get(i).map_or(b' ', |c| c.to_ascii_uppercase());
        h ^= u32::from(c);
        h = h.wrapping_mul(16_777_619);
    }
    (h ^ (h >> 22)) & 0x3F_FFFF
}

/// AA00AA, 18 662 400 values.
pub fn grid_encode(g: &str) -> Option<u32> {
    let b = g.as_bytes();
    if b.len() != 6 {
        return None;
    }
    let up = |c: u8| i32::from(c.to_ascii_uppercase());
    let (a, bb, c, d, e, f) = (
        up(b[0]) - 65,
        up(b[1]) - 65,
        i32::from(b[2]) - 48,
        i32::from(b[3]) - 48,
        up(b[4]) - 65,
        up(b[5]) - 65,
    );
    if !(0..18).contains(&a)
        || !(0..18).contains(&bb)
        || !(0..10).contains(&c)
        || !(0..10).contains(&d)
        || !(0..24).contains(&e)
        || !(0..24).contains(&f)
    {
        return None;
    }
    Some((((((a * 18 + bb) * 10 + c) * 10 + d) * 24 + e) * 24 + f) as u32)
}

pub fn grid_decode(mut v: u32) -> String {
    if v >= 18_662_400 {
        return String::new();
    }
    let f = v % 24;
    v /= 24;
    let e = v % 24;
    v /= 24;
    let d = v % 10;
    v /= 10;
    let c = v % 10;
    v /= 10;
    let b = v % 18;
    let a = v / 18;
    [
        b'A' + a as u8,
        b'A' + b as u8,
        b'0' + c as u8,
        b'0' + d as u8,
        b'A' + e as u8,
        b'A' + f as u8,
    ]
    .iter()
    .map(|&c| c as char)
    .collect()
}

/// Centre of a 6-character grid square (latitude, longitude).
pub fn grid_center(g: &str) -> Option<(f64, f64)> {
    let b = g.as_bytes();
    grid_encode(g)?;
    let up = |c: u8| f64::from(c.to_ascii_uppercase() - b'A');
    let lon =
        -180.0 + up(b[0]) * 20.0 + f64::from(b[2] - b'0') * 2.0 + (up(b[4]) + 0.5) * (2.0 / 24.0);
    let lat = -90.0 + up(b[1]) * 10.0 + f64::from(b[3] - b'0') + (up(b[5]) + 0.5) * (1.0 / 24.0);
    Some((lat, lon))
}

const TEXT: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 .,?!/-:@+'\"()%#=;*&$<>[]_|~";

pub fn text_code(c: char) -> u64 {
    let c = c.to_ascii_uppercase();
    TEXT.iter().position(|&t| t as char == c).unwrap_or(39) as u64 // 39 = '?'
}

pub fn text_char(code: u64) -> char {
    TEXT.get(code as usize).map_or('?', |&c| c as char)
}

// ---------------------------------------------------------------- blocks

pub const BLOCK_HEADER_BITS: usize = 8;
pub const BLOCK_CRC_BITS: usize = 16;
pub const BLOCK_OVERHEAD: usize = BLOCK_HEADER_BITS + BLOCK_CRC_BITS;
pub const MAX_BLOCKS: usize = 16;

/// A block of exactly K bits: [msgId 4][index 4][payload zero padded to K - 24][CRC-16].
pub fn make_block(k: usize, msg_id: u8, index: u8, payload: &[u8]) -> Option<Bits> {
    if k < BLOCK_OVERHEAD || payload.len() > k - BLOCK_OVERHEAD || msg_id > 15 || index > 15 {
        return None;
    }
    let mut w = BitWriter::default();
    w.put(u64::from(msg_id), 4);
    w.put(u64::from(index), 4);
    w.bits.extend_from_slice(payload);
    w.pad(k - BLOCK_CRC_BITS);
    let c = crc16_bits(&w.bits);
    w.put(u64::from(c), 16);
    Some(w.bits)
}

/// Checks the CRC; returns (msgId, index, payload of K - 24 bits).
pub fn parse_block(k: usize, block: &[u8]) -> Option<(u8, u8, Bits)> {
    if block.len() != k || k < BLOCK_OVERHEAD {
        return None;
    }
    let c = crc16_bits(&block[..k - BLOCK_CRC_BITS]);
    let got = BitReader::new(block, k - 16).get(16) as u16;
    if c != got {
        return None;
    }
    let mut r = BitReader::new(block, 0);
    let id = r.get(4) as u8;
    let ix = r.get(4) as u8;
    Some((
        id,
        ix,
        block[BLOCK_HEADER_BITS..k - BLOCK_CRC_BITS].to_vec(),
    ))
}

/// Split a message over blocks of K bits; empty when it needs more than 16.
pub fn split_message(k: usize, msg_id: u8, msg: &[u8]) -> Vec<Bits> {
    let usable = k.saturating_sub(BLOCK_OVERHEAD);
    if usable == 0 {
        return Vec::new();
    }
    let nb = msg.len().div_ceil(usable).max(1);
    if nb > MAX_BLOCKS {
        return Vec::new();
    }
    let mut out = Vec::new();
    for b in 0..nb {
        let pl = &msg[(b * usable).min(msg.len())..((b + 1) * usable).min(msg.len())];
        match make_block(k, msg_id, b as u8, pl) {
            Some(x) => out.push(x),
            None => return Vec::new(),
        }
    }
    out
}

/// Reassembles messages from blocks (the receive half of `kaws_arq.cpp`; this receiver sends no acks).
#[derive(Default)]
pub struct Reassembly {
    msgs: std::collections::BTreeMap<u8, (usize, std::collections::BTreeMap<u8, Bits>)>,
}

impl Reassembly {
    /// A block with a good CRC; returns its message id.
    pub fn on_block(&mut self, k: usize, block: &[u8]) -> Option<u8> {
        let (id, ix, pl) = parse_block(k, block)?;
        let m = self.msgs.entry(id).or_default();
        if m.0 != k {
            // a profile change restarts the message at the new block size
            m.0 = k;
            m.1.clear();
        }
        m.1.insert(ix, pl);
        Some(id)
    }

    /// The whole message when blocks 0, 1, ... joined reach the length its header gives.
    pub fn message(&self, id: u8) -> Option<Bits> {
        let (_, pl) = self.msgs.get(&id)?;
        let mut joined = Bits::new();
        for i in 0..MAX_BLOCKS as u8 {
            joined.extend_from_slice(pl.get(&i)?);
            let bits = expected_message_bits(&joined);
            if bits > 0 && joined.len() >= bits {
                joined.truncate(bits);
                return Some(joined);
            }
        }
        None
    }

    pub fn forget(&mut self, id: u8) {
        self.msgs.remove(&id);
    }

    pub fn clear(&mut self) {
        self.msgs.clear();
    }
}

mod messages;
#[cfg(test)]
mod tests;

pub use messages::*;
