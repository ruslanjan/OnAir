// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAWS framing (spec KAWS-SPEC-v0.1 section 5), ported from `core/src/kaws/kaws_frame.cpp`: callsign (base 40, 9 characters, 48 bits), grid (6
//! characters, 25 bits), the 6-bit text alphabet, block packing (8-bit block header + payload + CRC-16), the short and full beacon, the chat message,
//! the ack and the data frame. Bits are one per byte, MSB first.

use onair_kaws::crc::{crc16_bits, crc24};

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

// ---------------------------------------------------------------- frames

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameType {
    BeaconShort = 0,
    Chat = 1,
    BeaconFull = 2,
    Data = 3,
}

pub const VERSION: u64 = 1;

fn put_header(w: &mut BitWriter, t: FrameType) {
    w.put(VERSION, 2);
    w.put(t as u64, 3);
}

pub fn frame_type_of(p: &[u8]) -> Option<FrameType> {
    let mut r = BitReader::new(p, 0);
    r.get(2);
    match r.get(3) {
        0 => Some(FrameType::BeaconShort),
        1 => Some(FrameType::Chat),
        2 => Some(FrameType::BeaconFull),
        3 => Some(FrameType::Data),
        _ => None,
    }
}

/// Total message length in bits from the start of a message (0 when it cannot be told yet or is not a frame).
pub fn expected_message_bits(p: &[u8]) -> usize {
    if p.len() < 5 {
        return 0;
    }
    let mut r = BitReader::new(p, 0);
    if r.get(2) != VERSION {
        return 0;
    }
    match r.get(3) {
        0 => 104,
        2 => {
            if p.len() < 147 {
                return 0;
            }
            147 + 6 * BitReader::new(p, 143).get(4) as usize
        }
        1 => {
            if p.len() < 8 {
                return 0;
            }
            let fl = r.get(3);
            let hdr = 8 + 48 + if (fl >> 1) & 1 == 1 { 48 } else { 22 } + 8 + 8 + 7;
            if p.len() < hdr {
                return 0;
            }
            let n = BitReader::new(p, hdr - 7).get(7) as usize;
            hdr + n * if (fl >> 2) & 1 == 1 { 8 } else { 6 }
        }
        3 => {
            if p.len() < 21 {
                return 0;
            }
            5 + 16 + BitReader::new(p, 5).get(16) as usize * 8 + 24
        }
        _ => 0,
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct BeaconShort {
    pub call: String,
    pub grid: String,
    /// 0..63, EIRP dBm = -40 + 0.5 x value.
    pub power_step: u32,
    pub fine_lat: u32,
    pub fine_lon: u32,
    pub link_quality: u32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct BeaconFull {
    pub call: String,
    pub grid: String,
    pub lat: f64,
    pub lon: f64,
    pub power_step: u32,
    pub link_quality: u32,
    pub text: String,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Chat {
    pub from: String,
    pub to: String,
    pub first_message: bool,
    pub utf8: bool,
    pub more: bool,
    pub seq: u8,
    pub ack_ref: u8,
    pub text: String,
    pub to_hash: u32,
}

pub fn encode_beacon_short(b: &BeaconShort) -> Bits {
    let mut w = BitWriter::default();
    put_header(&mut w, FrameType::BeaconShort);
    w.put(callsign_encode(&b.call).unwrap_or(0) & MASK48, 48);
    w.put(u64::from(grid_encode(&b.grid).unwrap_or(0)), 25);
    w.put(u64::from(b.power_step.min(63)), 6);
    w.put(u64::from(b.fine_lat.min(63)), 6);
    w.put(u64::from(b.fine_lon.min(63)), 6);
    w.put(u64::from(b.link_quality.min(255)), 8);
    w.bits
}

pub fn decode_beacon_short(p: &[u8]) -> Option<BeaconShort> {
    if p.len() < 104 {
        return None;
    }
    let mut r = BitReader::new(p, 0);
    if r.get(2) != VERSION || r.get(3) != FrameType::BeaconShort as u64 {
        return None;
    }
    let call = callsign_decode(r.get(48));
    let grid = grid_decode(r.get(25) as u32);
    let b = BeaconShort {
        call,
        grid,
        power_step: r.get(6) as u32,
        fine_lat: r.get(6) as u32,
        fine_lon: r.get(6) as u32,
        link_quality: r.get(8) as u32,
    };
    (callsign_valid(&b.call) && !b.grid.is_empty()).then_some(b)
}

pub fn encode_beacon_full(b: &BeaconFull) -> Bits {
    let mut w = BitWriter::default();
    put_header(&mut w, FrameType::BeaconFull);
    w.put(callsign_encode(&b.call).unwrap_or(0) & MASK48, 48);
    let lat = if b.lat.is_finite() { b.lat } else { 0.0 };
    let lon = if b.lon.is_finite() { b.lon } else { 0.0 };
    let la =
        ((lat.clamp(-90.0, 90.0) * 8_388_608.0 / 90.0).round() as i64).clamp(-8_388_608, 8_388_607);
    let lo = ((lon.clamp(-180.0, 180.0) * 16_777_216.0 / 180.0).round() as i64)
        .clamp(-16_777_216, 16_777_215);
    w.put((la as u64) & 0xFF_FFFF, 24);
    w.put((lo as u64) & 0x1FF_FFFF, 25);
    w.put(u64::from(b.power_step.min(255)), 8);
    w.put(u64::from(b.link_quality.min(255)), 8);
    w.put(u64::from(grid_encode(&b.grid).unwrap_or(0)), 25);
    let text: Vec<char> = b.text.chars().take(10).collect();
    w.put(text.len() as u64, 4);
    for c in text {
        w.put(text_code(c), 6);
    }
    w.bits
}

pub fn decode_beacon_full(p: &[u8]) -> Option<BeaconFull> {
    if p.len() < 147 {
        return None;
    }
    let mut r = BitReader::new(p, 0);
    if r.get(2) != VERSION || r.get(3) != FrameType::BeaconFull as u64 {
        return None;
    }
    let call = callsign_decode(r.get(48));
    let mut la = r.get(24) as i64;
    if la & 0x80_0000 != 0 {
        la -= 0x100_0000;
    }
    let mut lo = r.get(25) as i64;
    if lo & 0x100_0000 != 0 {
        lo -= 0x200_0000;
    }
    let power_step = r.get(8) as u32;
    let link_quality = r.get(8) as u32;
    let grid = grid_decode(r.get(25) as u32);
    let n = r.get(4) as usize;
    if n > 10 || p.len() < 147 + n * 6 {
        return None;
    }
    let text = (0..n).map(|_| text_char(r.get(6))).collect();
    let b = BeaconFull {
        call,
        grid,
        lat: la as f64 * 90.0 / 8_388_608.0,
        lon: lo as f64 * 180.0 / 16_777_216.0,
        power_step,
        link_quality,
        text,
    };
    (callsign_valid(&b.call) && !b.grid.is_empty()).then_some(b)
}

pub fn encode_chat(c: &Chat) -> Bits {
    let mut w = BitWriter::default();
    put_header(&mut w, FrameType::Chat);
    w.put(
        (u64::from(c.utf8) << 2) | (u64::from(c.first_message) << 1) | u64::from(c.more),
        3,
    );
    w.put(callsign_encode(&c.from).unwrap_or(0) & MASK48, 48);
    if c.first_message {
        w.put(callsign_encode(&c.to).unwrap_or(0) & MASK48, 48);
    } else {
        w.put(u64::from(recipient_hash(&c.to)), 22);
    }
    w.put(u64::from(c.seq), 8);
    w.put(u64::from(c.ack_ref), 8);
    if c.utf8 {
        let b: Vec<u8> = c.text.bytes().take(100).collect();
        w.put(b.len() as u64, 7);
        for x in b {
            w.put(u64::from(x), 8);
        }
    } else {
        let t: Vec<char> = c.text.chars().take(100).collect();
        w.put(t.len() as u64, 7);
        for x in t {
            w.put(text_code(x), 6);
        }
    }
    w.bits
}

pub fn decode_chat(m: &[u8]) -> Option<Chat> {
    if m.len() < 5 + 3 + 48 + 22 + 16 + 7 {
        return None;
    }
    let mut r = BitReader::new(m, 0);
    if r.get(2) != VERSION || r.get(3) != FrameType::Chat as u64 {
        return None;
    }
    let fl = r.get(3);
    let mut c = Chat {
        utf8: (fl >> 2) & 1 == 1,
        first_message: (fl >> 1) & 1 == 1,
        more: fl & 1 == 1,
        from: callsign_decode(r.get(48)),
        ..Chat::default()
    };
    if c.first_message {
        c.to = callsign_decode(r.get(48));
        c.to_hash = recipient_hash(&c.to);
    } else {
        c.to_hash = r.get(22) as u32;
    }
    c.seq = r.get(8) as u8;
    c.ack_ref = r.get(8) as u8;
    let n = r.get(7) as usize;
    let cb = if c.utf8 { 8 } else { 6 };
    if n > 100 || r.pos + n * cb > m.len() {
        return None;
    }
    if c.utf8 {
        let bytes: Vec<u8> = (0..n).map(|_| r.get(8) as u8).collect();
        c.text = String::from_utf8_lossy(&bytes).into_owned();
    } else {
        c.text = (0..n).map(|_| text_char(r.get(6))).collect();
    }
    callsign_valid(&c.from).then_some(c)
}

pub fn encode_data(bytes: &[u8]) -> Bits {
    let bytes = &bytes[..bytes.len().min(0xFFFF)];
    let mut w = BitWriter::default();
    put_header(&mut w, FrameType::Data);
    w.put(bytes.len() as u64, 16);
    for &b in bytes {
        w.put(u64::from(b), 8);
    }
    w.put(u64::from(crc24(bytes)), 24);
    w.bits
}

pub fn decode_data(m: &[u8]) -> Option<Vec<u8>> {
    if m.len() < 45 {
        return None;
    }
    let mut r = BitReader::new(m, 0);
    if r.get(2) != VERSION || r.get(3) != FrameType::Data as u64 {
        return None;
    }
    let n = r.get(16) as usize;
    if r.pos + n * 8 + 24 > m.len() {
        return None;
    }
    let bytes: Vec<u8> = (0..n).map(|_| r.get(8) as u8).collect();
    (r.get(24) as u32 == crc24(&bytes)).then_some(bytes)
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fields_roundtrip() {
        for cs in ["ONAIR", "LY2EN/P", "A", "123456789"] {
            assert_eq!(callsign_decode(callsign_encode(cs).unwrap()), cs);
        }
        assert!(
            callsign_encode("").is_none()
                && callsign_encode("ABCDEFGHIJ").is_none()
                && callsign_encode("A_B").is_none()
        );
        assert_eq!(grid_decode(grid_encode("KO24RM").unwrap()), "KO24RM");
        assert!(grid_encode("ZZ99ZZ").is_none());
        let (lat, lon) = grid_center("KO24RM").unwrap();
        assert!(
            (lat - 54.52).abs() < 0.05 && (lon - 25.45).abs() < 0.1,
            "{lat} {lon}"
        );
        let c = Chat {
            from: "ONAIR".into(),
            to: "CQ".into(),
            first_message: true,
            text: "HELLO WORLD 73".into(),
            ..Chat::default()
        };
        let m = encode_chat(&c);
        assert_eq!(expected_message_bits(&m), m.len());
        let d = decode_chat(&m).unwrap();
        assert_eq!(
            (d.from.as_str(), d.to.as_str(), d.text.as_str()),
            ("ONAIR", "CQ", "HELLO WORLD 73")
        );
        let b = BeaconFull {
            call: "LY1A".into(),
            grid: "KO24RM".into(),
            lat: 54.6,
            lon: 25.3,
            power_step: 100,
            link_quality: 3,
            text: "HI".into(),
        };
        let m = encode_beacon_full(&b);
        assert_eq!(expected_message_bits(&m), m.len());
        let d = decode_beacon_full(&m).unwrap();
        assert!((d.lat - 54.6).abs() < 1e-4 && (d.lon - 25.3).abs() < 1e-4 && d.text == "HI");
        let m = encode_data(b"abc");
        assert_eq!(decode_data(&m).unwrap(), b"abc");
        assert_eq!(expected_message_bits(&m), m.len());
    }

    #[test]
    fn blocks_and_reassembly() {
        let c = Chat {
            from: "ONAIR".into(),
            to: "CQ".into(),
            first_message: true,
            text: "X".repeat(100),
            ..Chat::default()
        };
        let m = encode_chat(&c);
        let blocks = split_message(128, 5, &m);
        assert!(blocks.len() > 1);
        let mut r = Reassembly::default();
        for b in blocks.iter().rev() {
            assert_eq!(r.on_block(128, b), Some(5));
        }
        assert_eq!(r.message(5).unwrap(), m);
        let mut bad = blocks[0].clone();
        bad[20] ^= 1;
        assert!(parse_block(128, &bad).is_none());
    }
}
