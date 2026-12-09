// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frames: header, short and full beacon, chat message and data frame.

use super::*;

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
