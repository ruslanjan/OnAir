// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ESP32 serial wire protocol, version 1 (port of
//! `firmware/esp32/rusty_air_sdr_esp32/rusty_air_sdr_wire.h`; the firmware is unchanged).
//!
//! Frame: `0xA5 | len (u16 LE, payload bytes) | type | seq | payload | crc (u16 LE)`,
//! crc = CRC-16/CCITT-FALSE over len, type, seq and payload. A receiver that
//! sees a bad CRC or an impossible length drops one byte and looks for the
//! next 0xA5. A reply carries the seq of its request; frames that the device
//! sends by itself have seq 0.

pub const SYNC: u8 = 0xA5;
pub const PROTO_VERSION: u8 = 1;
pub const MAX_PAYLOAD: usize = 512;
pub const OVERHEAD: usize = 7;
pub const MAX_FRAME: usize = OVERHEAD + MAX_PAYLOAD;

// host -> device
pub const HELLO: u8 = 0x01;
pub const CONFIG: u8 = 0x02;
pub const START: u8 = 0x03;
pub const STOP: u8 = 0x04;
pub const TX: u8 = 0x05;
pub const PING: u8 = 0x06;
pub const TX_ENABLE: u8 = 0x07;
// device -> host
pub const HELLO_ACK: u8 = 0x81;
pub const ACK: u8 = 0x82;
pub const PONG: u8 = 0x86;
pub const RX_NRF24: u8 = 0x90;
pub const RX_BLE: u8 = 0x91;
pub const RX_IEEE802154: u8 = 0x92;
pub const RX_WIFI: u8 = 0x93;
pub const TX_DONE: u8 = 0x94;
pub const RX_CC1101: u8 = 0x95;
pub const LOG: u8 = 0xA0;
pub const STATS: u8 = 0xA1;

// radios
pub const RADIO_NRF24: u8 = 1;
pub const RADIO_BLE: u8 = 2;
pub const RADIO_IEEE802154: u8 = 3;
pub const RADIO_WIFI: u8 = 4;
pub const RADIO_CC1101: u8 = 5;

/// The texts of the ACK status codes.
pub fn status_text(s: u8) -> &'static str {
    match s {
        0 => "ok",
        1 => "not supported by this board",
        2 => "bad parameters",
        3 => "hardware failure",
        4 => "transmit is not enabled (press Arm)",
        5 => "busy",
        6 => "protocol version not supported",
        _ => "error",
    }
}

pub fn crc16(p: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in p {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// One frame; `None` when the payload is too long.
pub fn encode(kind: u8, seq: u8, payload: &[u8]) -> Option<Vec<u8>> {
    if payload.len() > MAX_PAYLOAD {
        return None;
    }
    let len = payload.len() as u16;
    let mut f = Vec::with_capacity(OVERHEAD + payload.len());
    f.push(SYNC);
    f.extend_from_slice(&len.to_le_bytes());
    f.push(kind);
    f.push(seq);
    f.extend_from_slice(payload);
    let c = crc16(&f[1..]);
    f.extend_from_slice(&c.to_le_bytes());
    Some(f)
}

/// A whole good frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub kind: u8,
    pub seq: u8,
    pub payload: Vec<u8>,
}

/// Byte-at-a-time parser with resynchronisation.
#[derive(Debug, Default)]
pub struct Parser {
    buf: Vec<u8>,
    /// Frames with a bad CRC or an impossible length.
    pub bad: u32,
}

impl Parser {
    /// Feed bytes; the good frames completed.
    pub fn feed(&mut self, data: &[u8]) -> Vec<Frame> {
        let mut out = Vec::new();
        for &b in data {
            self.byte(b, &mut out);
        }
        out
    }

    fn byte(&mut self, b: u8, out: &mut Vec<Frame>) {
        if self.buf.is_empty() && b != SYNC {
            return;
        }
        self.buf.push(b);
        if self.buf.len() < 3 {
            return;
        }
        let len = usize::from(u16::from_le_bytes([self.buf[1], self.buf[2]]));
        if len > MAX_PAYLOAD {
            self.bad += 1;
            return self.resync(out);
        }
        if self.buf.len() == OVERHEAD + len {
            let n = self.buf.len();
            let want = u16::from_le_bytes([self.buf[n - 2], self.buf[n - 1]]);
            if crc16(&self.buf[1..n - 2]) == want {
                out.push(Frame {
                    kind: self.buf[3],
                    seq: self.buf[4],
                    payload: self.buf[5..n - 2].to_vec(),
                });
                self.buf.clear();
            } else {
                self.bad += 1;
                self.resync(out);
            }
        }
    }

    /// Drop the first byte and feed the rest again.
    fn resync(&mut self, out: &mut Vec<Frame>) {
        let rest: Vec<u8> = self.buf.drain(..).skip(1).collect();
        for b in rest {
            self.byte(b, out);
        }
    }
}
