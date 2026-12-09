// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DJI DroneID (the OcuSync 2 broadcast burst), the parts a receiver needs (port of `core/src/dji/dji_proto.cpp`). Written from
//! the public description in Schiller et al., "Drone Security and the Mysterious Case of DJI's DroneID", NDSS 2023 (the OFDM
//! parameters, the cyclic prefixes, the ZC roots 600 and 147, the LTE turbo code and Gold sequence, the packet structure of
//! the appendix), and the MIT-licensed notes and scripts of proto17/dji_droneid (the 7200-bit frame, K = 1408 with a CRC-24,
//! the scrambler seed, the carrier mapping). No code of the AGPL-licensed RUB-SysSec/DroneSecurity receiver was used.
//!
//! A burst: 9 OFDM symbols at 15.36 Msps (FFT 1024, 15 kHz spacing, 600 carriers around an empty DC bin), cyclic prefix 80
//! samples for the first and last symbol and 72 for the others (9880 samples, 643 us); symbols 4 and 6 (1-based) are
//! Zadoff-Chu sequences (roots 600 and 147), the other seven carry QPSK. Some drones leave out the first symbol. The six data
//! symbols after the first carry 6 x 600 x 2 = 7200 bits: Gold-scrambled (LTE sequence, seed 0x12345678), the rate-matched
//! output (rv 0) of the LTE turbo code (K = 1408, QPP interleaver) of 176 bytes: the DroneID packet (91 bytes), padding and a
//! CRC-24A.

use super::dsp::Fft;
use onair_core::Complex32;
use std::f32::consts::PI as PI32;
use std::f64::consts::PI;
use std::sync::LazyLock;

mod burst;
mod turbo;

pub use burst::*;
pub use turbo::*;

pub const FFT: usize = 1024;
pub const CARRIERS: usize = 600;
pub const SYMS: usize = 9;
pub const FS: f64 = 15.36e6;
pub const SPACING_HZ: f64 = 15000.0;
pub const BURST_BITS: usize = 7200;
pub const TURBO_K: usize = 1408;
pub const FRAME_BYTES: usize = 176;
pub const INFO_BYTES: usize = 91;
pub const ZC_SYM: [usize; 2] = [3, 5];
pub const ZC_ROOT: [u32; 2] = [600, 147];
pub const DATA_SYM: [usize; 6] = [1, 2, 4, 6, 7, 8];
pub const BURST_SAMPLES: usize = 9 * FFT + 2 * 80 + 7 * 72;

pub fn cp_len(sym: usize) -> usize {
    if sym == 0 || sym == 8 { 80 } else { 72 }
}
/// Where the useful part of a symbol starts, counted from the start of the burst (the nine-symbol form).
pub fn body_start(sym: usize) -> usize {
    (0..sym).map(|i| cp_len(i) + FFT).sum::<usize>() + cp_len(sym)
}
/// The FFT bin of data carrier 0..599: 0..299 the 300 below DC (lowest first), 300..599 the 300 above.
pub fn carrier_bin(idx: usize) -> usize {
    if idx < 300 {
        FFT - 300 + idx
    } else {
        idx - 300 + 1
    }
}

pub fn qpsk(b0: u8, b1: u8) -> Complex32 {
    let s = std::f32::consts::FRAC_1_SQRT_2;
    Complex32::new(
        (1.0 - 2.0 * f32::from(b0)) * s,
        (1.0 - 2.0 * f32::from(b1)) * s,
    )
}

/// 600 values in carrier order, e^(-j pi root n (n + 1) / 601), n = 0..600 without n = 300.
pub fn zc_freq(root: u32) -> Vec<Complex32> {
    (0..=600u32)
        .filter(|&n| n != 300)
        .map(|n| {
            let ph = -PI * f64::from(root) * f64::from(n) * f64::from(n + 1) / 601.0;
            Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect()
}

/// LTE Gold sequence (36.211 7.2) with x2 seeded from 0x12345678: variant 0 the bits as LTE's c_init, variant 1 the 31-bit
/// reversal.
pub fn scrambler_bits(n: usize, variant: u32) -> Vec<u8> {
    let mut seed = 0x1234_5678u32;
    if variant == 1 {
        seed = (0..31).fold(0, |r, i| r | ((seed >> i) & 1) << (30 - i));
    }
    let nc = 1600;
    let mut x1 = vec![0u8; nc + n + 31];
    let mut x2 = vec![0u8; nc + n + 31];
    x1[0] = 1;
    for i in 0..31 {
        x2[i] = ((seed >> i) & 1) as u8;
    }
    for i in 0..nc + n {
        x1[i + 31] = x1[i + 3] ^ x1[i];
        x2[i + 31] = x2[i + 3] ^ x2[i + 2] ^ x2[i + 1] ^ x2[i];
    }
    (0..n).map(|i| x1[i + nc] ^ x2[i + nc]).collect()
}

/// LTE CRC-24A, init 0, no reflection (a block followed by its CRC gives 0).
pub fn crc24a(d: &[u8]) -> u32 {
    let mut crc = 0u32;
    for &b in d {
        crc ^= u32::from(b) << 16;
        for _ in 0..8 {
            crc = if crc & 0x80_0000 != 0 {
                (crc << 1) ^ 0x86_4CFB
            } else {
                crc << 1
            };
            crc &= 0xFF_FFFF;
        }
    }
    crc
}

/// DJI DUML packet checksum: reflected 0x1021 (Kermit), init 0x3692.
pub fn crc16_duml(d: &[u8]) -> u16 {
    let mut c = 0x3692u16;
    for &b in d {
        c ^= u16::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    c
}

// ---- the DroneID packet

/// radians x 1e7 -> degrees.
const RAD: f64 = 57.295_779_513_082_32;

#[derive(Clone, Debug, PartialEq)]
pub struct DroneId {
    pub pkt_len: u8,
    pub zero_byte: u8,
    pub version: u8,
    pub seq: u16,
    pub state: u16,
    pub serial: String,
    pub lon_raw: i32,
    pub lat_raw: i32,
    /// 0.01 m (from the published examples; not stated in the paper).
    pub alt_raw: i16,
    pub height_raw: i16,
    pub v_north: i16,
    pub v_east: i16,
    pub v_up: i16,
    pub yaw: i16,
    pub gps_ms: u64,
    pub app_lat_raw: i32,
    pub app_lon_raw: i32,
    pub home_lon_raw: i32,
    pub home_lat_raw: i32,
    pub device_type: u8,
    pub uuid_len: u8,
    pub uuid: String,
    pub crc16_ok: bool,
}

impl Default for DroneId {
    fn default() -> Self {
        DroneId {
            pkt_len: 88,
            zero_byte: 0,
            version: 2,
            seq: 0,
            state: 0,
            serial: String::new(),
            lon_raw: 0,
            lat_raw: 0,
            alt_raw: 0,
            height_raw: 0,
            v_north: 0,
            v_east: 0,
            v_up: 0,
            yaw: 0,
            gps_ms: 0,
            app_lat_raw: 0,
            app_lon_raw: 0,
            home_lon_raw: 0,
            home_lat_raw: 0,
            device_type: 0,
            uuid_len: 0,
            uuid: String::new(),
            crc16_ok: false,
        }
    }
}

pub fn raw_to_deg(v: i32) -> f64 {
    f64::from(v) / 1e7 * RAD
}
pub fn deg_to_raw(d: f64) -> i32 {
    (d / RAD * 1e7) as i32
}

impl DroneId {
    pub fn lat(&self) -> f64 {
        raw_to_deg(self.lat_raw)
    }
    pub fn lon(&self) -> f64 {
        raw_to_deg(self.lon_raw)
    }
    pub fn app_lat(&self) -> f64 {
        raw_to_deg(self.app_lat_raw)
    }
    pub fn app_lon(&self) -> f64 {
        raw_to_deg(self.app_lon_raw)
    }
    pub fn home_lat(&self) -> f64 {
        raw_to_deg(self.home_lat_raw)
    }
    pub fn home_lon(&self) -> f64 {
        raw_to_deg(self.home_lon_raw)
    }
    pub fn altitude_m(&self) -> f64 {
        f64::from(self.alt_raw) * 0.01
    }
    pub fn height_m(&self) -> f64 {
        f64::from(self.height_raw) * 0.01
    }
}

/// A position worth showing: not (0, 0) and in range.
pub fn sane(lat: f64, lon: f64) -> bool {
    lat.abs() > 1e-4 && lat.abs() <= 90.0 && lon.abs() > 1e-4 && lon.abs() <= 180.0
}

/// The 176-byte frame: the packet, zero padding, CRC-24A.
pub fn pack_drone_id(d: &DroneId) -> Vec<u8> {
    let mut f = vec![0u8; FRAME_BYTES];
    f[0] = d.pkt_len;
    f[1] = d.zero_byte;
    f[2] = d.version;
    f[3..5].copy_from_slice(&d.seq.to_le_bytes());
    f[5..7].copy_from_slice(&d.state.to_le_bytes());
    for (i, b) in d.serial.bytes().take(16).enumerate() {
        f[7 + i] = b;
    }
    let mut p32 = |o: usize, v: i32| f[o..o + 4].copy_from_slice(&v.to_le_bytes());
    p32(0x17, d.lon_raw);
    p32(0x1b, d.lat_raw);
    p32(0x33, d.app_lat_raw);
    p32(0x37, d.app_lon_raw);
    p32(0x3b, d.home_lon_raw);
    p32(0x3f, d.home_lat_raw);
    for (o, v) in [
        (0x1f, d.alt_raw),
        (0x21, d.height_raw),
        (0x23, d.v_north),
        (0x25, d.v_east),
        (0x27, d.v_up),
        (0x29, d.yaw),
    ] {
        f[o..o + 2].copy_from_slice(&v.to_le_bytes());
    }
    f[0x2b..0x33].copy_from_slice(&d.gps_ms.to_le_bytes());
    f[0x43] = d.device_type;
    f[0x44] = d.uuid_len;
    for (i, b) in d.uuid.bytes().take(20).enumerate() {
        f[0x45 + i] = b;
    }
    let c16 = crc16_duml(&f[..0x59]);
    f[0x59..0x5b].copy_from_slice(&c16.to_le_bytes());
    let c = crc24a(&f[..FRAME_BYTES - 3]);
    f[FRAME_BYTES - 3] = (c >> 16) as u8;
    f[FRAME_BYTES - 2] = (c >> 8) as u8;
    f[FRAME_BYTES - 1] = c as u8;
    f
}

/// None when the frame is shorter or the packet length is impossible.
pub fn parse_drone_id(f: &[u8]) -> Option<DroneId> {
    if f.len() < INFO_BYTES {
        return None;
    }
    let u16_ = |o: usize| u16::from_le_bytes([f[o], f[o + 1]]);
    let s16 = |o: usize| u16_(o) as i16;
    let s32 = |o: usize| i32::from_le_bytes([f[o], f[o + 1], f[o + 2], f[o + 3]]);
    let text = |p: &[u8]| -> String {
        p.iter()
            .take_while(|&&c| c != 0)
            .map(|&c| {
                if (32..127).contains(&c) {
                    c as char
                } else {
                    '?'
                }
            })
            .collect()
    };
    if !(60..=120).contains(&f[0]) {
        return None;
    }
    Some(DroneId {
        pkt_len: f[0],
        zero_byte: f[1],
        version: f[2],
        seq: u16_(3),
        state: u16_(5),
        serial: text(&f[7..23]),
        lon_raw: s32(0x17),
        lat_raw: s32(0x1b),
        alt_raw: s16(0x1f),
        height_raw: s16(0x21),
        v_north: s16(0x23),
        v_east: s16(0x25),
        v_up: s16(0x27),
        yaw: s16(0x29),
        gps_ms: u64::from_le_bytes(f[0x2b..0x33].try_into().unwrap_or([0; 8])),
        app_lat_raw: s32(0x33),
        app_lon_raw: s32(0x37),
        home_lon_raw: s32(0x3b),
        home_lat_raw: s32(0x3f),
        device_type: f[0x43],
        uuid_len: f[0x44],
        uuid: text(&f[0x45..0x59]),
        crc16_ok: u16_(0x59) == crc16_duml(&f[..0x59]),
    })
}

#[cfg(test)]
mod tests;
