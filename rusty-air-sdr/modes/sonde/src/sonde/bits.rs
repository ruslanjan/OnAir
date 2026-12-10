// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What every sonde frame decoder shares: the fix it reports, the truth the test signal sends, and the decoder trait.
//! A receiver channel demodulates FSK to hard symbols (and soft values) at each decoder's symbol rate and pushes them in.

/// One decoded frame of a sonde.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Fix {
    /// "RS41", "DFM", "M10", ...
    pub typ: &'static str,
    /// e.g. "DFM-17", "RS41-SGP".
    pub subtype: String,
    pub serial: String,
    pub frame: i64,
    pub crc_ok: bool,
    /// Symbols / bytes corrected by the frame's codes.
    pub corrected: i32,
    pub pos: Option<(f64, f64, f64)>,
    /// (vertical m/s, horizontal m/s, heading degrees).
    pub vel: Option<(f64, f64, f64)>,
    pub sats: i32,
    /// UTC seconds since 1970 from the sonde.
    pub time: Option<f64>,
    pub temp_c: Option<f64>,
    pub humidity: Option<f64>,
    pub pressure_hpa: Option<f64>,
    pub battery_v: Option<f64>,
    pub burst_kill_s: Option<i32>,
    /// e.g. "calibrating 12/51".
    pub note: String,
}

impl Fix {
    pub fn new(typ: &'static str) -> Fix {
        Fix {
            typ,
            frame: -1,
            sats: -1,
            ..Fix::default()
        }
    }
}

/// What the test signal makes a sonde send.
#[derive(Debug, Clone, PartialEq)]
pub struct Truth {
    pub serial: String,
    pub frame: i64,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub v_speed: f64,
    pub h_speed: f64,
    pub heading_deg: f64,
    pub sats: i32,
    pub unix_time: f64,
    pub temp_c: f64,
    pub humidity: f64,
    pub pressure_hpa: f64,
    pub battery_v: f64,
}

impl Default for Truth {
    fn default() -> Self {
        Truth {
            serial: String::new(),
            frame: 0,
            lat: 0.0,
            lon: 0.0,
            alt_m: 0.0,
            v_speed: 0.0,
            h_speed: 0.0,
            heading_deg: 0.0,
            sats: 9,
            unix_time: 0.0,
            temp_c: -40.0,
            humidity: 30.0,
            pressure_hpa: 200.0,
            battery_v: 3.0,
        }
    }
}

/// A frame decoder that works on demodulated FSK symbols.
pub trait BitDecoder: Send {
    fn typ(&self) -> &'static str;
    /// On-air FSK symbols per second (Manchester types: 2 symbols per data bit).
    fn symbol_rate(&self) -> f64;
    /// Hard symbols (0/1) at `symbol_rate`; `soft[i] > 0` means 1 when given. `t` is the stream time of `sym[0]`.
    fn push(&mut self, sym: &[u8], soft: Option<&[f32]>, t: f64, out: &mut Vec<Fix>);
    /// Forget a half-received frame (keeps per-sonde calibration).
    fn reset(&mut self);
    /// Slice between the recent extremes instead of at the mean (short preamble, unbalanced code).
    fn midpoint(&self) -> bool {
        false
    }
    /// Deviation of about +-2.4 kHz: demodulate through the tighter channel filter.
    fn narrow(&self) -> bool {
        false
    }
    /// Symbols come from 1200 / 2200 Hz tones in the FM audio (iMet-1 / iMet-4).
    fn afsk(&self) -> bool {
        false
    }
    /// Takes the soft values.
    fn wants_soft(&self) -> bool {
        false
    }
    /// The frequency the sonde announces in its frames, Hz (0 when unknown).
    fn announced_hz(&self) -> f64 {
        0.0
    }
}

/// Little-endian readers on a slice; out-of-range reads give 0 (never panic).
pub fn u16le(p: &[u8], i: usize) -> u16 {
    u16::from(p.get(i).copied().unwrap_or(0)) | (u16::from(p.get(i + 1).copied().unwrap_or(0)) << 8)
}
pub fn u24le(p: &[u8], i: usize) -> u32 {
    u32::from(u16le(p, i)) | (u32::from(p.get(i + 2).copied().unwrap_or(0)) << 16)
}
pub fn u32le(p: &[u8], i: usize) -> u32 {
    u32::from(u16le(p, i)) | (u32::from(u16le(p, i + 2)) << 16)
}
pub fn u16be(p: &[u8], i: usize) -> u16 {
    (u16::from(p.get(i).copied().unwrap_or(0)) << 8) | u16::from(p.get(i + 1).copied().unwrap_or(0))
}
pub fn u24be(p: &[u8], i: usize) -> u32 {
    (u32::from(u16be(p, i)) << 8) | u32::from(p.get(i + 2).copied().unwrap_or(0))
}
pub fn u32be(p: &[u8], i: usize) -> u32 {
    (u32::from(u16be(p, i)) << 16) | u32::from(u16be(p, i + 2))
}
pub fn f32le(p: &[u8], i: usize) -> f32 {
    f32::from_bits(u32le(p, i))
}
pub fn put_f32le(p: &mut [u8], i: usize, v: f32) {
    put_le(p, i, v.to_bits() as u64, 4);
}
/// Write `n` bytes of `v`, least significant first.
pub fn put_le(p: &mut [u8], i: usize, v: u64, n: usize) {
    for k in 0..n {
        if let Some(b) = p.get_mut(i + k) {
            *b = (v >> (8 * k)) as u8;
        }
    }
}
/// Write `n` bytes of `v`, most significant first.
pub fn put_be(p: &mut [u8], i: usize, v: u64, n: usize) {
    for k in 0..n {
        if let Some(b) = p.get_mut(i + k) {
            *b = (v >> (8 * (n - 1 - k))) as u8;
        }
    }
}

/// Bits of bytes, MSB first.
pub fn bits_msb(bytes: &[u8]) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|&b| (0..8).rev().map(move |k| (b >> k) & 1))
        .collect()
}

/// Manchester: each bit to two symbols (`one` is the pair for a 1).
pub fn manchester(bits: &[u8], one: [u8; 2]) -> Vec<u8> {
    let mut s = Vec::with_capacity(bits.len() * 2);
    for &b in bits {
        if b & 1 == 1 {
            s.extend_from_slice(&one);
        } else {
            s.extend_from_slice(&[one[0] ^ 1, one[1] ^ 1]);
        }
    }
    s
}
