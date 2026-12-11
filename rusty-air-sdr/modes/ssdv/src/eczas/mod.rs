// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! e-Czas, the Polish national time service (GUM) on the 225 kHz long-wave carrier of Polish Radio 1.
//!
//! Ports of C++ core/src/eczas: the frame layout, check byte and scrambler (`eczas_proto.cpp`), the sync search and
//! bit slicer (`eczas_rx.cpp`, after main.c of sp5wwp/e-Czas, GPL-3.0, credited in THIRD_PARTY.md) and the streaming
//! IQ receiver (`eczas_live.cpp`). Spec: GUM "e-CzasPL" frame description v1.0.
//!
//! The carrier is phase keyed at 50 bit/s with +-36 degree ramps of 19 ms. Input here is 8 kHz IQ centred on the
//! carrier: a frequency loop keeps the carrier at 0 Hz, a narrow channel filter (45 Hz each side), then two detectors
//! feed their own slicer at 500 Hz: the phase change over a bit (as sp5wwp) and a coherent one against a reference
//! that follows the midpoint of the two keying phases (about 3 dB better). A time packet either finds counts once.

use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("e_czas_225_khz_poland");

/// The receiver's input rate.
pub const RATE: f64 = 8000.0;
pub const FRAME_BYTES: usize = 12;
pub const TIME_HEADER: u8 = 0x60;
pub const TIME_MARKER: u8 = 0x5;
/// 2000-01-01 00:00:00 UTC.
pub const EPOCH_UTC: i64 = 946_684_800;

const SCRAMBLE: [u8; 5] = [0x0A, 0x47, 0x55, 0x4D, 0x2B]; // "\nGUM+"

// ------------------------------------------------------------------------------------------------ frame

/// What a frame behind a sync word turned out to be.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    CrcOk,
    BadCrc,
    WrongType,
    TooShort,
}

/// A decoded time packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimePacket {
    /// Official time, UTC (3 s x the 30-bit counter since 2000-01-01).
    pub utc_sec: i64,
    /// `utc_sec` + the local offset.
    pub local_sec: i64,
    /// 0..3 hours added to UTC (TZ0 is the low bit, as the GUM table has it).
    pub tz_hours: i32,
    pub periods3s: u32,
    pub time_marker: u8,
    pub leap_announce: bool,
    pub leap_subtract: bool,
    pub dst_change_soon: bool,
    /// SK0 is the low bit: 0 normal, 1 planned off for a day, 2 for a week, 3 for longer.
    pub tx_state: u8,
}

fn bits_msb(f: &[u8], from: usize, n: usize) -> u64 {
    (0..n).fold(0u64, |v, i| {
        let b = from + i;
        (v << 1) | ((f[b / 8] >> (7 - b % 8)) & 1) as u64
    })
}

fn put_bits_msb(f: &mut [u8], from: usize, v: u64, n: usize) {
    for i in 0..n {
        let b = from + i;
        let m = 1u8 << (7 - b % 8);
        if (v >> (n - 1 - i)) & 1 == 1 {
            f[b / 8] |= m;
        } else {
            f[b / 8] &= !m;
        }
    }
}

/// CRC-8, polynomial 0x07, initial 0.
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc: u16 = 0;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            crc <<= 1;
            if crc & 0x100 != 0 {
                crc = (crc ^ 0x07) & 0xFF;
            }
        }
    }
    crc as u8
}

/// Decode a frame (sync 0x5555, header, scrambled payload, check byte).
pub fn decode_time_frame(frame: &[u8; FRAME_BYTES]) -> std::result::Result<TimePacket, Status> {
    if frame[0] != 0x55 || frame[1] != 0x55 {
        return Err(Status::TooShort);
    }
    if frame[2] != TIME_HEADER {
        return Err(Status::WrongType);
    }
    if crc8(&frame[3..8]) != frame[11] {
        return Err(Status::BadCrc);
    }
    let mut raw = *frame;
    for i in 0..5 {
        raw[3 + i] ^= SCRAMBLE[i];
    }
    let periods = bits_msb(&raw, 27, 30) as u32;
    let tz = bits_msb(&raw, 57, 1) as i32 | ((bits_msb(&raw, 58, 1) as i32) << 1);
    let utc = EPOCH_UTC + periods as i64 * 3;
    let p = TimePacket {
        utc_sec: utc,
        local_sec: utc + 3600 * tz as i64,
        tz_hours: tz,
        periods3s: periods,
        time_marker: bits_msb(&raw, 24, 3) as u8,
        leap_announce: bits_msb(&raw, 59, 1) != 0,
        leap_subtract: bits_msb(&raw, 60, 1) != 0,
        dst_change_soon: bits_msb(&raw, 61, 1) != 0,
        tx_state: (bits_msb(&raw, 62, 1) | (bits_msb(&raw, 63, 1) << 1)) as u8,
    };
    if p.time_marker != TIME_MARKER {
        return Err(Status::WrongType);
    }
    Ok(p)
}

/// A time frame (for the generator and tests). `flags`: LS (4), LSS (2), TZC (1).
pub fn encode_time_frame(
    periods3s: u32,
    tz_hours: i32,
    flags: u8,
    tx_state: u8,
) -> [u8; FRAME_BYTES] {
    let mut f = [0u8; FRAME_BYTES];
    f[0] = 0x55;
    f[1] = 0x55;
    f[2] = TIME_HEADER;
    put_bits_msb(&mut f, 24, (TIME_MARKER & 7) as u64, 3);
    put_bits_msb(&mut f, 27, (periods3s & 0x3FFF_FFFF) as u64, 30);
    put_bits_msb(&mut f, 57, (tz_hours & 1) as u64, 1);
    put_bits_msb(&mut f, 58, ((tz_hours >> 1) & 1) as u64, 1);
    put_bits_msb(&mut f, 59, ((flags >> 2) & 1) as u64, 1);
    put_bits_msb(&mut f, 60, ((flags >> 1) & 1) as u64, 1);
    put_bits_msb(&mut f, 61, (flags & 1) as u64, 1);
    put_bits_msb(&mut f, 62, (tx_state & 1) as u64, 1);
    put_bits_msb(&mut f, 63, ((tx_state >> 1) & 1) as u64, 1);
    for i in 0..5 {
        f[3 + i] ^= SCRAMBLE[i];
    }
    f[11] = crc8(&f[3..8]);
    f
}

pub fn tx_state_text(s: u8) -> &'static str {
    match s & 3 {
        0 => "normal",
        1 => "planned off for a day",
        2 => "planned off for a week",
        _ => "planned off for longer than a week",
    }
}

/// (year, month, day, hour, minute, second) of a Unix second.
pub fn civil(sec: i64) -> (i64, u32, u32, u32, u32, u32) {
    let days = sec.div_euclid(86400);
    let r = sec.rem_euclid(86400);
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = yoe + era * 400 + i64::from(m <= 2);
    (
        y,
        m,
        d,
        (r / 3600) as u32,
        (r / 60 % 60) as u32,
        (r % 60) as u32,
    )
}

/// Unix second of a civil date and time (UTC).
pub fn unix_of(y: i64, m: u32, d: u32, h: u32, mi: u32, s: u32) -> i64 {
    let y = y - i64::from(m <= 2);
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mm = m as i64;
    let doy = (153 * (mm + if mm > 2 { -3 } else { 9 }) + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    (era * 146_097 + doe - 719_468) * 86400 + h as i64 * 3600 + mi as i64 * 60 + s as i64
}

fn utc_text(sec: i64) -> String {
    let (y, mo, d, h, mi, s) = civil(sec);
    format!("{y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02}")
}

// ------------------------------------------------------------------------------------------------ slicer

const PACKET_BITS: usize = 96;
const SAMPLES_PER_BIT: usize = 10;
const SYNC_SYMBOLS: usize = 16;
const LARGE: usize = PACKET_BITS * SAMPLES_PER_BIT + 5;
const SKIP_CONFIRMED: u32 = 1500 - 50;
const SKIP_UNCONFIRMED: u32 = 20;
const THRESH_NOMINAL: i32 = 8192;
const SYNC_PATTERN: [i32; SYNC_SYMBOLS] = [-1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1];

/// A frame behind a sync word.
#[derive(Clone, Copy, Debug)]
pub struct RxPacket {
    pub frame: [u8; FRAME_BYTES],
    pub time: std::result::Result<TimePacket, Status>,
    /// Index of the 500 Hz symbol at which the frame was found (plus the alignment shift).
    pub end_idx: u64,
    pub sync_quality: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SlicerStats {
    pub syncs: u64,
    pub frames: u64,
    pub crc_ok: u64,
    pub crc_bad: u64,
    pub other_type: u64,
    pub false_sync: u64,
}

/// The PCSK225 sync search and bit slicer on 500 Hz symbols (+-16384 for a full phase step).
#[derive(Clone, Debug)]
pub struct Slicer {
    s: [i16; LARGE],
    s_idx: usize,
    skip: bool,
    skip_cnt: u32,
    skip_len: u32,
    peak: i32,
    coherent: bool,
    count: u64,
    pub stats: SlicerStats,
    queue: VecDeque<RxPacket>,
}

impl Slicer {
    pub fn new(coherent: bool) -> Slicer {
        Slicer {
            s: [0; LARGE],
            s_idx: 0,
            skip: false,
            skip_cnt: 0,
            skip_len: 0,
            peak: THRESH_NOMINAL * 2,
            coherent,
            count: 0,
            stats: SlicerStats::default(),
            queue: VecDeque::new(),
        }
    }

    pub fn push(&mut self, sample: i16) {
        let idx = self.count;
        self.count += 1;
        self.peak = (self.peak - (self.peak >> 14)).max((sample as i32).abs());
        let thresh = THRESH_NOMINAL.min((self.peak / 2).max(512));
        self.s[self.s_idx] = sample;
        self.s_idx = (self.s_idx + 1) % LARGE;
        if self.skip {
            self.skip_cnt += 1;
            if self.skip_cnt >= self.skip_len {
                self.skip_cnt = 0;
                self.skip = false;
            }
            return;
        }
        let sym = |i: usize, shift: usize| {
            self.s[(self.s_idx + i * SAMPLES_PER_BIT + shift) % LARGE] as i32
        };
        let corr: i32 = (0..SYNC_SYMBOLS).map(|i| sym(i, 0) * SYNC_PATTERN[i]).sum();
        let first_ok = sym(0, 0) < if self.coherent { 0 } else { -thresh };
        if !(corr > SYNC_SYMBOLS as i32 * thresh && first_ok) {
            return;
        }
        let mut corr_max = corr;
        let mut shift_max = 0;
        for shift in 1..=5 {
            let c: i32 = (0..SYNC_SYMBOLS)
                .map(|i| sym(i, shift) * SYNC_PATTERN[i])
                .sum();
            if c > corr_max {
                corr_max = c;
                shift_max = shift;
            } else {
                break;
            }
        }
        let mut raw = [0u8; FRAME_BYTES];
        let mut b = 1u8;
        for i in 0..PACKET_BITS {
            let v = self.s[(self.s_idx + shift_max + i * SAMPLES_PER_BIT) % LARGE] as i32;
            if self.coherent {
                b = (v > 0) as u8;
            } else if v.abs() > thresh {
                b ^= 1;
            }
            raw[i / 8] |= b << (7 - i % 8);
        }
        self.stats.syncs += 1;
        let sync_ok = raw[0] == 0x55 && raw[1] == 0x55;
        if !sync_ok {
            self.stats.false_sync += 1;
        } else {
            self.stats.frames += 1;
            let t = decode_time_frame(&raw);
            match t {
                Ok(_) => self.stats.crc_ok += 1,
                Err(Status::BadCrc) => self.stats.crc_bad += 1,
                Err(_) => self.stats.other_type += 1,
            }
            if self.queue.len() < 64 {
                self.queue.push_back(RxPacket {
                    frame: raw,
                    time: t,
                    end_idx: idx + shift_max as u64,
                    sync_quality: corr_max as f32 / (SYNC_SYMBOLS as i32 * thresh) as f32,
                });
            }
        }
        self.skip_len = if sync_ok {
            SKIP_CONFIRMED
        } else {
            SKIP_UNCONFIRMED
        };
        self.skip = true;
        self.skip_cnt = 0;
    }

    pub fn pop(&mut self) -> Option<RxPacket> {
        self.queue.pop_front()
    }
}

// ------------------------------------------------------------------------------------------------ receiver

const DECIM: u64 = 16;
const BIT_SAMPLES: usize = 160;
pub const RAMP_RAD: f64 = 36.0 * PI / 180.0;
const LP_HZ: f64 = 45.0;
const WIDE_HZ: f64 = 200.0;
const BANDWIDTH_REF: f64 = 100.0;
const SYMBOL_SCALE: f64 = 16384.0;
const PATH_C: f64 = 299_792.458 * 0.9997;
/// The transmitter: Solec Kujawski.
pub const TX_LAT: f64 = 52.9167;
pub const TX_LON: f64 = 18.2167;
const STAMP_AFTER_FRAME_START: f64 = 0.0;
const FRONT_END_DELAY: f64 = 0.0094;
const LOG_MAX: usize = 200;

#[derive(Clone, Copy, Debug, Default)]
struct Bq {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl Bq {
    fn lowpass(fc: f64, fs: f64, q: f64) -> Bq {
        let w = 2.0 * PI * fc / fs;
        let (c, al) = (w.cos(), w.sin() / (2.0 * q));
        let a0 = 1.0 + al;
        Bq {
            b0: (1.0 - c) / 2.0 / a0,
            b1: (1.0 - c) / a0,
            b2: (1.0 - c) / 2.0 / a0,
            a1: -2.0 * c / a0,
            a2: (1.0 - al) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }
    fn run(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// Two 4th order Butterworth low-passes, one for I and one for Q.
#[derive(Clone, Copy, Debug)]
struct Lp4 {
    i: [Bq; 2],
    q: [Bq; 2],
}

impl Lp4 {
    fn new(fc: f64) -> Lp4 {
        let q = [0.5412, 1.3066];
        let b = [Bq::lowpass(fc, RATE, q[0]), Bq::lowpass(fc, RATE, q[1])];
        Lp4 { i: b, q: b }
    }
    fn run(&mut self, re: f64, im: f64) -> (f64, f64) {
        let (mut a, mut b) = (re, im);
        for k in 0..2 {
            a = self.i[k].run(a);
            b = self.q[k].run(b);
        }
        (a, b)
    }
}

fn haversine_km(la1: f64, lo1: f64, la2: f64, lo2: f64) -> f64 {
    let r = PI / 180.0;
    let (dla, dlo) = ((la2 - la1) * r, (lo2 - lo1) * r);
    let a =
        (dla / 2.0).sin().powi(2) + (la1 * r).cos() * (la2 * r).cos() * (dlo / 2.0).sin().powi(2);
    2.0 * 6371.0 * a.sqrt().min(1.0).asin()
}

/// One line of the frame log.
#[derive(Clone, Debug)]
pub struct FrameLog {
    pub stream_sec: f64,
    /// 0 time packet, 1 check byte failed, 2 another slot's packet, 3 a time that disagrees.
    pub kind: u8,
    pub ok: bool,
    pub text: String,
    pub hex: String,
}

/// How the computer clock is compared with the received time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ClockMode {
    /// No comparison (a recording).
    None,
    /// The computer clock as the samples arrive (a radio).
    Computer,
    /// Sample 0 was taken at this UTC epoch second (tests).
    Origin(f64),
}

mod rx;
mod rx_impl;

pub use rx::*;
