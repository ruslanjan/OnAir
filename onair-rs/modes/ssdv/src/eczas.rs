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

use onair_core::{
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

pub struct EczasRx {
    n_in: i64,
    lo: Complex32,
    st: (f64, f64),
    afc_hz: f64,
    res_hz: f64,
    afc_count: u32,
    k8: u64,
    narrow: Lp4,
    wide: Lp4,
    w_prev: (f64, f64),
    w_cor: (f64, f64),
    w_pow: f64,
    w_count: u32,
    prev: (f64, f64),
    have_prev: bool,
    dphi: Vec<f64>,
    dp_pos: usize,
    dp_sum: f64,
    p_all: f64,
    p_nar: f64,
    snr_db: f64,
    level_db: f64,
    carrier: bool,
    slicer: Slicer,
    coh: Slicer,
    ref_c: (f64, f64),
    res_ph: f64,
    recent_utc: [i64; 4],
    recent_pos: usize,
    next_report: f64,
    // results
    log: VecDeque<FrameLog>,
    have_pkt: bool,
    pkt: Option<TimePacket>,
    pkt_stream: f64,
    pkt_utc: f64,
    agree: i32,
    cand: Option<(f64, f64)>,
    ok: u64,
    bad: u64,
    clock: ClockMode,
    wall_win: f64,
    wall_min_cur: f64,
    wall_min_prev: f64,
    offset_ms: Option<f64>,
    off_avg: VecDeque<f64>,
    rx_lat: f64,
    rx_lon: f64,
    pending: Vec<Decode>,
    table_due: bool,
}

impl Default for EczasRx {
    fn default() -> Self {
        Self::new()
    }
}

fn wall_now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

impl EczasRx {
    pub fn new() -> EczasRx {
        let mut r = EczasRx {
            n_in: 0,
            lo: Complex32::new(1.0, 0.0),
            st: (1.0, 0.0),
            afc_hz: 0.0,
            res_hz: 0.0,
            afc_count: 0,
            k8: 0,
            narrow: Lp4::new(LP_HZ),
            wide: Lp4::new(WIDE_HZ),
            w_prev: (0.0, 0.0),
            w_cor: (0.0, 0.0),
            w_pow: 0.0,
            w_count: 0,
            prev: (0.0, 0.0),
            have_prev: false,
            dphi: vec![0.0; BIT_SAMPLES],
            dp_pos: 0,
            dp_sum: 0.0,
            p_all: 0.0,
            p_nar: 0.0,
            snr_db: -50.0,
            level_db: -200.0,
            carrier: false,
            slicer: Slicer::new(false),
            coh: Slicer::new(true),
            ref_c: (0.0, 0.0),
            res_ph: 0.0,
            recent_utc: [0; 4],
            recent_pos: 0,
            next_report: 0.0,
            log: VecDeque::new(),
            have_pkt: false,
            pkt: None,
            pkt_stream: 0.0,
            pkt_utc: 0.0,
            agree: 0,
            cand: None,
            ok: 0,
            bad: 0,
            clock: ClockMode::Computer,
            wall_win: 0.0,
            wall_min_cur: f64::INFINITY,
            wall_min_prev: f64::INFINITY,
            offset_ms: None,
            off_avg: VecDeque::new(),
            rx_lat: 52.23,
            rx_lon: 21.01,
            pending: Vec::new(),
            table_due: false,
        };
        r.reset_state();
        r
    }

    fn reset_state(&mut self) {
        self.n_in = 0;
        self.lo = Complex32::new(1.0, 0.0);
        self.k8 = 0;
        self.afc_hz = 0.0;
        self.res_hz = 0.0;
        self.afc_count = 0;
        self.narrow = Lp4::new(LP_HZ);
        self.wide = Lp4::new(WIDE_HZ);
        self.w_prev = (0.0, 0.0);
        self.w_cor = (0.0, 0.0);
        self.w_pow = 0.0;
        self.w_count = 0;
        self.have_prev = false;
        self.dphi.iter_mut().for_each(|v| *v = 0.0);
        self.dp_pos = 0;
        self.dp_sum = 0.0;
        self.p_all = 0.0;
        self.p_nar = 0.0;
        self.snr_db = -50.0;
        self.level_db = -200.0;
        self.carrier = false;
        self.slicer = Slicer::new(false);
        self.coh = Slicer::new(true);
        self.ref_c = (0.0, 0.0);
        self.res_ph = 0.0;
        self.recent_utc = [0; 4];
        self.recent_pos = 0;
        self.next_report = 0.0;
        self.have_pkt = false;
        self.agree = 0;
        self.cand = None;
        self.wall_win = 0.0;
        self.wall_min_cur = f64::INFINITY;
        self.wall_min_prev = f64::INFINITY;
        self.update_step();
    }

    /// Compare the received time with a clock (see [`ClockMode`]).
    pub fn set_clock_mode(&mut self, m: ClockMode) {
        self.clock = m;
    }
    pub fn set_location(&mut self, lat: f64, lon: f64) {
        if lat.is_finite() && lon.is_finite() && lat.abs() <= 90.0 && lon.abs() <= 180.0 {
            self.rx_lat = lat;
            self.rx_lon = lon;
        }
    }

    fn update_step(&mut self) {
        let w = -2.0 * PI * self.afc_hz / RATE;
        self.st = (w.cos(), w.sin());
    }

    fn t_now(&self) -> f64 {
        self.n_in as f64 / RATE
    }

    /// The frame log, newest first.
    pub fn log(&self) -> impl Iterator<Item = &FrameLog> {
        self.log.iter()
    }
    /// The last accepted time packet.
    pub fn packet(&self) -> Option<TimePacket> {
        self.pkt
    }
    pub fn snr_db(&self) -> f64 {
        self.snr_db
    }
    pub fn level_db(&self) -> f64 {
        self.level_db
    }
    /// The carrier offset the frequency loop follows (Hz).
    pub fn cfo_hz(&self) -> f64 {
        self.afc_hz + self.res_hz
    }
    /// The computer clock minus the received time, after the propagation delay (ms).
    pub fn clock_offset_ms(&self) -> Option<f64> {
        self.offset_ms
    }
    /// Frames of other slots seen.
    pub fn other_frames(&self) -> u64 {
        self.slicer.stats.other_type
    }
    pub fn carrier(&self) -> bool {
        self.carrier
    }

    fn sample8(&mut self, re: f64, im: f64) {
        self.k8 += 1;
        self.p_all += (re * re + im * im - self.p_all) * (1.0 / 8000.0);
        // coarse frequency: the carrier through a wide filter, every half second
        {
            let (wr, wi) = self.wide.run(re, im);
            let (pr, pi) = self.w_prev;
            self.w_cor.0 += wr * pr + wi * pi;
            self.w_cor.1 += wi * pr - wr * pi;
            self.w_pow += wr * wr + wi * wi;
            self.w_prev = (wr, wi);
            self.w_count += 1;
            if self.w_count >= 4000 {
                let strength = self.w_cor.0.hypot(self.w_cor.1) / (self.w_pow + 1e-30);
                let f = self.w_cor.1.atan2(self.w_cor.0) * RATE / (2.0 * PI);
                if strength > 0.6 && f.abs() > 12.0 {
                    self.afc_hz = (self.afc_hz + f).clamp(-250.0, 250.0);
                    self.update_step();
                    self.have_prev = false;
                    self.res_hz = 0.0;
                }
                self.w_cor = (0.0, 0.0);
                self.w_pow = 0.0;
                self.w_count = 0;
            }
        }
        let (ar, ai) = self.narrow.run(re, im);
        self.p_nar += (ar * ar + ai * ai - self.p_nar) * (1.0 / 8000.0);
        let mut d = 0.0;
        if self.have_prev {
            let (pr, pi) = self.prev;
            d = (ai * pr - ar * pi).atan2(ar * pr + ai * pi);
        }
        self.prev = (ar, ai);
        self.have_prev = true;
        // frequency loop: the residual after the mixer, averaged over about a second
        let step_hz = d * RATE / (2.0 * PI);
        self.res_hz += (step_hz.clamp(-20.0, 20.0) - self.res_hz) * (1.0 / 4000.0);
        self.afc_count += 1;
        if self.afc_count >= 800 {
            self.afc_count = 0;
            if self.carrier {
                self.afc_hz = (self.afc_hz + 0.5 * self.res_hz).clamp(-250.0, 250.0);
                self.update_step();
                self.res_hz *= 0.5;
            }
        }
        let dp = d - 2.0 * PI * self.res_hz / RATE;
        self.res_ph += 2.0 * PI * self.res_hz / RATE;
        if self.res_ph > PI {
            self.res_ph -= 2.0 * PI;
        } else if self.res_ph < -PI {
            self.res_ph += 2.0 * PI;
        }
        self.dp_sum += dp - self.dphi[self.dp_pos];
        self.dphi[self.dp_pos] = dp;
        self.dp_pos = (self.dp_pos + 1) % BIT_SAMPLES;
        if self.k8.is_multiple_of(DECIM) {
            // the phase change over the last bit period in units of a full +-36 degree step
            let s = if self.carrier {
                self.dp_sum / RAMP_RAD * SYMBOL_SCALE
            } else {
                0.0
            };
            self.slicer.push(s.round().clamp(-32768.0, 32767.0) as i16);
            // the coherent detector: the carrier turned back by the residual not yet in the mixer, against a
            // reference that follows the midpoint of the two keying phases
            let (c, sn) = (self.res_ph.cos(), self.res_ph.sin());
            let (yr, yi) = (ar * c + ai * sn, ai * c - ar * sn);
            let (rr, ri) = self.ref_c;
            let r2 = rr * rr + ri * ri;
            let mut q = if r2 > 1e-30 {
                (yi * rr - yr * ri) / (r2 * (RAMP_RAD / 2.0).sin())
            } else {
                0.0
            };
            if !self.carrier {
                q = 0.0;
            }
            let h = if q >= 0.0 {
                -RAMP_RAD / 2.0
            } else {
                RAMP_RAD / 2.0
            };
            let (hc, hs) = (h.cos(), h.sin());
            self.ref_c.0 += ((yr * hc - yi * hs) - rr) * (1.0 / 125.0);
            self.ref_c.1 += ((yr * hs + yi * hc) - ri) * (1.0 / 125.0);
            self.coh
                .push((q * SYMBOL_SCALE).round().clamp(-32768.0, 32767.0) as i16);
            self.drain();
        }
    }

    fn seen(&self, u: i64) -> bool {
        self.recent_utc.contains(&u)
    }

    fn drain(&mut self) {
        // the coherent slicer adds time packets only; the frame counts and other packets stay the phase-step slicer's
        while let Some(p) = self.coh.pop() {
            if p.time.is_ok_and(|t| !self.seen(t.utc_sec)) {
                self.take(p);
            }
        }
        while let Some(p) = self.slicer.pop() {
            if p.time.is_ok_and(|t| self.seen(t.utc_sec)) {
                continue;
            }
            self.take(p);
        }
    }

    fn add_log(&mut self, kind: u8, ok: bool, text: String, f: &[u8; FRAME_BYTES], start: f64) {
        let hex = f
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect::<Vec<_>>()
            .join(" ");
        self.log.push_front(FrameLog {
            stream_sec: start,
            kind,
            ok,
            text,
            hex,
        });
        self.log.truncate(LOG_MAX);
        self.table_due = true;
    }

    fn take(&mut self, p: RxPacket) {
        // stream time of the first bit of the frame: the symbol of bit 0 is 964 symbols before the newest one
        let bit0_end = (p.end_idx as f64 - 963.0) / 500.0;
        match p.time {
            Ok(t) => {
                self.ok += 1;
                self.recent_utc[self.recent_pos] = t.utc_sec;
                self.recent_pos = (self.recent_pos + 1) % 4;
                let utc_start = t.utc_sec as f64 - STAMP_AFTER_FRAME_START;
                let start = bit0_end - 0.02 - FRONT_END_DELAY;
                // an 8-bit check byte lets about one in 256 damaged frames through: once the time is established a
                // packet that disagrees is kept apart until a second one confirms it
                let mut take = true;
                if self.have_pkt {
                    let agrees = |s0: f64, u0: f64| {
                        ((start - s0) - (utc_start - u0)).abs() < 2.0 && utc_start > u0
                    };
                    if agrees(self.pkt_stream, self.pkt_utc) {
                        self.agree += 1;
                        self.cand = None;
                    } else if self.agree < 2 {
                        self.agree = 0;
                    } else if self.cand.is_some_and(|(s, u)| agrees(s, u)) {
                        self.agree = 1;
                        self.cand = None;
                    } else {
                        self.cand = Some((start, utc_start));
                        take = false;
                    }
                }
                if take {
                    self.pkt = Some(t);
                    self.have_pkt = true;
                    self.pkt_stream = start;
                    self.pkt_utc = utc_start;
                    let text = format!("{} UTC, +{} h", utc_text(t.utc_sec), t.tz_hours);
                    self.add_log(0, true, text, &p.frame, start);
                    // the computer clock against the received time
                    let w0 = match self.clock {
                        ClockMode::None => None,
                        ClockMode::Computer => Some(self.wall_min_cur.min(self.wall_min_prev))
                            .filter(|m| m.is_finite()),
                        ClockMode::Origin(o) => Some(o),
                    };
                    if let Some(w0) = w0 {
                        let prop = haversine_km(self.rx_lat, self.rx_lon, TX_LAT, TX_LON) / PATH_C
                            * 1000.0;
                        let off = (w0 + start - utc_start) * 1000.0 - prop;
                        self.offset_ms = Some(off);
                        self.off_avg.push_back(off);
                        if self.off_avg.len() > 10 {
                            self.off_avg.pop_front();
                        }
                    }
                    let (y, mo, d, h, mi, s) = civil(t.local_sec);
                    let mut dec = Decode::new(
                        ID,
                        format!(
                            "{} UTC (Poland {y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02}, UTC+{}){}{}",
                            utc_text(t.utc_sec),
                            t.tz_hours,
                            if t.leap_announce { ", leap second announced" } else { "" },
                            if t.dst_change_soon { ", time zone change soon" } else { "" }
                        ),
                    )
                    .field("utc", utc_text(t.utc_sec))
                    .field("local", format!("{y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02}"))
                    .field("utc_offset_h", t.tz_hours)
                    .field("leap_second_announced", t.leap_announce)
                    .field("leap_second_subtract", t.leap_subtract)
                    .field("dst_change_soon", t.dst_change_soon)
                    .field("transmitter", tx_state_text(t.tx_state))
                    .field("confirmed", self.agree >= 1)
                    .field("sync_quality", format!("{:.2}", p.sync_quality))
                    .field("frame", self.log.front().map(|l| l.hex.clone()).unwrap_or_default());
                    if let Some(o) = self.offset_ms {
                        dec = dec.field("clock_offset_ms", format!("{o:+.1}"));
                    }
                    self.pending.push(dec);
                } else {
                    let text = format!(
                        "{} UTC: disagrees with the time already received",
                        utc_text(t.utc_sec)
                    );
                    self.add_log(3, false, text, &p.frame, start);
                }
            }
            Err(Status::BadCrc) => {
                self.bad += 1;
                self.add_log(1, false, "CRC failed".into(), &p.frame, bit0_end - 0.02);
            }
            Err(_) => {
                let text = format!("slot packet 0x{:02X} (not the time packet)", p.frame[2]);
                self.add_log(2, false, text, &p.frame, bit0_end - 0.02);
            }
        }
    }

    fn measure_snr(&mut self) {
        // noise density from what is outside the channel filter; the carrier is what is left inside
        let bn = 2.0 * 1.026 * LP_HZ;
        let n0 = ((self.p_all - self.p_nar) / (RATE - bn)).max(1e-30);
        let c = (self.p_nar - n0 * bn).max(1e-30);
        self.level_db = 10.0 * c.log10();
        self.snr_db = (10.0 * (c / (n0 * BANDWIDTH_REF)).log10()).clamp(-50.0, 80.0);
        if !self.carrier && self.snr_db > 6.0 {
            self.carrier = true;
        } else if self.carrier && self.snr_db < 3.0 {
            self.carrier = false;
        }
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "eczas.frames".into(),
            title: "e-Czas frames (newest first)".into(),
            columns: ["Stream s", "Kind", "Text", "Frame"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: self
                .log
                .iter()
                .map(|l| {
                    vec![
                        format!("{:.2}", l.stream_sec),
                        ["time", "bad check", "other slot", "disagrees"][(l.kind as usize).min(3)]
                            .to_string(),
                        l.text.clone(),
                        l.hex.clone(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for EczasRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let (mut re, mut im) = (x.re, x.im);
            if !(re.is_finite() && im.is_finite() && re.abs() < 1e15 && im.abs() < 1e15) {
                re = 0.0;
                im = 0.0;
            }
            let v = Complex32::new(re, im) * self.lo;
            let (sr, si) = self.st;
            self.lo *= Complex32::new(sr as f32, si as f32);
            self.n_in += 1;
            if self.n_in % 4096 == 0 {
                let n = self.lo.norm();
                self.lo = if n > 0.0 && n.is_finite() {
                    self.lo / n
                } else {
                    Complex32::new(1.0, 0.0)
                };
            }
            self.sample8(v.re as f64, v.im as f64);
            if self.t_now() >= self.next_report {
                self.next_report += 0.25;
                self.measure_snr();
            }
        }
        if self.clock == ClockMode::Computer && !iq.is_empty() {
            // the earliest arrival over the last half minute stands for sample 0's time
            let w = wall_now();
            let v = w - self.t_now();
            if self.wall_win == 0.0 {
                self.wall_win = w;
            }
            if w - self.wall_win > 30.0 {
                self.wall_min_prev = self.wall_min_cur;
                self.wall_min_cur = f64::INFINITY;
                self.wall_win = w;
            }
            self.wall_min_cur = self.wall_min_cur.min(v);
        }
        out.decodes.append(&mut self.pending);
        if self.table_due {
            self.table_due = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let age = self.t_now() - self.pkt_stream;
        let recent = self.have_pkt && age < 180.0;
        let text = match self.pkt {
            Some(_) if recent => {
                let now = self.pkt_utc + age;
                let mut s = format!("{} UTC", utc_text(now.floor() as i64));
                if self.agree >= 1 {
                    s += " (confirmed)";
                }
                if let Some(o) = self.offset_ms {
                    let avg = self.off_avg.iter().sum::<f64>() / self.off_avg.len().max(1) as f64;
                    s += &format!(", computer clock {:+.0} ms (last {o:+.0} ms)", avg);
                }
                s
            }
            _ if self.carrier => "carrier, no time packet yet".into(),
            _ => "no carrier".into(),
        };
        RxStatus {
            locked: recent,
            level_db: self.level_db as f32,
            snr_db: Some(self.snr_db as f32),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.reset_state();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "clock",
                "Compare with the computer clock",
                if self.clock == ClockMode::None {
                    "off"
                } else {
                    "on"
                },
                &["on", "off"],
            ),
            Param::float("lat", "Receiver latitude", self.rx_lat, -90.0, 90.0),
            Param::float("lon", "Receiver longitude", self.rx_lon, -180.0, 180.0),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let num = |min: f64, max: f64| -> Result<f64> {
            onair_core::ParamKind::Float { min, max }.check(value)?;
            value
                .trim()
                .parse::<f64>()
                .map_err(|e| Error::Format(e.to_string()))
        };
        match key {
            "clock" => match value {
                "on" => self.clock = ClockMode::Computer,
                "off" => self.clock = ClockMode::None,
                _ => return Err(Error::Format(format!("\"{value}\": not on or off"))),
            },
            "lat" => self.rx_lat = num(-90.0, 90.0)?,
            "lon" => self.rx_lon = num(-180.0, 180.0)?,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }
}
