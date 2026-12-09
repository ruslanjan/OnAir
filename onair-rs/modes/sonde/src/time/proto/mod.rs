// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Time signal stations: the minute frames of the amplitude time codes, and the calendar helpers.
//!
//! One symbol per second. DCF77 (77.5 kHz) drops the carrier to 15 % for 100 ms (0) or 200 ms (1), not at all in second 59; MSF
//! (60 kHz) switches it off for 100 ms, then for bit A 100 - 200 ms and bit B 200 - 300 ms, 500 ms at the minute marker; WWVB (60 kHz)
//! lowers it 17 dB for 200 (0), 500 (1) or 800 ms (marker); JJY (40 / 60 kHz) keeps it high for 800 (0), 500 (1) or 200 ms (marker);
//! BPC (68.5 kHz) drops it for 100 - 400 ms (two bits a second, 20 s frames); WWV / WWVH send the BCD frame as 100 Hz subcarrier
//! pulses (200 / 500 / 800 ms, none in second 0); HLA (5 MHz) the same with 170 / 470 / 770 ms pulses.
//! DCF77 and MSF announce the minute that begins at the next minute marker; the others the minute their frame starts.
//! `decode_minute` returns the UTC start of the minute the symbols were received in either way.

use crate::sonde::geo::{civil_from_days, days_from_civil};

mod decode_minute;
mod encode_minute;

pub use decode_minute::*;
pub use encode_minute::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Station {
    Dcf77,
    Msf,
    Wwvb,
    Jjy40,
    Jjy60,
    Wwv,
    Bpc,
    Hla,
}

pub const S0: u8 = 0;
pub const S1: u8 = 1;
pub const SB: u8 = 2;
pub const SAB: u8 = 3;
pub const SMARK: u8 = 4;
pub const SNONE: u8 = 5;
pub const SUNKNOWN: u8 = 6;

/// What a minute frame says.
#[derive(Clone, Debug, PartialEq)]
pub struct Fields {
    pub year: i64,
    pub month: i64,
    pub day: i64,
    pub doy: i64,
    pub hour: i64,
    pub minute: i64,
    /// 1 Monday .. 7 Sunday, -1 not sent.
    pub weekday: i64,
    /// The frame's time minus UTC, minutes.
    pub utc_offset_min: i64,
    /// Summer time in effect: 1, 0, -1 not sent.
    pub dst: i32,
    /// WWVB / WWV: 0 standard time, 1 DST ends today, 2 begins today, 3 in effect.
    pub dst_code: i32,
    pub dst_announce: bool,
    pub leap_announce: bool,
    pub leap_sign: i32,
    /// UT1 - UTC in 0.1 s (None: not sent).
    pub dut1: Option<i32>,
    pub call_bit: bool,
    pub leap_year: bool,
    /// UTC epoch second of the minute the symbols were received in (BPC: of the frame).
    pub utc_minute: i64,
    /// BPC: the frame's index 0..2.
    pub frame_index: i32,
}

/// Options of the encoder.
#[derive(Clone, Debug, Default)]
pub struct EncodeOpts {
    pub leap_announce: bool,
    pub leap_sign_negative: bool,
    pub dut1: i32,
    pub call_bit: bool,
}

type Field = (usize, i64);

pub struct Civil {
    pub y: i64,
    pub mo: i64,
    pub d: i64,
    pub h: i64,
    pub mi: i64,
    pub s: i64,
    pub doy: i64,
    pub wd: i64,
}

const W_MIN: [Field; 7] = [(1, 40), (2, 20), (3, 10), (5, 8), (6, 4), (7, 2), (8, 1)];
const W_HOUR: [Field; 6] = [(12, 20), (13, 10), (15, 8), (16, 4), (17, 2), (18, 1)];
const W_DOY: [Field; 10] = [
    (22, 200),
    (23, 100),
    (25, 80),
    (26, 40),
    (27, 20),
    (28, 10),
    (30, 8),
    (31, 4),
    (32, 2),
    (33, 1),
];
const MARKS: [usize; 7] = [0, 9, 19, 29, 39, 49, 59];

const D_MI: [Field; 7] = [
    (27, 40),
    (26, 20),
    (25, 10),
    (24, 8),
    (23, 4),
    (22, 2),
    (21, 1),
];
const D_HR: [Field; 6] = [(34, 20), (33, 10), (32, 8), (31, 4), (30, 2), (29, 1)];
const D_DY: [Field; 6] = [(41, 20), (40, 10), (39, 8), (38, 4), (37, 2), (36, 1)];
const D_WD: [Field; 3] = [(44, 4), (43, 2), (42, 1)];
const D_MO: [Field; 5] = [(49, 10), (48, 8), (47, 4), (46, 2), (45, 1)];
const D_YR: [Field; 8] = [
    (57, 80),
    (56, 40),
    (55, 20),
    (54, 10),
    (53, 8),
    (52, 4),
    (51, 2),
    (50, 1),
];

const M_YR: [Field; 8] = [
    (17, 80),
    (18, 40),
    (19, 20),
    (20, 10),
    (21, 8),
    (22, 4),
    (23, 2),
    (24, 1),
];
const M_MO: [Field; 5] = [(25, 10), (26, 8), (27, 4), (28, 2), (29, 1)];
const M_DY: [Field; 6] = [(30, 20), (31, 10), (32, 8), (33, 4), (34, 2), (35, 1)];
const M_WD: [Field; 3] = [(36, 4), (37, 2), (38, 1)];
const M_HR: [Field; 6] = [(39, 20), (40, 10), (41, 8), (42, 4), (43, 2), (44, 1)];
const M_MI: [Field; 7] = [
    (45, 40),
    (46, 20),
    (47, 10),
    (48, 8),
    (49, 4),
    (50, 2),
    (51, 1),
];

const V_MI: [Field; 7] = [
    (17, 40),
    (16, 20),
    (15, 10),
    (13, 8),
    (12, 4),
    (11, 2),
    (10, 1),
];
const V_HR: [Field; 6] = [(26, 20), (25, 10), (23, 8), (22, 4), (21, 2), (20, 1)];
const V_DY: [Field; 10] = [
    (41, 200),
    (40, 100),
    (38, 80),
    (37, 40),
    (36, 20),
    (35, 10),
    (33, 8),
    (32, 4),
    (31, 2),
    (30, 1),
];
const V_YU: [Field; 4] = [(7, 8), (6, 4), (5, 2), (4, 1)];
const V_YT: [Field; 4] = [(54, 80), (53, 40), (52, 20), (51, 10)];

const B_DU: [Field; 4] = [(40, 8), (41, 4), (42, 2), (43, 1)];
const B_YR: [Field; 8] = [
    (45, 80),
    (46, 40),
    (47, 20),
    (48, 10),
    (50, 8),
    (51, 4),
    (52, 2),
    (53, 1),
];
const J_YR: [Field; 8] = [
    (41, 80),
    (42, 40),
    (43, 20),
    (44, 10),
    (45, 8),
    (46, 4),
    (47, 2),
    (48, 1),
];
const J_WD: [Field; 3] = [(50, 4), (51, 2), (52, 1)];

#[cfg(test)]
mod tests;
