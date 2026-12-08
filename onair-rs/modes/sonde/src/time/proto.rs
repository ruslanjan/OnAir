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

impl Station {
    pub const ALL: [Station; 8] = [
        Station::Dcf77,
        Station::Msf,
        Station::Wwvb,
        Station::Jjy40,
        Station::Jjy60,
        Station::Wwv,
        Station::Bpc,
        Station::Hla,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Station::Dcf77 => "DCF77",
            Station::Msf => "MSF",
            Station::Wwvb => "WWVB",
            Station::Jjy40 => "JJY 40 kHz",
            Station::Jjy60 => "JJY 60 kHz",
            Station::Wwv => "WWV / WWVH",
            Station::Bpc => "BPC",
            Station::Hla => "HLA",
        }
    }
    pub fn from_name(s: &str) -> Option<Station> {
        Station::ALL.iter().copied().find(|k| k.name() == s)
    }
    pub fn khz(self) -> f64 {
        match self {
            Station::Dcf77 => 77.5,
            Station::Msf | Station::Wwvb | Station::Jjy60 => 60.0,
            Station::Jjy40 => 40.0,
            Station::Wwv => 10000.0,
            Station::Bpc => 68.5,
            Station::Hla => 5000.0,
        }
    }
    /// The code is in the AM audio (WWV, HLA); otherwise the carrier itself is keyed.
    pub fn hf(self) -> bool {
        matches!(self, Station::Wwv | Station::Hla)
    }
    /// Symbols per frame (BPC: 20 s frames).
    pub fn frame_len(self) -> usize {
        if self == Station::Bpc { 20 } else { 60 }
    }
    /// The station of a frequency (`pref60`: MSF, WWVB or JJY 60 at 60 kHz).
    pub fn for_khz(khz: f64, pref60: Station) -> Option<Station> {
        let near = |f: f64, tol: f64| (khz - f).abs() <= tol;
        if near(77.5, 1.5) {
            Some(Station::Dcf77)
        } else if near(40.0, 1.5) {
            Some(Station::Jjy40)
        } else if near(68.5, 1.5) {
            Some(Station::Bpc)
        } else if near(60.0, 1.5) {
            Some(
                if matches!(pref60, Station::Msf | Station::Wwvb | Station::Jjy60) {
                    pref60
                } else {
                    Station::Msf
                },
            )
        } else if [2500.0, 5000.0, 10000.0, 15000.0, 20000.0]
            .iter()
            .any(|&f| near(f, 8.0))
        {
            Some(Station::Wwv)
        } else {
            None
        }
    }
    pub fn site(self, hawaii: bool) -> (f64, f64) {
        match self {
            Station::Dcf77 => (50.0156, 9.0108),
            Station::Msf => (54.9113, -3.2786),
            Station::Wwvb => (40.6781, -105.0472),
            Station::Jjy40 => (37.3725, 140.8489),
            Station::Jjy60 => (33.4653, 130.1756),
            Station::Wwv if hawaii => (21.9878, -159.7650),
            Station::Wwv => (40.6798, -105.0418),
            Station::Bpc => (34.457, 115.837),
            Station::Hla => (36.387, 127.368),
        }
    }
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

impl Default for Fields {
    fn default() -> Self {
        Fields {
            year: 0,
            month: 0,
            day: 0,
            doy: 0,
            hour: 0,
            minute: 0,
            weekday: -1,
            utc_offset_min: 0,
            dst: -1,
            dst_code: -1,
            dst_announce: false,
            leap_announce: false,
            leap_sign: 0,
            dut1: None,
            call_bit: false,
            leap_year: false,
            utc_minute: 0,
            frame_index: -1,
        }
    }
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

fn put(b: &mut [u8; 60], f: &[Field], mut v: i64) {
    for &(pos, w) in f {
        if v >= w {
            b[pos] = 1;
            v -= w;
        }
    }
}

/// BCD value; None when a decimal digit is above 9.
fn get(b: &[u8; 60], f: &[Field]) -> Option<i64> {
    let (mut v, mut units, mut tens) = (0, 0, 0);
    for &(pos, w) in f {
        if b[pos] != 0 {
            v += w;
            if w < 10 {
                units += w;
            } else if w < 100 {
                tens += w / 10;
            }
        }
    }
    (units <= 9 && tens <= 9).then_some(v)
}

fn parity(b: &[u8; 60], from: usize, to: usize) -> u8 {
    b[from..=to].iter().fold(0, |p, &x| p ^ x)
}

pub fn is_leap(y: i64) -> bool {
    (y % 4 == 0 && y % 100 != 0) || y % 400 == 0
}

pub fn days_in_month(y: i64, m: i64) -> i64 {
    const D: [i64; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    if m == 2 && is_leap(y) {
        29
    } else {
        D[((m - 1).clamp(0, 11)) as usize]
    }
}

/// 1 Monday .. 7 Sunday (1970-01-01 was a Thursday).
pub fn weekday_of(days: i64) -> i64 {
    (days + 3).rem_euclid(7) + 1
}

fn now_year() -> i64 {
    let t = crate::sonde::extra::now_unix();
    civil_from_days((t / 86400.0).floor() as i64).0
}

fn full_year(yy: i64, hint: i64) -> i64 {
    let hint = if hint <= 0 { now_year() } else { hint };
    let mut y = hint - hint % 100 + yy;
    if y > hint + 50 {
        y -= 100;
    } else if y < hint - 50 {
        y += 100;
    }
    y
}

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

pub fn civil(t: i64) -> Civil {
    let days = t.div_euclid(86400);
    let sod = t.rem_euclid(86400);
    let (y, mo, d) = civil_from_days(days);
    Civil {
        y,
        mo,
        d,
        h: sod / 3600,
        mi: sod / 60 % 60,
        s: sod % 60,
        doy: days - days_from_civil(y, 1, 1) + 1,
        wd: weekday_of(days),
    }
}

fn last_sunday(y: i64, m: i64) -> i64 {
    let last = days_from_civil(y, m, days_in_month(y, m));
    last - weekday_of(last) % 7
}

/// The EU rule: last Sunday of March to last Sunday of October, 01:00 UTC.
pub fn eu_summer_time(utc: i64) -> bool {
    let c = civil(utc);
    let on = last_sunday(c.y, 3) * 86400 + 3600;
    let off = last_sunday(c.y, 10) * 86400 + 3600;
    utc >= on && utc < off
}

/// The US rule: from the second Sunday of March to the day before the first Sunday of November.
pub fn us_dst_on_date(y: i64, m: i64, d: i64) -> bool {
    let mar1 = days_from_civil(y, 3, 1);
    let nov1 = days_from_civil(y, 11, 1);
    let start = mar1 + (7 - weekday_of(mar1)) % 7 + 7;
    let end = nov1 + (7 - weekday_of(nov1)) % 7;
    let t = days_from_civil(y, m, d);
    t >= start && t < end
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

fn syms(a: &[u8; 60], b: Option<&[u8; 60]>) -> Vec<u8> {
    (0..60).map(|i| a[i] | b.map_or(0, |b| b[i] << 1)).collect()
}

fn bpc_ones(s: &[u8], a: usize, b: usize) -> u32 {
    s[a..=b]
        .iter()
        .map(|&v| u32::from(v & 1) + u32::from((v >> 1) & 1))
        .sum()
}

/// The 20 symbols of the BPC frame that starts at UTC second `t` (a multiple of 20).
pub fn encode_bpc_frame(t: i64) -> Vec<u8> {
    let m = t - t.rem_euclid(60);
    let idx = ((t - m) / 20) as u8;
    let c = civil(t + 8 * 3600);
    let mut s = vec![0u8; 20];
    let (h12, pm, yy) = (c.h % 12, u8::from(c.h >= 12), c.y % 100);
    s[0] = SNONE;
    s[1] = idx;
    s[3] = (h12 >> 2) as u8;
    s[4] = (h12 & 3) as u8;
    s[5] = (c.mi >> 4) as u8;
    s[6] = (c.mi >> 2 & 3) as u8;
    s[7] = (c.mi & 3) as u8;
    s[8] = (c.wd >> 2) as u8;
    s[9] = (c.wd & 3) as u8;
    s[10] = (pm << 1) | (bpc_ones(&s, 1, 9) & 1) as u8;
    s[11] = (c.d >> 4) as u8;
    s[12] = (c.d >> 2 & 3) as u8;
    s[13] = (c.d & 3) as u8;
    s[14] = (c.mo >> 2) as u8;
    s[15] = (c.mo & 3) as u8;
    s[16] = (yy >> 4 & 3) as u8;
    s[17] = (yy >> 2 & 3) as u8;
    s[18] = (yy & 3) as u8;
    s[19] = (((yy >> 6) & 1) << 1) as u8 | (bpc_ones(&s, 11, 18) & 1) as u8;
    s
}

/// The symbols of seconds 0 - 59 of the minute that starts at UTC second `m` (a multiple of 60).
pub fn encode_minute(st: Station, m: i64, o: &EncodeOpts) -> Vec<u8> {
    let mut a = [0u8; 60];
    let mut bb = [0u8; 60];
    match st {
        Station::Dcf77 => {
            let t = m + 60;
            let cest = eu_summer_time(t);
            let c = civil(t + if cest { 7200 } else { 3600 });
            a[15] = u8::from(o.call_bit);
            a[16] = u8::from(eu_summer_time(t) != eu_summer_time(t - t.rem_euclid(3600) + 3600));
            a[17] = u8::from(cest);
            a[18] = u8::from(!cest);
            a[19] = u8::from(o.leap_announce);
            a[20] = 1;
            put(&mut a, &D_MI, c.mi);
            put(&mut a, &D_HR, c.h);
            put(&mut a, &D_DY, c.d);
            put(&mut a, &D_WD, c.wd);
            put(&mut a, &D_MO, c.mo);
            put(&mut a, &D_YR, c.y % 100);
            a[28] = parity(&a, 21, 27);
            a[35] = parity(&a, 29, 34);
            a[58] = parity(&a, 36, 57);
            let mut s = syms(&a, None);
            s[59] = SNONE;
            s
        }
        Station::Msf => {
            let t = m + 60;
            let bst = eu_summer_time(t);
            let c = civil(t + if bst { 3600 } else { 0 });
            put(&mut a, &M_YR, c.y % 100);
            put(&mut a, &M_MO, c.mo);
            put(&mut a, &M_DY, c.d);
            put(&mut a, &M_WD, c.wd % 7);
            put(&mut a, &M_HR, c.h);
            put(&mut a, &M_MI, c.mi);
            for x in a.iter_mut().take(59).skip(53) {
                *x = 1;
            }
            let d = o.dut1.clamp(-8, 8);
            for i in 0..d.unsigned_abs() as usize {
                bb[if d > 0 { 1 } else { 9 } + i] = 1;
            }
            bb[53] = u8::from(eu_summer_time(t) != eu_summer_time(t + 3600));
            bb[54] = parity(&a, 17, 24) ^ 1;
            bb[55] = parity(&a, 25, 35) ^ 1;
            bb[56] = parity(&a, 36, 38) ^ 1;
            bb[57] = parity(&a, 39, 51) ^ 1;
            bb[58] = u8::from(bst);
            let mut s = syms(&a, Some(&bb));
            s[0] = SMARK;
            s
        }
        Station::Wwvb | Station::Jjy40 | Station::Jjy60 => {
            let jjy = st != Station::Wwvb;
            let c = civil(m + if jjy { 9 * 3600 } else { 0 });
            put(&mut a, &W_MIN, c.mi);
            put(&mut a, &W_HOUR, c.h);
            put(&mut a, &W_DOY, c.doy);
            if !jjy {
                let d = o.dut1;
                if d >= 0 {
                    a[36] = 1;
                    a[38] = 1;
                } else {
                    a[37] = 1;
                }
                put(&mut a, &B_DU, i64::from(d.abs()));
                put(&mut a, &B_YR, c.y % 100);
                a[55] = u8::from(is_leap(c.y));
                a[56] = u8::from(o.leap_announce);
                let (py, pm, pd) = civil_from_days(days_from_civil(c.y, c.mo, c.d) - 1);
                a[57] = u8::from(us_dst_on_date(c.y, c.mo, c.d));
                a[58] = u8::from(us_dst_on_date(py, pm, pd));
            } else {
                a[36] = parity(&a, 12, 18);
                a[37] = parity(&a, 1, 8);
                put(&mut a, &J_YR, c.y % 100);
                put(&mut a, &J_WD, c.wd % 7);
                a[53] = u8::from(o.leap_announce);
                a[54] = u8::from(o.leap_announce && !o.leap_sign_negative);
            }
            let mut s = syms(&a, None);
            for k in MARKS {
                s[k] = SMARK;
            }
            s
        }
        Station::Wwv => {
            let c = civil(m);
            let (py, pm, pd) = civil_from_days(days_from_civil(c.y, c.mo, c.d) - 1);
            a[2] = u8::from(us_dst_on_date(py, pm, pd));
            a[3] = u8::from(o.leap_announce);
            put(&mut a, &V_YU, c.y % 10);
            put(&mut a, &V_YT, c.y % 100 / 10 * 10);
            put(&mut a, &V_MI, c.mi);
            put(&mut a, &V_HR, c.h);
            put(&mut a, &V_DY, c.doy);
            a[50] = u8::from(o.dut1 >= 0);
            put(
                &mut a,
                &[(58, 4), (57, 2), (56, 1)],
                i64::from(o.dut1.abs().min(7)),
            );
            a[55] = u8::from(us_dst_on_date(c.y, c.mo, c.d));
            let mut s = syms(&a, None);
            for k in MARKS {
                s[k] = SMARK;
            }
            s[0] = SNONE;
            s
        }
        Station::Hla => {
            let c = civil(m + 9 * 3600);
            put(&mut a, &V_MI, c.mi);
            put(&mut a, &V_HR, c.h);
            put(&mut a, &V_DY, c.doy);
            let mut s = syms(&a, None);
            for k in (9..60).step_by(10) {
                s[k] = SMARK;
            }
            s[0] = SNONE;
            s
        }
        Station::Bpc => (0..3).flat_map(|i| encode_bpc_frame(m + 20 * i)).collect(),
    }
}

fn decode_bpc(s: &[u8], hint: i64) -> Option<Fields> {
    if s.len() < 20 || s[0] != SNONE || s[1..20].iter().any(|&v| v > 3) {
        return None;
    }
    let idx = s[1];
    if idx > 2 {
        return None;
    }
    if (bpc_ones(s, 1, 9) & 1) as u8 != s[10] & 1 || (bpc_ones(s, 11, 18) & 1) as u8 != s[19] & 1 {
        return None;
    }
    let v = |i: usize| i64::from(s[i]);
    let h12 = v(3) * 4 + v(4);
    let mi = v(5) * 16 + v(6) * 4 + v(7);
    let wd = v(8) * 4 + v(9);
    let d = v(11) * 16 + v(12) * 4 + v(13);
    let mo = v(14) * 4 + v(15);
    let yy = (v(19) >> 1) * 64 + v(16) * 16 + v(17) * 4 + v(18);
    if h12 > 11 || mi > 59 || !(1..=7).contains(&wd) || !(1..=12).contains(&mo) || yy > 99 {
        return None;
    }
    let mut f = Fields {
        year: full_year(yy, hint),
        ..Fields::default()
    };
    if d < 1 || d > days_in_month(f.year, mo) {
        return None;
    }
    let days = days_from_civil(f.year, mo, d);
    if weekday_of(days) != wd {
        return None;
    }
    f.month = mo;
    f.day = d;
    f.minute = mi;
    f.weekday = wd;
    f.hour = h12 + if v(10) >> 1 == 1 { 12 } else { 0 };
    f.doy = days - days_from_civil(f.year, 1, 1) + 1;
    f.utc_offset_min = 8 * 60;
    f.frame_index = i32::from(idx);
    f.utc_minute =
        days * 86400 + f.hour * 3600 + mi * 60 - f.utc_offset_min * 60 + i64::from(idx) * 20;
    Some(f)
}

/// Decode a frame (60 symbols, BPC 20), second 0 first. None when a fixed bit, a parity, a range or a marker is wrong.
/// `hint`: the year two-digit years are placed near (0: the computer's).
pub fn decode_minute(st: Station, sym: &[u8], hint: i64) -> Option<Fields> {
    if st == Station::Bpc {
        return decode_bpc(sym, hint);
    }
    if sym.len() < 60 {
        return None;
    }
    let mut a = [0u8; 60];
    let mut bb = [0u8; 60];
    for i in 0..60 {
        if sym[i] == SUNKNOWN {
            return None;
        }
        a[i] = if sym[i] < SMARK { sym[i] & 1 } else { 0 };
        bb[i] = if sym[i] < SMARK { (sym[i] >> 1) & 1 } else { 0 };
        if st != Station::Msf && (sym[i] == SB || sym[i] == SAB) {
            return None;
        }
    }
    let mark = |i: usize| sym[i] == SMARK;
    let mut f = Fields::default();
    match st {
        Station::Dcf77 => {
            if sym[59] != SNONE || sym[..59].iter().any(|&s| s >= SMARK) {
                return None;
            }
            if a[0] != 0 || a[20] != 1 || a[17] == a[18] {
                return None;
            }
            if parity(&a, 21, 28) != 0 || parity(&a, 29, 35) != 0 || parity(&a, 36, 58) != 0 {
                return None;
            }
            f.minute = get(&a, &D_MI)?;
            f.hour = get(&a, &D_HR)?;
            f.day = get(&a, &D_DY)?;
            f.weekday = get(&a, &D_WD)?;
            f.month = get(&a, &D_MO)?;
            f.year = full_year(get(&a, &D_YR)?, hint);
            if f.minute > 59
                || f.hour > 23
                || !(1..=12).contains(&f.month)
                || f.day < 1
                || f.day > days_in_month(f.year, f.month)
            {
                return None;
            }
            let days = days_from_civil(f.year, f.month, f.day);
            if f.weekday < 1 || weekday_of(days) != f.weekday {
                return None;
            }
            f.dst = i32::from(a[17]);
            f.utc_offset_min = if a[17] == 1 { 120 } else { 60 };
            f.dst_announce = a[16] == 1;
            f.leap_announce = a[19] == 1;
            f.call_bit = a[15] == 1;
            f.doy = days - days_from_civil(f.year, 1, 1) + 1;
            f.utc_minute =
                days * 86400 + f.hour * 3600 + f.minute * 60 - f.utc_offset_min * 60 - 60;
            Some(f)
        }
        Station::Msf => {
            if !mark(0) || sym[1..].iter().any(|&s| s >= SMARK) {
                return None;
            }
            const KM: [u8; 8] = [0, 1, 1, 1, 1, 1, 1, 0];
            if (0..8).any(|i| a[52 + i] != KM[i])
                || a[1..=16].iter().any(|&x| x != 0)
                || bb[17..=52].iter().any(|&x| x != 0)
                || bb[59] != 0
            {
                return None;
            }
            if parity(&a, 17, 24) ^ bb[54] == 0
                || parity(&a, 25, 35) ^ bb[55] == 0
                || parity(&a, 36, 38) ^ bb[56] == 0
                || parity(&a, 39, 51) ^ bb[57] == 0
            {
                return None;
            }
            let yy = get(&a, &M_YR)?;
            f.month = get(&a, &M_MO)?;
            f.day = get(&a, &M_DY)?;
            let w = get(&a, &M_WD)?;
            f.hour = get(&a, &M_HR)?;
            f.minute = get(&a, &M_MI)?;
            f.year = full_year(yy, hint);
            if f.minute > 59
                || f.hour > 23
                || !(1..=12).contains(&f.month)
                || f.day < 1
                || f.day > days_in_month(f.year, f.month)
                || w > 6
            {
                return None;
            }
            f.weekday = if w == 0 { 7 } else { w };
            let days = days_from_civil(f.year, f.month, f.day);
            if weekday_of(days) != f.weekday {
                return None;
            }
            let pos: i32 = bb[1..=8].iter().map(|&x| i32::from(x)).sum();
            let neg: i32 = bb[9..=16].iter().map(|&x| i32::from(x)).sum();
            if pos != 0 && neg != 0 {
                return None;
            }
            f.dut1 = Some(pos - neg);
            f.dst = i32::from(bb[58]);
            f.utc_offset_min = if bb[58] == 1 { 60 } else { 0 };
            f.dst_announce = bb[53] == 1;
            f.doy = days - days_from_civil(f.year, 1, 1) + 1;
            f.utc_minute =
                days * 86400 + f.hour * 3600 + f.minute * 60 - f.utc_offset_min * 60 - 60;
            Some(f)
        }
        Station::Wwvb | Station::Jjy40 | Station::Jjy60 | Station::Wwv => {
            for i in 0..60 {
                if st == Station::Wwv && i == 0 {
                    if sym[0] != SNONE {
                        return None;
                    }
                    continue;
                }
                if MARKS.contains(&i) != mark(i) || sym[i] == SNONE {
                    return None;
                }
            }
            let doy;
            if st == Station::Wwv {
                if [1, 8, 14, 18, 24, 27, 28, 34, 42, 43, 44, 45, 46, 47, 48]
                    .iter()
                    .any(|&i| a[i] != 0)
                {
                    return None;
                }
                let u = get(&a, &V_YU)?;
                let t = get(&a, &V_YT)?;
                f.minute = get(&a, &V_MI)?;
                f.hour = get(&a, &V_HR)?;
                doy = get(&a, &V_DY)?;
                if u > 9 {
                    return None;
                }
                f.year = full_year(t + u, hint);
                f.dst_code = i32::from(a[55] << 1 | a[2]);
                f.leap_announce = a[3] == 1;
                let du = i32::from(a[56]) + 2 * i32::from(a[57]) + 4 * i32::from(a[58]);
                f.dut1 = Some(if a[50] == 1 { du } else { -du });
            } else {
                let jjy = st != Station::Wwvb;
                if [4, 10, 11, 14, 20, 21, 24, 34, 35]
                    .iter()
                    .any(|&i| a[i] != 0)
                {
                    return None;
                }
                f.minute = get(&a, &W_MIN)?;
                f.hour = get(&a, &W_HOUR)?;
                doy = get(&a, &W_DOY)?;
                if jjy {
                    if [38, 40, 55, 56, 57, 58].iter().any(|&i| a[i] != 0) {
                        return None;
                    }
                    if a[36] != parity(&a, 12, 18) || a[37] != parity(&a, 1, 8) {
                        return None;
                    }
                    if f.minute == 15 || f.minute == 45 {
                        // the call sign replaces the year and weekday
                        f.year = if hint > 0 { hint } else { now_year() };
                    } else {
                        let yy = get(&a, &J_YR)?;
                        let w = get(&a, &J_WD)?;
                        if w > 6 {
                            return None;
                        }
                        f.year = full_year(yy, hint);
                        f.weekday = if w == 0 { 7 } else { w };
                    }
                    f.leap_announce = a[53] == 1;
                    f.leap_sign = if a[53] == 1 {
                        if a[54] == 1 { 1 } else { -1 }
                    } else {
                        0
                    };
                    f.utc_offset_min = 9 * 60;
                } else {
                    if a[44] != 0 || a[54] != 0 {
                        return None;
                    }
                    let plus = a[36] == 1 && a[37] == 0 && a[38] == 1;
                    let minus = a[36] == 0 && a[37] == 1 && a[38] == 0;
                    if !plus && !minus {
                        return None;
                    }
                    let d = get(&a, &B_DU)? as i32;
                    let yy = get(&a, &B_YR)?;
                    f.dut1 = Some(if plus { d } else { -d });
                    f.year = full_year(yy, hint);
                    f.leap_year = a[55] == 1;
                    if f.leap_year != is_leap(f.year) {
                        return None;
                    }
                    f.leap_announce = a[56] == 1;
                    f.dst_code = i32::from(a[57] << 1 | a[58]);
                }
            }
            if f.minute > 59
                || f.hour > 23
                || !(1..=if is_leap(f.year) { 366 } else { 365 }).contains(&doy)
            {
                return None;
            }
            f.doy = doy;
            let days = days_from_civil(f.year, 1, 1) + doy - 1;
            let (y, mo, d) = civil_from_days(days);
            (f.year, f.month, f.day) = (y, mo, d);
            if f.weekday > 0 && weekday_of(days) != f.weekday {
                return None;
            }
            if f.weekday < 0 {
                f.weekday = weekday_of(days);
            }
            if f.dst_code >= 0 {
                f.dst = i32::from(f.dst_code == 3 || f.dst_code == 1);
            }
            f.utc_minute = days * 86400 + f.hour * 3600 + f.minute * 60 - f.utc_offset_min * 60;
            Some(f)
        }
        Station::Hla => {
            if sym[0] != SNONE {
                return None;
            }
            for i in 1..60 {
                if (i % 10 == 9) != mark(i) || sym[i] == SNONE {
                    return None;
                }
            }
            if a[1..=8].iter().any(|&x| x != 0)
                || [
                    14, 18, 24, 27, 28, 34, 42, 43, 44, 45, 46, 47, 48, 50, 51, 52, 53, 54, 55, 56,
                    57, 58,
                ]
                .iter()
                .any(|&i| a[i] != 0)
            {
                return None;
            }
            f.minute = get(&a, &V_MI)?;
            f.hour = get(&a, &V_HR)?;
            let doy = get(&a, &V_DY)?;
            f.year = if hint > 0 { hint } else { now_year() };
            if f.minute > 59
                || f.hour > 23
                || !(1..=if is_leap(f.year) { 366 } else { 365 }).contains(&doy)
            {
                return None;
            }
            f.doy = doy;
            let days = days_from_civil(f.year, 1, 1) + doy - 1;
            let (y, mo, d) = civil_from_days(days);
            (f.year, f.month, f.day) = (y, mo, d);
            f.weekday = weekday_of(days);
            f.utc_offset_min = 9 * 60;
            f.utc_minute = days * 86400 + f.hour * 3600 + f.minute * 60 - f.utc_offset_min * 60;
            Some(f)
        }
        Station::Bpc => None,
    }
}

/// "2026-10-12 14:03 UTC (16:03 CEST)": the minute the frame names.
pub fn fields_text(f: &Fields, st: Station) -> String {
    let u = f.utc_minute
        + if matches!(st, Station::Dcf77 | Station::Msf) {
            60
        } else {
            0
        };
    let c = civil(u);
    let secs = st == Station::Bpc;
    let mut s = if secs {
        format!(
            "{:04}-{:02}-{:02} {:02}:{:02}:{:02} UTC",
            c.y, c.mo, c.d, c.h, c.mi, c.s
        )
    } else {
        format!(
            "{:04}-{:02}-{:02} {:02}:{:02} UTC",
            c.y, c.mo, c.d, c.h, c.mi
        )
    };
    if f.utc_offset_min != 0 {
        let z = match st {
            Station::Dcf77 => {
                if f.dst == 1 {
                    "CEST"
                } else {
                    "CET"
                }
            }
            Station::Msf => "BST",
            Station::Bpc => "CST",
            Station::Hla => "KST",
            _ => "JST",
        };
        if secs {
            s += &format!(
                " ({:02}:{:02}:{:02} {z})",
                f.hour,
                f.minute,
                f.frame_index.max(0) * 20
            );
        } else {
            s += &format!(" ({:02}:{:02} {z})", f.hour, f.minute);
        }
    } else if st == Station::Msf {
        s += " (GMT)";
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn every_station_round_trips() {
        // a few minutes around the year, DST changes and a leap year
        let times = [
            1780272000i64 + 12 * 3600 + 34 * 60,
            1774746000 - 120,
            1798761540,
            1709208000 + 60 * 7,
        ];
        for st in Station::ALL {
            for &t0 in &times {
                let m = t0 - t0.rem_euclid(60);
                let s = encode_minute(
                    st,
                    m,
                    &EncodeOpts {
                        dut1: -3,
                        ..EncodeOpts::default()
                    },
                );
                // HLA sends no year: the hint is the year of the Korean date
                let y = civil(m + if st == Station::Hla { 9 * 3600 } else { 0 }).y;
                let n = st.frame_len();
                for k in 0..60 / n {
                    let f = decode_minute(st, &s[k * n..k * n + n], y)
                        .unwrap_or_else(|| panic!("{st:?} {m}"));
                    assert_eq!(f.utc_minute, m + 20 * k as i64, "{st:?}");
                }
                // a wrong symbol is refused (or, by chance of the code, still a valid frame of another minute: never this one)
                let mut bad = s.clone();
                bad[25] = if bad[25] == S1 { S0 } else { S1 };
                if st != Station::Bpc {
                    assert!(
                        decode_minute(st, &bad, y).is_none_or(|f| f.utc_minute != m),
                        "{st:?}"
                    );
                }
            }
        }
        assert!(eu_summer_time(1780272000));
        assert!(!eu_summer_time(1798761540));
        assert_eq!(Station::for_khz(77.5, Station::Msf), Some(Station::Dcf77));
        assert_eq!(Station::for_khz(10000.0, Station::Msf), Some(Station::Wwv));
    }
}
