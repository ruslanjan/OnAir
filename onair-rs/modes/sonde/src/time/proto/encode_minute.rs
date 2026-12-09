// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

pub(super) fn put(b: &mut [u8; 60], f: &[Field], mut v: i64) {
    for &(pos, w) in f {
        if v >= w {
            b[pos] = 1;
            v -= w;
        }
    }
}

/// BCD value; None when a decimal digit is above 9.
pub(super) fn get(b: &[u8; 60], f: &[Field]) -> Option<i64> {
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

pub(super) fn parity(b: &[u8; 60], from: usize, to: usize) -> u8 {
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

pub(super) fn now_year() -> i64 {
    let t = crate::sonde::extra::now_unix();
    civil_from_days((t / 86400.0).floor() as i64).0
}

pub(super) fn full_year(yy: i64, hint: i64) -> i64 {
    let hint = if hint <= 0 { now_year() } else { hint };
    let mut y = hint - hint % 100 + yy;
    if y > hint + 50 {
        y -= 100;
    } else if y < hint - 50 {
        y += 100;
    }
    y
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

pub(super) fn last_sunday(y: i64, m: i64) -> i64 {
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

pub(super) fn syms(a: &[u8; 60], b: Option<&[u8; 60]>) -> Vec<u8> {
    (0..60).map(|i| a[i] | b.map_or(0, |b| b[i] << 1)).collect()
}

pub(super) fn bpc_ones(s: &[u8], a: usize, b: usize) -> u32 {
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
