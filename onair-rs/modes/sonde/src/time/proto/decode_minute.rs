// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn decode_bpc(s: &[u8], hint: i64) -> Option<Fields> {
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
