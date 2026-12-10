// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pure helpers: frequency text, parsing, pixel mapping, time text and the
//! channel width of each mode. No egui here, so all of it is unit tested.

use onair_core::{Hz, ModeId};
use std::time::{SystemTime, UNIX_EPOCH};

/// Count of digits in the big frequency display (up to 999.999999999 GHz).
pub const FREQ_DIGITS: usize = 12;

/// "98.000 MHz", "1.090 GHz", "466.075 MHz", "12.5 kHz", "800 Hz".
pub fn format_freq(hz: Hz) -> String {
    if !hz.is_finite() {
        return "--".to_owned();
    }
    let a = hz.abs();
    if a >= 1e9 {
        format!("{:.6} GHz", hz / 1e9)
    } else if a >= 1e6 {
        format!("{:.4} MHz", hz / 1e6)
    } else if a >= 1e3 {
        format!("{:.2} kHz", hz / 1e3)
    } else {
        format!("{hz:.0} Hz")
    }
}

/// A signed offset: "+12.50 kHz", "-800 Hz".
pub fn format_offset(hz: Hz) -> String {
    let sign = if hz < 0.0 { "-" } else { "+" };
    format!("{sign}{}", format_freq(hz.abs()))
}

/// A sample rate: "2.400 MS/s", "48.0 kS/s".
pub fn format_rate(sps: f64) -> String {
    if !sps.is_finite() || sps <= 0.0 {
        "--".to_owned()
    } else if sps >= 1e6 {
        format!("{:.3} MS/s", sps / 1e6)
    } else if sps >= 1e3 {
        format!("{:.1} kS/s", sps / 1e3)
    } else {
        format!("{sps:.0} S/s")
    }
}

/// Parse a number with an optional SI suffix (k, M, G; case of k/m ignored
/// except M vs m is treated as mega because nobody types milli-hertz here).
/// `default_scale` applies when there is no suffix.
pub fn parse_si(text: &str, default_scale: f64) -> Option<f64> {
    let t = text.trim().replace([' ', '_'], "");
    let t = t
        .trim_end_matches("Hz")
        .trim_end_matches("hz")
        .trim_end_matches("S/s")
        .trim_end_matches("sps");
    if t.is_empty() {
        return None;
    }
    let (num, scale) = match t.chars().last() {
        Some('k' | 'K') => (&t[..t.len() - 1], 1e3),
        Some('m' | 'M') => (&t[..t.len() - 1], 1e6),
        Some('g' | 'G') => (&t[..t.len() - 1], 1e9),
        _ => (t, default_scale),
    };
    let v: f64 = num.parse().ok()?;
    let v = v * scale;
    v.is_finite().then_some(v)
}

/// A frequency typed by the user: plain numbers are MHz ("98.5"), or with a
/// suffix ("1090M", "162025k", "1.09G"). Range 0..1 THz.
pub fn parse_freq_mhz(text: &str) -> Option<Hz> {
    parse_si(text, 1e6).filter(|v| (0.0..1e12).contains(v))
}

/// A sample rate typed by the user: plain numbers are samples/s, "2.4M" works.
/// Empty text means "unknown" (None).
pub fn parse_rate(text: &str) -> Option<f64> {
    parse_si(text, 1.0).filter(|v| *v >= 1.0 && *v <= 1e9)
}

/// The decimal digits of a frequency, most significant first (Hz resolution).
pub fn freq_digits(hz: Hz) -> [u8; FREQ_DIGITS] {
    let mut v = hz
        .max(0.0)
        .round()
        .min(10f64.powi(FREQ_DIGITS as i32) - 1.0) as u64;
    let mut d = [0u8; FREQ_DIGITS];
    for slot in d.iter_mut().rev() {
        *slot = (v % 10) as u8;
        v /= 10;
    }
    d
}

/// Index of the first significant digit (the ones before it are drawn dim).
pub fn first_significant(d: &[u8; FREQ_DIGITS]) -> usize {
    d.iter().position(|&x| x != 0).unwrap_or(FREQ_DIGITS - 1)
}

/// Step a frequency by `steps` units of the digit at `index` (0 = most significant).
pub fn step_digit(hz: Hz, index: usize, steps: i32) -> Hz {
    let pow = (FREQ_DIGITS - 1 - index.min(FREQ_DIGITS - 1)) as i32;
    let max = 10f64.powi(FREQ_DIGITS as i32) - 1.0;
    (hz.round() + f64::from(steps) * 10f64.powi(pow)).clamp(0.0, max)
}

/// Round an offset to a sensible tuning step for the mode.
pub fn snap_offset(offset: Hz, step: Hz) -> Hz {
    if step <= 0.0 {
        offset
    } else {
        (offset / step).round() * step
    }
}

/// Tuning step of a mode when clicking on the spectrum (from its bandwidth).
pub fn tuning_step(mode: ModeId) -> Hz {
    onair_modes::registry::info(mode).map_or(1_000.0, |i| i.tuning_step())
}

/// The channel the mode listens to, as (low, high) edges relative to the
/// channel offset, in Hz. Used for the marker on the spectrum.
pub fn mode_band(mode: ModeId) -> (Hz, Hz) {
    onair_modes::registry::info(mode).map_or((-5_000.0, 5_000.0), |i| i.band())
}

/// The channel marker with the receiver's own settings: a `bandwidth_khz`
/// setting gives the width, `low_cut_hz` / `high_cut_hz` give a sideband.
/// Without them it is [`mode_band`].
pub fn channel_band(mode: ModeId, params: &[onair_core::Param]) -> (Hz, Hz) {
    let (lo, hi) = mode_band(mode);
    let num = |key: &str| {
        params
            .iter()
            .find(|p| p.key == key)
            .and_then(|p| p.value.trim().parse::<f64>().ok())
            .filter(|v| v.is_finite())
    };
    if let Some(khz) = num("bandwidth_khz").filter(|v| *v > 0.0) {
        let c = (lo + hi) / 2.0;
        return (c - khz * 500.0, c + khz * 500.0);
    }
    if let Some(high) = num("high_cut_hz").filter(|v| *v > 0.0) {
        let low = num("low_cut_hz").unwrap_or(0.0).clamp(0.0, high - 1.0);
        return if hi <= 0.0 {
            (-high, -low)
        } else {
            (low, high)
        };
    }
    (lo, hi)
}

/// Days since 1970-01-01 to (year, month, day), proleptic Gregorian
/// (H. Hinnant's civil_from_days).
pub fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// Seconds since the epoch (negative before 1970), with fractions.
pub fn unix_seconds(t: SystemTime) -> f64 {
    match t.duration_since(UNIX_EPOCH) {
        Ok(d) => d.as_secs_f64(),
        Err(e) => -e.duration().as_secs_f64(),
    }
}

/// "14:03:07.250" (UTC), for the decode table.
pub fn time_of_day_utc(t: SystemTime) -> String {
    let ms = (unix_seconds(t) * 1000.0).floor() as i64;
    let day_ms = ms.rem_euclid(86_400_000);
    let (h, m, s, f) = (
        day_ms / 3_600_000,
        day_ms / 60_000 % 60,
        day_ms / 1000 % 60,
        day_ms % 1000,
    );
    format!("{h:02}:{m:02}:{s:02}.{f:03}")
}

/// "2026-12-07T14:03:07.250Z", for the JSON export.
pub fn iso_utc(t: SystemTime) -> String {
    let ms = (unix_seconds(t) * 1000.0).floor() as i64;
    let days = ms.div_euclid(86_400_000);
    let (y, mo, d) = civil_from_days(days);
    format!("{y:04}-{mo:02}-{d:02}T{}Z", time_of_day_utc(t))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn freq_text() {
        assert_eq!(format_freq(98.0e6), "98.0000 MHz");
        assert_eq!(format_freq(1.09e9), "1.090000 GHz");
        assert_eq!(format_freq(12_500.0), "12.50 kHz");
        assert_eq!(format_freq(800.0), "800 Hz");
        assert_eq!(format_offset(-12_500.0), "-12.50 kHz");
        assert_eq!(format_offset(0.0), "+0 Hz");
        assert_eq!(format_freq(f64::NAN), "--");
        assert_eq!(format_rate(2.4e6), "2.400 MS/s");
        assert_eq!(format_rate(48_000.0), "48.0 kS/s");
    }

    #[test]
    fn parse_frequency() {
        assert_eq!(parse_freq_mhz("98.5"), Some(98.5e6));
        assert_eq!(parse_freq_mhz(" 1090M "), Some(1090e6));
        assert_eq!(parse_freq_mhz("162025k"), Some(162.025e6));
        assert_eq!(parse_freq_mhz("1.09G"), Some(1.09e9));
        assert_eq!(parse_freq_mhz("100 MHz"), Some(100e6));
        assert_eq!(parse_freq_mhz(""), None);
        assert_eq!(parse_freq_mhz("abc"), None);
        assert_eq!(parse_freq_mhz("-5"), None);
        assert_eq!(parse_freq_mhz("inf"), None);
    }

    #[test]
    fn parse_sample_rate() {
        assert_eq!(parse_rate("2.4M"), Some(2.4e6));
        assert_eq!(parse_rate("2400000"), Some(2.4e6));
        assert_eq!(parse_rate("48k"), Some(48e3));
        assert_eq!(parse_rate(""), None);
        assert_eq!(parse_rate("0"), None);
    }

    #[test]
    fn digits_and_steps() {
        let d = freq_digits(100.0e6);
        assert_eq!(d, [0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(first_significant(&d), 3);
        assert_eq!(first_significant(&freq_digits(0.0)), FREQ_DIGITS - 1);
        // index 6 is the 100 kHz digit
        assert_eq!(step_digit(100.0e6, 6, 1), 100.1e6);
        assert_eq!(step_digit(100.0e6, 6, -3), 99.7e6);
        assert_eq!(step_digit(5.0, 11, -10), 0.0);
        assert_eq!(freq_digits(-1.0), [0; FREQ_DIGITS]);
    }

    #[test]
    fn snapping() {
        assert_eq!(snap_offset(12_345.0, 1000.0), 12_000.0);
        assert_eq!(snap_offset(12_345.0, 0.0), 12_345.0);
    }

    #[test]
    fn bands_are_ordered() {
        for d in onair_modes::registry::all() {
            let m = d.info.id;
            let (lo, hi) = mode_band(m);
            assert!(lo < hi, "{m:?}");
            assert!(tuning_step(m) > 0.0);
        }
        assert_eq!(tuning_step(ModeId("fm")), 10_000.0);
        assert_eq!(tuning_step(ModeId("usb")), 100.0);
        assert_eq!(tuning_step(ModeId("adsb")), 100_000.0);
        assert_eq!(mode_band(ModeId("lsb")), (-2_800.0, 0.0));
        assert_eq!(mode_band(ModeId("no-such-mode")), (-5_000.0, 5_000.0));
    }

    #[test]
    fn the_marker_follows_the_settings() {
        let p = |k: &str, v: &str| onair_core::Param {
            key: k.into(),
            label: k.into(),
            value: v.into(),
            kind: onair_core::ParamKind::Text,
        };
        assert_eq!(channel_band(ModeId("nfm"), &[]), (-6_250.0, 6_250.0));
        assert_eq!(
            channel_band(ModeId("nfm"), &[p("bandwidth_khz", "25")]),
            (-12_500.0, 12_500.0)
        );
        assert_eq!(
            channel_band(ModeId("nfm"), &[p("bandwidth_khz", "x")]),
            (-6_250.0, 6_250.0)
        );
        let cuts = [p("low_cut_hz", "100"), p("high_cut_hz", "2400")];
        assert_eq!(channel_band(ModeId("usb"), &cuts), (100.0, 2_400.0));
        assert_eq!(channel_band(ModeId("lsb"), &cuts), (-2_400.0, -100.0));
    }

    #[test]
    fn time_text() {
        assert_eq!(civil_from_days(0), (1970, 1, 1));
        assert_eq!(civil_from_days(20_794), (2026, 12, 7));
        assert_eq!(civil_from_days(-1), (1969, 12, 31));
        let t = UNIX_EPOCH + Duration::from_millis(1_796_652_187_250);
        assert_eq!(time_of_day_utc(t), "14:03:07.250");
        assert_eq!(iso_utc(t), "2026-12-07T14:03:07.250Z");
    }
}
