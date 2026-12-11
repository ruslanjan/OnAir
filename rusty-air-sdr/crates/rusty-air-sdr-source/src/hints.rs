// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sample rate, centre frequency and format that a recording's file name gives.
//!
//! Names that are understood:
//! * RustyAirSDR: `rusty_air_sdr_ais_162.000MHz_2.4Msps_20261207-120000.cu8`
//! * SDR#: `SDRSharp_20240101_120000Z_100000000Hz_IQ.wav`
//! * SDR++: `baseband_100000000Hz_12-00-00_01-01-2024.wav`
//! * HDSDR: `HDSDR_20240101_120000Z_7100kHz_RF.wav`
//! * gqrx: `gqrx_20240101_120000_100000000_2400000_fc.raw` (cf32)
//! * rtl_433: `g001_433.92M_250k.cu8`
//! * any name with `<number>Msps`, `<number>ksps` or `<number>sps`
//! * AOR `iqdatIQ.bin` (cf32 at 1.125 Msps)

use crate::format::IqFormat;
use std::path::Path;

/// What a file name says about the recording. Every field is optional.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct NameHints {
    pub rate: Option<f64>,
    pub center: Option<f64>,
    pub format: Option<IqFormat>,
}

const MIN_RATE: f64 = 1_000.0;
const MAX_RATE: f64 = 500e6;
const MAX_FREQ: f64 = 1e12;

/// Reads the hints of a path (only its file name is used).
pub fn parse_path(path: &Path) -> NameHints {
    let name = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or_default();
    parse_name(name)
}

/// Reads the hints of a file name.
pub fn parse_name(name: &str) -> NameHints {
    let lower = name.to_ascii_lowercase();
    let (stem, ext) = match lower.rfind('.') {
        Some(p) => (&lower[..p], &lower[p + 1..]),
        None => (lower.as_str(), ""),
    };
    let mut h = NameHints {
        format: IqFormat::from_extension(ext),
        ..NameHints::default()
    };

    // AOR ariq_rcv
    if lower.starts_with("iqdatiq") && ext == "bin" {
        h.format = Some(IqFormat::CF32);
        h.rate = Some(1.125e6);
        return h;
    }

    let tokens: Vec<&str> = stem
        .split(['_', '-', ' '])
        .filter(|t| !t.is_empty())
        .collect();

    // gqrx: gqrx_<date>_<time>_<freq>_<rate>_fc.raw
    if tokens.first() == Some(&"gqrx") && tokens.last() == Some(&"fc") && tokens.len() >= 6 {
        let n = tokens.len();
        if let (Ok(f), Ok(r)) = (tokens[n - 3].parse::<f64>(), tokens[n - 2].parse::<f64>()) {
            if valid_freq(f) {
                h.center = Some(f);
            }
            if valid_rate(r) {
                h.rate = Some(r);
            }
            if ext == "raw" || h.format.is_none() {
                h.format = Some(IqFormat::CF32);
            }
            return h;
        }
    }

    // a rate: "<number>msps", "<number>ksps", "<number>sps"
    h.rate =
        find_unit(stem, &[("msps", 1e6), ("ksps", 1e3), ("sps", 1.0)]).filter(|r| valid_rate(*r));
    // a frequency: "<number>ghz", "<number>mhz", "<number>khz", "<number>hz"
    h.center = find_unit(
        stem,
        &[("ghz", 1e9), ("mhz", 1e6), ("khz", 1e3), ("hz", 1.0)],
    )
    .filter(|f| valid_freq(*f));

    // rtl_433: tokens "<number>M" (frequency) and "<number>k" (rate), case as written
    let orig_stem = name.get(..stem.len()).unwrap_or(name);
    for t in orig_stem.split('_') {
        if h.center.is_none()
            && let Some(v) = t.strip_suffix('M').and_then(parse_num)
            && valid_freq(v * 1e6)
        {
            h.center = Some(v * 1e6);
        } else if h.rate.is_none()
            && let Some(v) = t.strip_suffix('k').and_then(parse_num)
            && valid_rate(v * 1e3)
        {
            h.rate = Some(v * 1e3);
        }
    }
    h
}

fn valid_rate(r: f64) -> bool {
    r.is_finite() && (MIN_RATE..=MAX_RATE).contains(&r)
}

fn valid_freq(f: f64) -> bool {
    f.is_finite() && f > 0.0 && f <= MAX_FREQ
}

/// A plain decimal number ("433.92"), nothing else.
fn parse_num(t: &str) -> Option<f64> {
    if t.is_empty() || !t.bytes().all(|c| c.is_ascii_digit() || c == b'.') {
        return None;
    }
    t.parse::<f64>().ok()
}

/// The first "<number><unit>" in `s` (lower case), where the unit is one of
/// `units` (longest first) and is not followed by a letter. Returns number * scale.
fn find_unit(s: &str, units: &[(&str, f64)]) -> Option<f64> {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() {
        if b[i].is_ascii_digit() {
            let start = i;
            while i < b.len() && (b[i].is_ascii_digit() || b[i] == b'.') {
                i += 1;
            }
            let num = &s[start..i];
            let rest = &s[i..];
            for (u, scale) in units {
                if let Some(after) = rest.strip_prefix(u) {
                    let ends = after
                        .bytes()
                        .next()
                        .is_none_or(|c| !c.is_ascii_alphabetic());
                    if ends && let Some(v) = parse_num(num.trim_end_matches('.')) {
                        return Some(v * scale);
                    }
                }
            }
        } else {
            i += 1;
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rusty_air_sdr_name() {
        let h = parse_name("rusty_air_sdr_ais_162.000MHz_2.4Msps_20261207-120000.cu8");
        assert_eq!(h.center, Some(162e6));
        assert_eq!(h.rate, Some(2.4e6));
        assert_eq!(h.format, Some(IqFormat::Cu8));
        // a recording of OnAir SDR
        let h = parse_name("onair_dmr_403.653MHz_2.4Msps_20261209-195216.cs8");
        assert_eq!((h.center, h.rate), (Some(403.653e6), Some(2.4e6)));
    }

    #[test]
    fn sdrsharp_and_sdrpp() {
        let h = parse_name("SDRSharp_20240101_120000Z_100000000Hz_IQ.wav");
        assert_eq!(h.center, Some(100e6));
        assert_eq!(h.rate, None);
        let h = parse_name("baseband_145500000Hz_12-00-00_01-01-2024.wav");
        assert_eq!(h.center, Some(145.5e6));
    }

    #[test]
    fn hdsdr() {
        let h = parse_name("HDSDR_20240101_120000Z_7100kHz_RF.wav");
        assert_eq!(h.center, Some(7.1e6));
    }

    #[test]
    fn gqrx() {
        let h = parse_name("gqrx_20240101_120000_100000000_2400000_fc.raw");
        assert_eq!(h.center, Some(100e6));
        assert_eq!(h.rate, Some(2.4e6));
        assert_eq!(h.format, Some(IqFormat::CF32));
    }

    #[test]
    fn rtl433() {
        let h = parse_name("g001_433.92M_250k.cu8");
        assert_eq!(h.center, Some(433.92e6));
        assert_eq!(h.rate, Some(250e3));
        assert_eq!(h.format, Some(IqFormat::Cu8));
    }

    #[test]
    fn rates_and_formats() {
        assert_eq!(parse_name("x_2400000sps.cs8").rate, Some(2.4e6));
        assert_eq!(parse_name("x_250ksps.cs16").rate, Some(250e3));
        assert_eq!(parse_name("x_250ksps.cs16").format, Some(IqFormat::CI16));
        assert_eq!(parse_name("rec.fc32").format, Some(IqFormat::CF32));
        assert_eq!(parse_name("rec.cu16").format, Some(IqFormat::CU16));
        assert_eq!(parse_name("rec.xyz").format, None);
        let aor = parse_name("iqdatIQ.bin");
        assert_eq!(aor.rate, Some(1.125e6));
        assert_eq!(aor.format, Some(IqFormat::CF32));
    }

    #[test]
    fn junk_does_not_panic() {
        for n in [
            "",
            ".",
            "Hz",
            "....MHz",
            "1e999MHz.cu8",
            "0Hz",
            "é_ü_100MHz.cs8",
            "_k_M_.cu8",
            "99999999999999999999999Msps",
        ] {
            let h = parse_name(n);
            assert!(h.rate.is_none_or(valid_rate));
            assert!(h.center.is_none_or(valid_freq));
        }
        assert_eq!(parse_name("é_ü_100MHz.cs8").center, Some(100e6));
    }
}
