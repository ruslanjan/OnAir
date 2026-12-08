// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi channel plans for 2.4, 5 and 6 GHz (IEEE 802.11-2020 Annex E, 802.11ax-2021 Annex E.4). Port of core/src/wifi/wifi_chan.cpp.

pub const BAND24: i32 = 0;
pub const BAND5: i32 = 1;
pub const BAND6: i32 = 2;

pub fn band_name(b: i32) -> &'static str {
    match b {
        BAND24 => "2.4 GHz",
        BAND5 => "5 GHz",
        BAND6 => "6 GHz",
        _ => "?",
    }
}

/// The Wi-Fi band of a frequency, -1 outside them.
pub fn band_of_mhz(m: f64) -> i32 {
    if (2400.0..=2500.0).contains(&m) {
        BAND24
    } else if (5150.0..=5895.0).contains(&m) {
        BAND5
    } else if (5925.0..=7125.0).contains(&m) {
        BAND6
    } else {
        -1
    }
}

pub fn valid_channel(band: i32, ch: i32) -> bool {
    match band {
        BAND24 => (1..=14).contains(&ch),
        BAND5 => {
            ((36..=64).contains(&ch) && ch % 4 == 0)
                || ((100..=144).contains(&ch) && ch % 4 == 0)
                || ((149..=177).contains(&ch) && ch % 4 == 1)
        }
        BAND6 => ch == 2 || ((1..=233).contains(&ch) && ch % 4 == 1),
        _ => false,
    }
}

/// Centre of a 20 MHz channel, 0 for a number not in the band.
pub fn channel_mhz(band: i32, ch: i32) -> f64 {
    match band {
        BAND24 => match ch {
            1..=13 => 2407.0 + 5.0 * ch as f64,
            14 => 2484.0,
            _ => 0.0,
        },
        BAND5 if valid_channel(BAND5, ch) => 5000.0 + 5.0 * ch as f64,
        BAND6 if ch == 2 => 5935.0,
        BAND6 if valid_channel(BAND6, ch) => 5950.0 + 5.0 * ch as f64,
        _ => 0.0,
    }
}

/// The channel of a band nearest to a frequency within `tol` MHz, 0 none.
pub fn channel_of(band: i32, mhz: f64, tol: f64) -> i32 {
    let hi = match band {
        BAND24 => 14,
        BAND5 => 177,
        _ => 233,
    };
    let mut best = 0;
    let mut bd = tol + 1e-9;
    for c in 1..=hi {
        let f = channel_mhz(band, c);
        if f > 0.0 && (f - mhz).abs() < bd {
            bd = (f - mhz).abs();
            best = c;
        }
    }
    best
}

pub fn is_psc(c: i32) -> bool {
    (5..=229).contains(&c) && (c - 5) % 16 == 0
}

pub fn is_dfs(c: i32) -> bool {
    (52..=64).contains(&c) || (100..=144).contains(&c)
}

pub fn unii(band: i32, c: i32) -> &'static str {
    match band {
        BAND5 => match c {
            36..=48 => "UNII-1",
            52..=64 => "UNII-2A",
            100..=144 => "UNII-2C",
            149..=165 => "UNII-3",
            169..=177 => "UNII-4",
            _ => "",
        },
        BAND6 => match c {
            1..=93 => "UNII-5",
            97..=113 => "UNII-6",
            117..=185 => "UNII-7",
            189..=233 => "UNII-8",
            _ => "",
        },
        _ => "",
    }
}

/// 1 for the 5 GHz classes (115 - 130), 2 for 131 - 137, 0 for 2.4 GHz (81 - 84), -1 unknown.
pub fn operating_class_band(oc: i32) -> i32 {
    match oc {
        81..=84 => BAND24,
        115..=130 => BAND5,
        131..=137 => BAND6,
        _ => -1,
    }
}

/// The centre channel (CCFS0) of the 40 / 80 / 160 / 320 MHz channel that holds the 20 MHz primary; 20 MHz: the primary; 0 none.
pub fn block_centre_channel(band: i32, p: i32, w: i32) -> i32 {
    if w <= 20 {
        return p;
    }
    if band == BAND24 {
        return if w == 40 { p + 2 } else { 0 };
    }
    let span = w / 20 * 4;
    if band == BAND6 {
        if !(1..=233).contains(&p) {
            return 0;
        }
        let start = 1 + (p - 1) / span * span;
        let c = start + span / 2 - 2;
        return if c <= 233 { c } else { 0 };
    }
    if !valid_channel(BAND5, p) {
        return 0;
    }
    let t: &[i32] = match w {
        40 => &[
            36, 44, 52, 60, 100, 108, 116, 124, 132, 140, 149, 157, 165, 173,
        ],
        80 => &[36, 52, 100, 116, 132, 149, 165],
        160 => &[36, 100, 149],
        _ => return 0,
    };
    t.iter()
        .find(|&&s| p >= s && p < s + span)
        .map(|s| s + span / 2 - 2)
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plans() {
        assert_eq!(channel_mhz(BAND24, 6), 2437.0);
        assert_eq!(channel_mhz(BAND24, 14), 2484.0);
        assert_eq!(channel_mhz(BAND5, 36), 5180.0);
        assert_eq!(channel_mhz(BAND5, 37), 0.0);
        assert_eq!(channel_mhz(BAND6, 2), 5935.0);
        assert_eq!(channel_mhz(BAND6, 5), 5975.0);
        assert_eq!(channel_of(BAND5, 5181.0, 2.5), 36);
        assert_eq!(band_of_mhz(5975.0), BAND6);
        assert_eq!(block_centre_channel(BAND5, 36, 80), 42);
        assert_eq!(block_centre_channel(BAND5, 149, 80), 155);
        assert_eq!(block_centre_channel(BAND5, 100, 160), 114);
        assert_eq!(block_centre_channel(BAND6, 5, 80), 7);
        assert_eq!(block_centre_channel(BAND6, 37, 160), 47);
        assert!(is_psc(37) && is_dfs(100) && unii(BAND6, 100) == "UNII-6");
    }
}
