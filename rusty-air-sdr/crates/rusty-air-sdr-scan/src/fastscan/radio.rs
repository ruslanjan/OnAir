// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What each radio family can do in a sweep (C++ `fastscan/radio_caps.cpp`
//! and the radio part of `plan.cpp`): the usable part of the rate, the
//! retune settle time, the shortest dwell, the DC spike and the tuning
//! range. The numbers are planning values from the documented limits of
//! the radios, not measurements of one unit.

use serde::{Deserialize, Serialize};

use super::ranges::FreqRange;

/// How a sweep is driven on one kind of radio.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RadioProfile {
    pub id: String,
    pub name: String,
    /// The capture rate for a sweep (the source's real rate replaces it).
    pub rate_hz: f64,
    /// The part of the rate kept per step (the rest is filter roll-off).
    pub usable_frac: f64,
    /// Typical time from the tune command to clean samples.
    pub settle_s: f64,
    /// The shortest useful capture per step.
    pub min_dwell_s: f64,
    /// Width of the DC spike as a part of the rate (0: no spike).
    pub dc_frac: f64,
    /// The tuning range of the radio.
    pub min_hz: f64,
    pub max_hz: f64,
    /// The firmware of the radio can sweep by itself (HackRF).
    pub native_sweep: bool,
}

impl Default for RadioProfile {
    fn default() -> Self {
        radio_profile("generic")
    }
}

type Row = (
    &'static str,
    &'static str,
    f64,
    f64,
    f64,
    f64,
    f64,
    f64,
    f64,
    bool,
);

//  id, name, rate, usable, settle, min dwell, dc frac, min Hz, max Hz, firmware sweep
const ROWS: &[Row] = &[
    (
        "rtlsdr",
        "RTL-SDR (R820T/E4000)",
        2.56e6,
        0.75,
        0.015,
        0.002,
        0.02,
        24e6,
        1766e6,
        false,
    ),
    (
        "airspy",
        "Airspy R2 / Mini",
        10e6,
        0.80,
        0.008,
        0.001,
        0.0,
        24e6,
        1800e6,
        false,
    ),
    (
        "hackrf",
        "HackRF One / Pro",
        20e6,
        0.75,
        0.010,
        0.0005,
        0.02,
        1e6,
        6000e6,
        true,
    ),
    (
        "sdrplay",
        "SDRplay RSP (8 MHz zero-IF)",
        8e6,
        0.85,
        0.006,
        0.001,
        0.0,
        1e3,
        2000e6,
        false,
    ),
    (
        "pluto",
        "PlutoSDR (USB 2)",
        4e6,
        0.75,
        0.006,
        0.002,
        0.02,
        70e6,
        6000e6,
        false,
    ),
    (
        "bladerf", "bladeRF", 20e6, 0.80, 0.002, 0.0005, 0.02, 47e6, 6000e6, false,
    ),
    (
        "lime", "LimeSDR", 20e6, 0.80, 0.0005, 0.0005, 0.02, 100e3, 3800e6, false,
    ),
    (
        "usrp",
        "USRP (UHD)",
        20e6,
        0.80,
        0.003,
        0.0005,
        0.02,
        70e6,
        6000e6,
        false,
    ),
    (
        "airspyhf",
        "Airspy HF+",
        0.768e6,
        0.80,
        0.003,
        0.002,
        0.0,
        500.0,
        260e6,
        false,
    ),
    (
        "rx888",
        "RX-888 MkII",
        64e6,
        0.75,
        0.003,
        0.001,
        0.02,
        10e3,
        1750e6,
        false,
    ),
    (
        "bandsim",
        "Simulated band",
        2.4e6,
        0.75,
        0.0,
        0.002,
        0.0,
        1e6,
        6000e6,
        false,
    ),
    (
        "generic",
        "Other radio",
        2.4e6,
        0.70,
        0.020,
        0.002,
        0.02,
        1e6,
        6000e6,
        false,
    ),
];

fn from_row(r: &Row) -> RadioProfile {
    RadioProfile {
        id: r.0.into(),
        name: r.1.into(),
        rate_hz: r.2,
        usable_frac: r.3,
        settle_s: r.4,
        min_dwell_s: r.5,
        dc_frac: r.6,
        min_hz: r.7,
        max_hz: r.8,
        native_sweep: r.9,
    }
}

/// Every known radio family.
pub fn radio_profiles() -> Vec<RadioProfile> {
    ROWS.iter().map(from_row).collect()
}

/// The profile of a family by its id; an unknown id gives "generic".
pub fn radio_profile(id: &str) -> RadioProfile {
    from_row(
        ROWS.iter()
            .find(|r| r.0 == id)
            .unwrap_or(&ROWS[ROWS.len() - 1]),
    )
}

/// The profile for a board or driver name ("RTL-SDR Blog V4", "hackrf",
/// "rtlusb"...). `max_rate_hz` > 0 lowers the rate to what the unit gives.
pub fn profile_for_board(board: &str, max_rate_hz: f64) -> RadioProfile {
    let b = board.to_lowercase();
    let has = |s: &str| b.contains(s);
    let id = if has("hackrf") {
        "hackrf"
    } else if has("rtl") {
        "rtlsdr"
    } else if has("rx888") {
        "rx888"
    } else if has("airspyhf") || has("airspy hf") {
        "airspyhf"
    } else if has("airspy") {
        "airspy"
    } else if has("sdrplay") || has("rsp") || has("mirics") {
        "sdrplay"
    } else if has("pluto") {
        "pluto"
    } else if has("blade") {
        "bladerf"
    } else if has("lime") {
        "lime"
    } else if has("usrp") || has("b2") {
        "usrp"
    } else if has("bandsim") || has("simulat") {
        "bandsim"
    } else {
        "generic"
    };
    let mut p = radio_profile(id);
    if max_rate_hz > 0.0 && p.rate_hz > max_rate_hz {
        p.rate_hz = max_rate_hz;
    }
    p
}

/// "Whole span": the range a family can tune (C++ `wholeSpan`).
pub fn whole_span(r: &RadioProfile) -> FreqRange {
    let (lo, hi) = match r.id.as_str() {
        "hackrf" => (1.0, 6000.0),
        "airspy" => (24.0, 1800.0),
        "sdrplay" => (1.0, 2000.0),
        "pluto" => (325.0, 3800.0),
        "bladerf" | "usrp" => (70.0, 6000.0),
        "lime" => (1.0, 3800.0),
        "airspyhf" => (0.5, 260.0),
        "rx888" => (0.01, 1750.0),
        _ => (25.0, 1700.0), // RTL-SDR R820T and unknown radios
    };
    FreqRange::new(lo * 1e6, hi * 1e6)
}

/// Step, dwell and threshold that suit a span (C++ `autoScan`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AutoScan {
    pub step_khz: f64,
    pub dwell_ms: f64,
    pub threshold_db: f64,
}

pub fn auto_scan(r: &RadioProfile, span_hz: f64) -> AutoScan {
    AutoScan {
        step_khz: if span_hz <= 100e6 {
            12.5
        } else if span_hz <= 1e9 {
            25.0
        } else {
            50.0
        },
        dwell_ms: if span_hz > 200e6 {
            (r.min_dwell_s * 1e3).max(2.0)
        } else {
            4.0
        },
        threshold_db: if span_hz > 1e9 { 12.0 } else { 10.0 },
    }
}

/// The highest sweep speed if the processing were free: usable MHz per
/// step over (settle + max(dwell, one FFT)).
pub fn ceiling_mhz_per_s(r: &RadioProfile, dwell_s: f64) -> f64 {
    let l = (r.rate_hz / 12500.0)
        .max(16.0)
        .log2()
        .round()
        .clamp(4.0, 18.0) as i32;
    let fft_s = f64::from(1u32 << l) / r.rate_hz;
    r.rate_hz * r.usable_frac / 1e6 / (r.settle_s + dwell_s.max(fft_s))
}

/// The mode a hit with no memory entry is heard in (C++ `guessMode`).
pub fn guess_mode(hz: f64) -> &'static str {
    if (118e6..=137e6).contains(&hz) || (225e6..=400e6).contains(&hz) {
        "am"
    } else {
        "fm"
    }
}
