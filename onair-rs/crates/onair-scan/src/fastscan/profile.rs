// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scan profile (C++ `fastscan/profile.cpp`): band list, step, dwell,
//! threshold over the floor, minimum time and hang time, as the Sweep tab
//! edits and keeps it; the built-in presets; "Whole span"; the scan
//! configuration of a profile.

use serde::{Deserialize, Serialize};

use super::floor::FloorParams;
use super::hits::HitParams;
use super::qualify::QualifyParams;
use super::radio::{RadioProfile, auto_scan, whole_span};
use super::ranges::{FreqRange, fmt_g, parse_ranges, span_of};

/// One preset of the Sweep tab.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ScanProfile {
    pub name: String,
    /// MHz ranges, comma separated ("390-600").
    pub bands: String,
    /// MHz ranges that never report (known interferers, FM broadcast).
    pub exclusions: String,
    /// MHz ranges visited more often.
    pub priority_bands: String,
    /// Bin width of the trace.
    pub step_khz: f64,
    /// Capture per step after the settle time.
    pub dwell_ms: f64,
    /// A hit starts this far over the floor of its bin.
    pub threshold_db: f64,
    /// Shorter bursts are ignored.
    pub min_dur_s: f64,
    /// A hit stays active this long after the signal goes.
    pub hang_s: f64,
    /// > 0: hits snap to this channel raster.
    pub channel_khz: f64,
}

impl Default for ScanProfile {
    fn default() -> Self {
        ScanProfile {
            name: "Custom".into(),
            bands: "118-137".into(),
            exclusions: String::new(),
            priority_bands: String::new(),
            step_khz: 12.5,
            dwell_ms: 4.0,
            threshold_db: 10.0,
            min_dur_s: 0.1,
            hang_s: 2.0,
            channel_khz: 0.0,
        }
    }
}

fn clean(s: &str) -> String {
    s.replace([';', '\n', '=', '|'], ",")
}

/// `key=value;key=value` (the C++ preference text; the same keys).
pub fn serialize_profile(p: &ScanProfile) -> String {
    format!(
        "name={};bands={};excl={};prio={};step={};dwell={};thr={};mindur={};hang={};chan={}",
        clean(&p.name),
        clean(&p.bands),
        clean(&p.exclusions),
        clean(&p.priority_bands),
        fmt_g(p.step_khz),
        fmt_g(p.dwell_ms),
        fmt_g(p.threshold_db),
        fmt_g(p.min_dur_s),
        fmt_g(p.hang_s),
        fmt_g(p.channel_khz)
    )
}

/// Read a profile; None when nothing in the text is readable. Values out
/// of range are clamped as in the C++.
pub fn parse_profile(s: &str) -> Option<ScanProfile> {
    let mut p = ScanProfile::default();
    let mut any = false;
    for kv in s.split(';') {
        let Some((k, v)) = kv.split_once('=') else {
            continue;
        };
        let d = v.trim().parse::<f64>().ok().filter(|d| d.is_finite());
        match (k, d) {
            ("name", _) => p.name = v.into(),
            ("bands", _) => p.bands = v.into(),
            ("excl", _) => p.exclusions = v.into(),
            ("prio", _) => p.priority_bands = v.into(),
            ("step", Some(d)) => p.step_khz = d.clamp(0.5, 1000.0),
            ("dwell", Some(d)) => p.dwell_ms = d.clamp(0.5, 500.0),
            ("thr", Some(d)) => p.threshold_db = d.clamp(3.0, 40.0),
            ("mindur", Some(d)) => p.min_dur_s = d.clamp(0.0, 60.0),
            ("hang", Some(d)) => p.hang_s = d.clamp(0.0, 120.0),
            ("chan", Some(d)) => p.channel_khz = d.clamp(0.0, 1000.0),
            _ => continue,
        }
        any = true;
    }
    any.then_some(p)
}

/// The built-in presets (C++ `builtinProfiles`).
pub fn builtin_profiles() -> Vec<ScanProfile> {
    let add = |name: &str, bands: &str, step, chan, thr, excl: &str, prio: &str| ScanProfile {
        name: name.into(),
        bands: bands.into(),
        step_khz: step,
        channel_khz: chan,
        threshold_db: thr,
        exclusions: excl.into(),
        priority_bands: prio.into(),
        ..ScanProfile::default()
    };
    vec![
        add("Airband 118-137", "118-137", 8.33, 25.0, 10.0, "", "121.5"),
        add(
            "Military UHF air 225-400",
            "225-400",
            25.0,
            25.0,
            10.0,
            "",
            "243.0, 282.8",
        ),
        add("Marine VHF", "156-162.025", 12.5, 25.0, 10.0, "", ""),
        add(
            "VHF/UHF amateur + PMR",
            "144-146, 430-440, 446-446.2",
            12.5,
            12.5,
            10.0,
            "",
            "",
        ),
        add("Public safety VHF", "150-174", 12.5, 12.5, 10.0, "", ""),
        add(
            "Everything 30-1000 MHz (no FM broadcast)",
            "30-1000",
            25.0,
            0.0,
            12.0,
            "87.5-108",
            "",
        ),
        add("FM broadcast", "87.5-108", 50.0, 100.0, 15.0, "", ""),
        add(
            "VHF + UHF 30-1000 MHz (quick look)",
            "30-1000",
            25.0,
            0.0,
            12.0,
            "87.5-108",
            "",
        ),
        add(
            "Airband + marine + public safety",
            "118-137, 156-162.025, 150-174",
            12.5,
            12.5,
            10.0,
            "",
            "",
        ),
    ]
}

/// "Whole span": the radio's whole range with the automatic step and dwell.
pub fn whole_span_profile(r: &RadioProfile) -> ScanProfile {
    let f = whole_span(r);
    let a = auto_scan(r, f.width());
    ScanProfile {
        name: "Whole span".into(),
        bands: format!("{}-{}", fmt_g(f.lo_hz / 1e6), fmt_g(f.hi_hz / 1e6)),
        step_khz: a.step_khz,
        dwell_ms: a.dwell_ms,
        threshold_db: a.threshold_db,
        min_dur_s: 0.0,
        hang_s: 3.0,
        ..ScanProfile::default()
    }
}

/// Everything a scan runs with.
#[derive(Debug, Clone, PartialEq)]
pub struct FastScanConfig {
    pub bands: Vec<FreqRange>,
    pub exclusions: Vec<FreqRange>,
    pub priority: Vec<FreqRange>,
    /// One priority step after this many ordinary ones.
    pub priority_every: usize,
    /// Wanted bin width (the FFT size is the power of two nearest to it).
    pub bin_hz: f64,
    pub dwell_s: f64,
    /// < 0: the radio's settle time.
    pub settle_s: f64,
    /// < 0: from the radio's usable part.
    pub crop_frac: f64,
    pub hits: HitParams,
    pub floor: FloorParams,
    pub qualify: QualifyParams,
    /// Weight of a new look in the average trace.
    pub avg_alpha: f32,
    /// The max-hold trace falls at this rate (0: holds for ever).
    pub maxhold_fall_db_per_s: f32,
    /// Stop after this many passes (0: until stopped).
    pub max_passes: u64,
    /// Go on when the radio does not confirm a tune in this time.
    pub tune_timeout_s: f64,
}

impl Default for FastScanConfig {
    fn default() -> Self {
        to_config(&ScanProfile::default(), false)
    }
}

/// The configuration of a profile (C++ `toConfig`). `fast`: the radio's
/// shortest dwell (the "Start fast scan" button) instead of the profile's.
pub fn to_config(p: &ScanProfile, fast: bool) -> FastScanConfig {
    let bands = parse_ranges(&p.bands, 6.25);
    let mut hits = HitParams {
        on_db: p.threshold_db as f32,
        off_db: (p.threshold_db - 3.0).max(2.0) as f32,
        min_dur_s: p.min_dur_s,
        hang_s: p.hang_s,
        merge_hz: (p.step_khz * 1e3).max(5000.0),
        ..HitParams::default()
    };
    if p.channel_khz > 0.0
        && let Some(s) = span_of(&bands)
    {
        hits.grid_step_hz = p.channel_khz * 1e3;
        hits.grid_origin_hz = s.lo_hz;
    }
    FastScanConfig {
        bands,
        exclusions: parse_ranges(&p.exclusions, 6.25),
        priority: parse_ranges(&p.priority_bands, 6.25),
        priority_every: 4,
        bin_hz: p.step_khz * 1e3,
        dwell_s: if fast { 0.0 } else { p.dwell_ms / 1e3 },
        settle_s: -1.0,
        crop_frac: -1.0,
        hits,
        floor: FloorParams::default(),
        qualify: QualifyParams::default(),
        avg_alpha: 0.2,
        maxhold_fall_db_per_s: 0.0,
        max_passes: 0,
        tune_timeout_s: 0.5,
    }
}
