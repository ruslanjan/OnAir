// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scan of a frequency range (C++ `core/src/fastscan`, the "Sweep"
//! tab of the Scan view): the radio is retuned step by step over the range
//! ("390-600" MHz, or the radio's "Whole span"); each step drops the
//! samples of the settle time, averages N FFTs of its own samples and puts
//! the usable bins on one grid. The result is current / average / max /
//! min / floor traces of the whole range with a coverage line, and a
//! channel list (peaks over the floor) with a rough type, seen count,
//! width, level, SNR, first and last seen, lockout and priority.
//!
//! * Pure parts: [`ranges`](parse_ranges), [`ScanProfile`] and the
//!   presets, the radio table ([`RadioProfile`]), the plan
//!   ([`plan_fast`]), the floor, the detector ([`find_candidates`],
//!   [`HitTracker`]), the channel qualifier ([`Qualifier`]) and the core
//!   ([`FastScanner`]).
//! * [`FastScanTap`]: the engine tap that drives the radio. The UI talks to
//!   it through [`FastScanHandle`]: commands ([`FastScanCmd`]) in, a
//!   [`FastScanSnapshot`] and [`FastScanEvent`]s out.
//!
//! * [`Park`]: "name new signals" and "record hits" keep the scan on a
//!   step for a moment and send the samples out ([`Capture`]).
//!
//! * [`run_firmware_sweep`]: the HackRF firmware sweep (the firmware
//!   tunes, the tap measures).
//!
//! Not ported: the floor file, the smart revisit order.

mod api;
mod core;
mod floor;
mod fwsweep;
mod hits;
mod park;
mod plan;
mod profile;
mod publish;
mod qualify;
mod radio;
mod ranges;
mod tap;

pub use api::{
    FastScanCmd, FastScanEvent, FastScanHandle, FastScanSnapshot, FastScanStart, PlanInfo,
    ScanPhase, ScanSpeed, ScanStats, radio_for_source,
};
pub use core::{FastScanner, NO_DB, Traces};
pub use fwsweep::{
    FW_BLOCK_SAMPLES, FW_OFFSET_HZ, FW_RATE_HZ, FW_STEP_HZ, FwSweepPlan, SweepBlocks, firmware_sweep_applies,
    plan_firmware_sweep, run_firmware_sweep,
};
pub use floor::{DynamicFloor, FloorParams, HopCalibration};
pub use hits::{Candidate, Hit, HitEvent, HitParams, HitTracker, find_candidates};
pub use park::{Capture, Park, ParkConfig};
pub use plan::{FastPlan, Hop, plan_fast};
pub use profile::{
    FastScanConfig, ScanProfile, builtin_profiles, parse_profile, serialize_profile, to_config,
    whole_span_profile,
};
pub use qualify::{
    ChannelInfo, Qualifier, QualifyParams, SigClass, class_hint, classify, is_image_of,
};
pub use radio::{
    AutoScan, RadioProfile, auto_scan, ceiling_mhz_per_s, guess_mode, profile_for_board,
    radio_profile, radio_profiles, whole_span,
};
pub use ranges::{FreqRange, format_ranges, in_ranges, parse_ranges, span_of};
pub use tap::FastScanTap;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_tap;
#[cfg(test)]
mod tests_width;
#[cfg(test)]
mod tests_qualify;
