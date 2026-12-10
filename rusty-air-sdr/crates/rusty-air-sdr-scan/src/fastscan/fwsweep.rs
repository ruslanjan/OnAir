// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "HackRF firmware sweep" (C++ `core/src/fastscan/fwsweep.cpp` and the
//! firmware part of `app/scan/fast_scan_ui.cpp`): the firmware of the
//! radio does the tuning, which is several times faster than a retune from
//! the computer. Receive only, and no "record hits" or "name new signals"
//! (the radio cannot stay on one step).
//!
//! The firmware sweeps from a whole MHz in steps of [`FW_STEP_HZ`] at
//! [`FW_RATE_HZ`] and sends one block of [`FW_BLOCK_SAMPLES`] for each
//! step, centred [`FW_OFFSET_HZ`] over the step start.
//! [`plan_firmware_sweep`] makes a scan whose steps have the same centres;
//! [`run_firmware_sweep`] gives the blocks to a [`FastScanTap`] as if an
//! engine tuned to each centre. The UI talks to the tap through its
//! [`super::FastScanHandle`] as usual.

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_engine::{TapEvent, Tuning};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use super::api::{FastScanStart, ScanSpeed};
use super::park::ParkConfig;
use super::radio::auto_scan;
use super::ranges::{FreqRange, format_ranges, parse_ranges, span_of};
use super::tap::{FastScanTap, St};

/// The sample rate of the firmware sweep.
pub const FW_RATE_HZ: f64 = 20e6;
/// The step of the firmware (the 15 MHz baseband filter holds it).
pub const FW_STEP_HZ: f64 = 15e6;
/// The tuning over the step start.
pub const FW_OFFSET_HZ: f64 = 7.5e6;
/// Samples in one block of the firmware (16384 bytes less the header).
pub const FW_BLOCK_SAMPLES: usize = 8184;
/// The highest frequency of the firmware sweep.
const FW_MAX_MHZ: f64 = 7250.0;
/// The time that the scan waits for the block of its step: a lost block
/// comes again in the next round of the firmware.
const FW_TUNE_TIMEOUT_S: f64 = 5.0;

/// The range of the firmware, whole MHz.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwSweepPlan {
    pub lo_mhz: u16,
    pub hi_mhz: u16,
}

/// True when the firmware sweep can do this scan: a radio that sweeps by
/// itself, no recording of hits, and a range wider than one step.
pub fn firmware_sweep_applies(s: &FastScanStart) -> bool {
    let wide =
        span_of(&parse_ranges(&s.profile.bands, 6.25)).is_some_and(|sp| sp.width() > FW_STEP_HZ);
    s.radio.native_sweep && !s.park.record && wide
}

/// The firmware range and the scan to run with it: one range from a whole
/// MHz in whole steps, the parts that the user did not ask for excluded,
/// the step and dwell that fit one block, no settle time, no priority
/// steps and no parking. None when the bands are empty or too high.
pub fn plan_firmware_sweep(s: &FastScanStart) -> Option<(FwSweepPlan, FastScanStart)> {
    let bands = parse_ranges(&s.profile.bands, 6.25);
    let all = span_of(&bands)?;
    let lo_mhz = (all.lo_hz / 1e6).floor().max(1.0);
    let lo = lo_mhz * 1e6;
    let n = ((all.hi_hz - lo) / FW_STEP_HZ).ceil().max(1.0);
    let hi = lo + n * FW_STEP_HZ;
    if hi / 1e6 > FW_MAX_MHZ {
        return None;
    }
    let mut f = s.clone();
    if f.auto_params && all.width() > 150e6 {
        let a = auto_scan(&f.radio, all.width());
        f.profile.step_khz = a.step_khz;
        f.profile.threshold_db = f.profile.threshold_db.max(a.threshold_db);
    }
    f.auto_params = false;
    // the FFT must fit in one block: at most 4096 points at 20 Msps
    f.profile.step_khz = f.profile.step_khz.max(5.0);
    f.profile.dwell_ms = FW_BLOCK_SAMPLES as f64 / FW_RATE_HZ * 1e3;
    f.speed = ScanSpeed::Normal;
    f.settle_s = Some(0.0);
    f.tune_timeout_s = Some(FW_TUNE_TIMEOUT_S);
    f.park = ParkConfig::default();
    f.profile.priority_bands.clear();
    f.radio.rate_hz = FW_RATE_HZ;
    f.radio.usable_frac = FW_STEP_HZ / FW_RATE_HZ;
    f.radio.min_dwell_s = 0.0;
    f.radio.settle_s = 0.0;
    // the end is 1 Hz under the last step, so the plan has n whole steps
    f.profile.bands = format_ranges(&[FreqRange::new(lo, hi - 1.0)]);
    let mut excl = parse_ranges(&s.profile.exclusions, 6.25);
    let mut sorted = bands.clone();
    sorted.sort_by(|a, b| a.lo_hz.total_cmp(&b.lo_hz));
    let mut at = lo;
    for b in &sorted {
        if b.lo_hz > at {
            excl.push(FreqRange::new(at, b.lo_hz));
        }
        at = at.max(b.hi_hz);
    }
    if at < hi {
        excl.push(FreqRange::new(at, hi));
    }
    f.profile.exclusions = format_ranges(&excl);
    let p = FwSweepPlan {
        lo_mhz: lo_mhz as u16,
        hi_mhz: (hi / 1e6).round() as u16,
    };
    Some((p, f))
}

/// The blocks of a firmware sweep: (centre Hz, samples).
pub trait SweepBlocks {
    /// The next block; Ok(None) when none came in `wait`; Err when the
    /// radio is gone.
    fn next_block(&mut self, wait: Duration) -> Result<Option<(f64, Vec<Complex32>)>, String>;
}

/// Give the blocks to `tap` until the scan stops (the Stop of the UI, the
/// passes done), `stop` is set, or the radio fails. Send the start (from
/// [`plan_firmware_sweep`]) to the tap's handle first. `before`: the
/// tuning of the receiver before the scan (the scan reports it back as
/// the centre to tune to).
pub fn run_firmware_sweep(
    tap: &mut FastScanTap,
    blocks: &mut dyn SweepBlocks,
    before: Tuning,
    stop: &AtomicBool,
) -> Result<(), String> {
    let mut t = Tuning {
        source_rate: FW_RATE_HZ,
        ..before
    };
    let mut out = Vec::new();
    tap.step(&TapEvent::Tuned(&t), &mut out);
    if tap.st == St::Idle {
        return Err(if tap.snap.note.is_empty() {
            "the scan did not start".into()
        } else {
            tap.snap.note.clone()
        });
    }
    loop {
        if tap.st == St::Idle {
            return Ok(());
        }
        if stop.load(Ordering::Relaxed) {
            tap.stop(&mut out);
            tap.step(&TapEvent::Tuned(&t), &mut out);
            return Ok(());
        }
        match blocks.next_block(Duration::from_millis(100)) {
            Ok(Some((c, x))) => {
                t.center = c;
                tap.step(&TapEvent::Tuned(&t), &mut out);
                tap.step(
                    &TapEvent::Iq {
                        samples: &x,
                        tuning: &t,
                    },
                    &mut out,
                );
            }
            // the commands of the UI are read in each step
            Ok(None) => tap.step(&TapEvent::Tuned(&t), &mut out),
            Err(e) => {
                tap.snap.note = format!("The firmware sweep stopped: {e}");
                tap.stop(&mut out);
                tap.step(&TapEvent::Tuned(&t), &mut out);
                return Err(e);
            }
        }
        out.clear();
    }
}

#[cfg(test)]
#[path = "tests_fwsweep.rs"]
mod tests;
