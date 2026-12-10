// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Calibrate...": the live measurement of the radio's clock error from the
//! running engine (port of `calStart` / the IQ tap of the C++
//! `radio_ui.cpp`). The tap gives the source blocks to a [`LiveCal`] and a
//! [`Wizard`]; the UI reads [`CalibrateHandle::status`].
//!
//! The result is the error left on top of the ppm setting in use while it
//! measures: the new setting is `ppm in use + status.estimate.ppm`
//! ([`CalibrateStatus::new_ppm`]).

use super::{Estimate, LiveCal, LiveKind, QuickResult, Stage, Wizard, quick_check};
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// When no block came for this long (at most the time limit itself) after
/// the time limit, the handle says
/// that the measurement failed (the tap is not fed: B6).
const NO_FEED_GRACE: Duration = Duration::from_secs(3);

/// What the measurement says now.
#[derive(Debug, Clone, PartialEq)]
pub struct CalibrateStatus {
    pub stage: Stage,
    /// 0..1.
    pub progress: f64,
    /// The running (or final) estimate.
    pub estimate: Estimate,
    /// Seconds of signal measured.
    pub seconds: f64,
    /// One line for the dialog.
    pub text: String,
    /// The ppm setting while it measures.
    pub base_ppm: f64,
    /// A quick check: the verdict when it is done.
    pub quick: Option<QuickResult>,
}

impl CalibrateStatus {
    /// The ppm setting to apply when the measurement is done.
    /// A quick check gives a verdict, not a new setting.
    pub fn new_ppm(&self) -> Option<f64> {
        (self.stage == Stage::Done && self.estimate.valid && self.quick.is_none())
            .then_some(self.base_ppm + self.estimate.ppm)
    }
}

/// The UI's side of a [`CalibrateTap`].
#[derive(Clone)]
pub struct CalibrateHandle {
    out: Arc<Mutex<CalibrateStatus>>,
    t0: Instant,
    give_up: Duration,
}

impl CalibrateHandle {
    /// The status. When the tap gets no blocks (the receiver stopped, the
    /// engine did not add the tap), the measurement fails after its time
    /// limit and does not look for a reference forever (B6).
    pub fn status(&self) -> CalibrateStatus {
        let mut s = self.out.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let open = matches!(s.stage, Stage::Searching | Stage::Integrating);
        if open && self.t0.elapsed() > self.give_up + NO_FEED_GRACE.min(self.give_up) {
            s.stage = Stage::Failed;
            s.progress = 0.0;
            s.text = "No signal from the radio came to the measurement.".into();
        }
        s
    }
}

/// Measures the clock error against a reference of known frequency: an FM
/// station (its 19 kHz pilot) or a steady carrier (a time signal, an ATSC
/// pilot, an AM carrier, a beacon). Tune the radio so that the reference is
/// inside the band it captures.
pub struct CalibrateTap {
    live: LiveCal,
    wiz: Wizard,
    out: Arc<Mutex<CalibrateStatus>>,
    blocks: u32,
    t0: Instant,
    quick: bool,
}

impl CalibrateTap {
    /// `reference_hz`: the absolute frequency of the reference (for an FM
    /// station, its carrier). `quick`: a short check (0.3 ppm, 60 s) instead
    /// of the full measurement (0.05 ppm, 180 s). `base_ppm`: the ppm setting
    /// in use.
    pub fn new(
        kind: LiveKind,
        reference_hz: f64,
        quick: bool,
        base_ppm: f64,
    ) -> (CalibrateTap, CalibrateHandle) {
        let wiz = if quick {
            Wizard::new(0.3, 60.0)
        } else {
            Wizard::new(0.05, 180.0)
        };
        Self::with_wizard(
            kind,
            reference_hz,
            quick,
            base_ppm,
            wiz,
            if quick { 60.0 } else { 180.0 },
        )
    }

    /// [`CalibrateTap::new`] with a given wizard and time limit (seconds).
    pub(super) fn with_wizard(
        kind: LiveKind,
        reference_hz: f64,
        quick: bool,
        base_ppm: f64,
        mut wiz: Wizard,
        give_up: f64,
    ) -> (CalibrateTap, CalibrateHandle) {
        wiz.start();
        let st = CalibrateStatus {
            stage: wiz.stage(),
            progress: 0.0,
            estimate: Estimate::default(),
            seconds: 0.0,
            text: wiz.status(),
            base_ppm,
            quick: None,
        };
        let out = Arc::new(Mutex::new(st));
        let t0 = Instant::now();
        let tap = CalibrateTap {
            live: LiveCal::new(kind, reference_hz),
            wiz,
            out: out.clone(),
            blocks: 0,
            t0,
            quick,
        };
        let give_up = Duration::from_secs_f64(give_up.max(0.0));
        (tap, CalibrateHandle { out, t0, give_up })
    }

    fn publish(&mut self) {
        let e = self.live.estimate();
        // The time limit counts from the start, as in the C++ dialog: a
        // retune or a rate change sets the signal seconds back to 0 (B6).
        let wall = self.t0.elapsed().as_secs_f64();
        let sec = self.live.seconds();
        self.wiz.update(&e, sec.max(wall));
        let mut o = self.out.lock().unwrap_or_else(|e| e.into_inner());
        o.stage = self.wiz.stage();
        o.progress = self.wiz.progress();
        o.estimate = if self.wiz.result().valid {
            self.wiz.result().clone()
        } else {
            e
        };
        o.seconds = sec;
        o.text = self.wiz.status();
        if o.stage == Stage::Searching {
            o.text = format!("Looking for a reference signal ({wall:.0} s).");
        }
        if self.quick && o.stage == Stage::Done && o.estimate.valid {
            let q = quick_check(o.estimate.ppm, o.estimate.sigma_ppm);
            o.text = q.text.clone();
            o.quick = Some(q);
        }
    }
}

impl Tap for CalibrateTap {
    fn name(&self) -> &str {
        "calibrate"
    }
    fn wants(&self) -> TapMask {
        TapMask::IQ
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if matches!(self.wiz.stage(), Stage::Done | Stage::Failed) {
            return;
        }
        if let TapEvent::Iq { samples, tuning } = ev {
            self.live.push(samples, tuning.source_rate, tuning.center);
            self.blocks += 1;
            if self.blocks.is_multiple_of(10) {
                self.publish();
            }
        }
    }
}
