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

use super::{Estimate, LiveCal, LiveKind, Stage, Wizard};
use onair_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::sync::{Arc, Mutex};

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
}

impl CalibrateStatus {
    /// The ppm setting to apply when the measurement is done.
    pub fn new_ppm(&self) -> Option<f64> {
        (self.stage == Stage::Done && self.estimate.valid)
            .then_some(self.base_ppm + self.estimate.ppm)
    }
}

/// The UI's side of a [`CalibrateTap`].
#[derive(Clone)]
pub struct CalibrateHandle(Arc<Mutex<CalibrateStatus>>);

impl CalibrateHandle {
    pub fn status(&self) -> CalibrateStatus {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).clone()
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
        let mut wiz = if quick {
            Wizard::new(0.3, 60.0)
        } else {
            Wizard::new(0.05, 180.0)
        };
        wiz.start();
        let st = CalibrateStatus {
            stage: wiz.stage(),
            progress: 0.0,
            estimate: Estimate::default(),
            seconds: 0.0,
            text: wiz.status(),
            base_ppm,
        };
        let out = Arc::new(Mutex::new(st));
        let tap = CalibrateTap {
            live: LiveCal::new(kind, reference_hz),
            wiz,
            out: out.clone(),
            blocks: 0,
        };
        (tap, CalibrateHandle(out))
    }

    fn publish(&mut self) {
        let e = self.live.estimate();
        let sec = self.live.seconds();
        self.wiz.update(&e, sec);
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
