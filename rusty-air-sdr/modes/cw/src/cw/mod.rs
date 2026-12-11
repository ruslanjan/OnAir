// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CW (Morse) skimmer: every CW signal around the dial decoded at once, 5 to 50 WPM, adaptive speed, Farnsworth
//! spacing and prosigns. Input: complex baseband at 48 kHz centred on the dial. Port of core/src/cw.

pub mod morse;
pub mod rx;
pub mod signal;

#[cfg(test)]
mod tests;

use crate::common::push_text;
use rusty_air_sdr_core::{
    Complex32, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};

pub const ID: ModeId = ModeId("cw");
pub const RATE: f64 = 48_000.0;

/// The receiver of the mode.
pub struct CwReceiver {
    sk: rx::CwSkimmer,
    focus_hz: f64,
}

impl Default for CwReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl CwReceiver {
    pub fn new() -> CwReceiver {
        Self::with_rate(RATE)
    }
    /// Any input rate of 24 kHz or more (the whole span form tiles what the rate allows).
    pub fn with_rate(rate: f64) -> CwReceiver {
        CwReceiver {
            sk: rx::CwSkimmer::new(rate),
            focus_hz: 0.0,
        }
    }
    pub fn skimmer(&self) -> &rx::CwSkimmer {
        &self.sk
    }
}

impl Receiver for CwReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut ev = rx::Events::default();
        self.sk.process(iq, &mut ev, &mut out.tables);
        for (ch, t) in ev.text {
            push_text(out, &ch, &t);
        }
        for (call, s) in ev.spots {
            out.decodes.push(rx::CwSkimmer::spot_decode(&call, &s));
        }
    }
    fn status(&self) -> RxStatus {
        let sig = self.sk.signals();
        let live: Vec<_> = sig.iter().filter(|s| s.live).collect();
        let decoding = live.iter().filter(|s| s.locked && s.chars > 0).count();
        let snr = self
            .sk
            .focus()
            .map(|f| f.snr_db)
            .or_else(|| live.iter().map(|s| s.snr_db).reduce(f32::max));
        RxStatus {
            locked: decoding > 0,
            level_db: self.sk.level_db(),
            snr_db: snr,
            text: format!(
                "{} signals, {} decoding, {}",
                live.len(),
                decoding,
                if self.sk.wide() {
                    format!("whole span +-{:.0} kHz", self.sk.span_half_hz() / 1000.0)
                } else if self.sk.single() {
                    format!("single frequency {:+.0} Hz", self.focus_hz)
                } else {
                    format!("+-{:.1} kHz", self.sk.window_hz() / 1000.0)
                }
            ),
            decodes: self.sk.decodes,
        }
    }
    fn reset(&mut self) {
        self.sk.reset();
        if self.sk.single() {
            self.sk.set_focus(self.focus_hz);
        }
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "span",
                "Span",
                if self.sk.wide() { "whole" } else { "window" },
                &["window", "whole"],
            ),
            Param::float(
                "window",
                "Window +- Hz",
                self.sk.window_hz(),
                1000.0,
                10_000.0,
            ),
            Param::float(
                "threshold",
                "Threshold dB",
                self.sk.threshold_db() as f64,
                4.0,
                30.0,
            ),
            Param::bool("single", "Single frequency (focus only)", self.sk.single()),
            Param::float("focus", "Focus Hz", self.focus_hz, -24_000.0, 24_000.0),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let f = || value.trim().parse::<f64>().unwrap_or(0.0);
        match key {
            "span" => self.sk.set_wide(value == "whole"),
            "window" => self.sk.set_window(f()),
            "threshold" => self.sk.set_threshold(f() as f32),
            "single" => {
                self.sk.set_single(value == "true");
                if value == "true" {
                    self.sk.set_focus(self.focus_hz);
                }
            }
            "focus" => {
                self.focus_hz = f();
                self.sk.set_focus(self.focus_hz);
            }
            _ => {}
        }
        Ok(())
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(CwReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::CwGen::new(RATE, signal::test_signals(), 0.02, 1))
}
