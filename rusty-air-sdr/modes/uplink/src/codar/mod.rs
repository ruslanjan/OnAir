// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CODAR / HF ocean radar: the FMCW sweeps of coastal HF radars (port of C++ core/src/codar). Receive only.

pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Complex32, Generator, Hz, ModeId, Receiver, RxOutput, RxStatus};

pub const ID: ModeId = ModeId("codar_hf_ocean_radar");
/// 1.8 MHz of the band at once.
pub const RATE: f64 = 2_000_000.0;
pub const DEFAULT_HZ: f64 = 13.5e6;

/// The mode's receiver.
pub struct CodarReceiver {
    rx: rx::CodarRx,
}

impl Default for CodarReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl CodarReceiver {
    pub fn new() -> Self {
        CodarReceiver {
            rx: rx::CodarRx::new(RATE),
        }
    }
}

impl Receiver for CodarReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.rx.feed(iq, out);
    }
    fn status(&self) -> RxStatus {
        let st = self.rx.stations();
        let text = match st.first() {
            None => "listening for ocean radar sweeps".to_owned(),
            Some(s) => format!(
                "{} radar{}, {:.0} kHz sweeps{}{}",
                st.len(),
                if st.len() == 1 { "" } else { "s" },
                s.bw_khz,
                if s.callsign.is_empty() { "" } else { ", ID " },
                s.callsign
            ),
        };
        RxStatus {
            locked: self.rx.locked(),
            level_db: self.rx.level_db(),
            snr_db: self.rx.snr_db(),
            text,
            decodes: self.rx.sweeps_ok,
        }
    }
    fn reset(&mut self) {
        self.rx.reset_detector();
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.rx.set_centre(center + offset);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(CodarReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::CodarGen::new(signal::GenConfig {
        radars: signal::test_radars(true),
        ..signal::GenConfig::default()
    }))
}
