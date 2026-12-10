// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode S uplink: the 1030 MHz interrogations of ground radars and ACAS aircraft (port of C++ core/src/uplink).

pub mod msg;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Complex32, Generator, ModeId, Receiver, RxOutput, RxStatus};

pub const ID: ModeId = ModeId("mode_s_uplink");
/// The receiver's input rate: the 4 Mchip/s phase reversals of P6 need about 8 MHz.
pub const RATE: f64 = 10_000_000.0;

/// The mode's receiver.
pub struct UplinkReceiver {
    rx: rx::UplinkRx,
}

impl Default for UplinkReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl UplinkReceiver {
    pub fn new() -> Self {
        UplinkReceiver {
            rx: rx::UplinkRx::new(RATE),
        }
    }
    pub fn core(&mut self) -> &mut rx::UplinkRx {
        &mut self.rx
    }
}

impl Receiver for UplinkReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.rx.feed(iq, out);
    }
    fn status(&self) -> RxStatus {
        let c = &self.rx.counts;
        RxStatus {
            locked: self.rx.locked(),
            level_db: self.rx.noise_db(),
            snr_db: if self.rx.locked() {
                Some(self.rx.snr_db())
            } else {
                None
            },
            text: format!(
                "{} Mode S, {} Mode A/C, {} intermode, {} not decoded{}",
                c.mode_s,
                c.mode_a + c.mode_c,
                c.intermode_acs + c.intermode_ac,
                c.bad,
                if !self.rx.locked() && self.rx.pulses_seen() {
                    ", pulses only"
                } else {
                    ""
                }
            ),
            decodes: c.mode_s,
        }
    }
    fn reset(&mut self) {
        self.rx.reset_signal();
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(UplinkReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::UplinkGen::new(RATE, 25.0, 0.0, 5))
}
