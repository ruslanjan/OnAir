// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! P25 phase 1 (TIA-102): receiver and test signal. The frame layer is `rusty_air_sdr_p25`.

pub mod rx;
pub mod signal;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Complex32, Generator, ModeId, Receiver, RxOutput, RxStatus};

pub use rx::P25Receiver;
pub use signal::{GenOptions, P25Gen};

pub const ID: ModeId = ModeId("p25");

impl Receiver for P25Receiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        P25Receiver::process(self, iq, out);
    }
    fn status(&self) -> RxStatus {
        P25Receiver::status(self)
    }
    fn reset(&mut self) {
        *self = P25Receiver::new();
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(P25Receiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(P25Gen::new(GenOptions::default()))
}
