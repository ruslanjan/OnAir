// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ACARS receiver and generator (VHF, AM with 2400 bit/s MSK, input 48 kHz complex, one channel).
//!
//! Port of core/src/acars/acars_chan.cpp (demodulator and framer), acars_rx.cpp (block handling) and
//! acars_gen.cpp / acars_proto.cpp (test signal). The block layer (check sequence, repair, fields, labels)
//! is `onair_acars`.

mod rx;
mod signal;

#[cfg(test)]
mod tests;

use onair_core::{Complex32, Generator, ModeId, Receiver, RxOutput, RxStatus};

pub use rx::AcarsReceiver;
pub use signal::{AcarsGen, GenOptions};

impl Receiver for AcarsReceiver {
    fn mode(&self) -> ModeId {
        ModeId::Acars
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        AcarsReceiver::process(self, iq, out);
    }
    fn status(&self) -> RxStatus {
        AcarsReceiver::status(self)
    }
    fn reset(&mut self) {
        *self = AcarsReceiver::new();
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(AcarsReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AcarsGen::new(GenOptions::default()))
}
