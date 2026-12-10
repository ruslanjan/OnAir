// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ACARS receiver and generator (VHF, AM with 2400 bit/s MSK, input 48 kHz complex, one channel).
//!
//! Port of core/src/acars/acars_chan.cpp (demodulator and framer), acars_rx.cpp (block handling) and
//! acars_gen.cpp / acars_proto.cpp (test signal), acars_reasm.h (multi-block messages, `rx/reasm.rs`). The block layer (check sequence, repair, fields, labels)
//! is `rusty_air_sdr_acars`.

mod rx;
mod signal;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_reasm;

use crate::ModeDef;
use rusty_air_sdr_core::{Complex32, Generator, ModeId, ModeInfo, Receiver, RxOutput, RxStatus};

pub use rx::AcarsReceiver;
pub use signal::{AcarsGen, GenOptions};

impl Receiver for AcarsReceiver {
    fn mode(&self) -> ModeId {
        crate::acars::ID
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

pub const ID: ModeId = ModeId("acars");
/// Complex input rate of the receiver and output rate of the generator.
pub const RATE: f64 = 48_000.0;

pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "ACARS",
        group: "Aircraft Datalinks",
        blurb: "ACARS aircraft data link messages around 131 MHz",
        default_frequency: 131.55e6,
        sample_rate: RATE,
        source_rate: 2_400_000.0,
        bandwidth: 8_000.0,
        band_center: 0.0,
        audio: false,
        keys: "acars aircraft datalink messages vhf arinc 618",
    },
    receiver,
    generator: Some(generator),
}];

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(AcarsReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AcarsGen::new(GenOptions::default()))
}
