// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! POCSAG pager receiver and generator (2FSK, 512 / 1200 / 2400 baud, input 48 kHz complex).
//!
//! Port of the POCSAG part of core/src/pager/pager_rx.cpp, pager_gen.cpp and pager_proto.cpp. The code
//! word layer (BCH(31,21), word classes, text) is `rusty_air_sdr_pager`.

mod rx;
mod signal;

#[cfg(test)]
mod tests;

use crate::ModeDef;
use rusty_air_sdr_core::{Complex32, Generator, ModeId, ModeInfo, Receiver, RxOutput, RxStatus};

pub use rx::PocsagReceiver;
pub use signal::{GenOptions, PocsagGen};

impl Receiver for PocsagReceiver {
    fn mode(&self) -> ModeId {
        crate::pocsag::ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        PocsagReceiver::process(self, iq, out);
    }
    fn status(&self) -> RxStatus {
        PocsagReceiver::status(self)
    }
    fn reset(&mut self) {
        *self = PocsagReceiver::new();
    }
}

pub const ID: ModeId = ModeId("pocsag");
/// Complex input rate of the receiver and output rate of the generator.
pub const RATE: f64 = 48_000.0;

pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "POCSAG",
        group: "Pagers",
        blurb: "POCSAG paging messages (512, 1200 and 2400 bd) on a 25 kHz channel",
        default_frequency: 466.075e6,
        sample_rate: RATE,
        source_rate: 2_400_000.0,
        bandwidth: 12_500.0,
        band_center: 0.0,
        audio: false,
        keys: "pocsag pager paging",
    },
    receiver,
    generator: Some(generator),
}];

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(PocsagReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(PocsagGen::new(GenOptions::default()))
}
