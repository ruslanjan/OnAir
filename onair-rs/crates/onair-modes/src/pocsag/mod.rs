// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! POCSAG pager receiver and generator (2FSK, 512 / 1200 / 2400 baud, input 48 kHz complex).
//!
//! Port of the POCSAG part of core/src/pager/pager_rx.cpp, pager_gen.cpp and pager_proto.cpp. The code
//! word layer (BCH(31,21), word classes, text) is `onair_pager`.

mod rx;
mod signal;

#[cfg(test)]
mod tests;

use onair_core::{Complex32, Generator, ModeId, Receiver, RxOutput, RxStatus};

pub use rx::PocsagReceiver;
pub use signal::{GenOptions, PocsagGen};

impl Receiver for PocsagReceiver {
    fn mode(&self) -> ModeId {
        ModeId::Pocsag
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

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(PocsagReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(PocsagGen::new(GenOptions::default()))
}
