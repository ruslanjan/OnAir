// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA (ETSI EN 300 392-2) downlink network information: the cell (MCC, MNC, colour code, location area, carrier),
//! its services and security class, neighbour cells, network time, timeslot usage and the count of encrypted signalling.
//! The PDU layer is `onair_tetra`; the physical layer (pi/4-DQPSK, RCPC, interleaving, scrambling, Reed-Muller) is `phy`.

pub mod phy;
pub mod rx;
pub mod signal;

#[cfg(test)]
mod tests;

use onair_core::{Complex32, Generator, ModeId, Receiver, RxOutput, RxStatus};

pub use rx::TetraReceiver;
pub use signal::{GenOptions, TetraGen};

pub const ID: ModeId = ModeId("tetra");

impl Receiver for TetraReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        TetraReceiver::process(self, iq, out);
    }
    fn status(&self) -> RxStatus {
        TetraReceiver::status(self)
    }
    fn reset(&mut self) {
        *self = TetraReceiver::new();
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(TetraReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(TetraGen::new(GenOptions::default()))
}
