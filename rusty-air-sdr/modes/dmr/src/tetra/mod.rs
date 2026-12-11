// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA (ETSI EN 300 392-2) downlink network information: the cell (MCC, MNC, colour code, location area, carrier),
//! its services and security class, neighbour cells, network time, timeslot usage and the count of encrypted signalling.
//! Clear voice calls on the received carrier are played through the user's `tetra` codec plug-in (`voice`, `traffic`);
//! encrypted calls are never decoded.
//! The PDU layer is `rusty_air_sdr_tetra`; the physical layer (pi/4-DQPSK, RCPC, interleaving, scrambling, Reed-Muller) is `phy`.

mod aach;
mod calls;
mod cell;
mod coherent;
mod demod;
mod frag;
mod grant;
pub mod phy;
pub mod rx;
pub mod signal;
pub mod traffic;
mod turbo;
pub mod voice;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod voice_tests;

use rusty_air_sdr_core::{
    Complex32, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};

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
        let (tn, unknown) = (self.voice.want_tn, self.voice.play_unknown);
        *self = TetraReceiver::new();
        self.voice.want_tn = tn;
        self.voice.play_unknown = unknown;
    }
    fn params(&self) -> Vec<Param> {
        TetraReceiver::params(self)
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        TetraReceiver::set_param(self, key, value)
    }
    fn flush(&mut self) -> RxOutput {
        TetraReceiver::flush(self)
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(TetraReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(TetraGen::new(GenOptions::default()))
}
