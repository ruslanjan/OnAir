// SPDX-License-Identifier: GPL-3.0-or-later
//! AIS receiver and generator (ITU-R M.1371-5: GMSK 9600 bit/s, HDLC, two
//! channels 161.975 / 162.025 MHz at -25 / +25 kHz of a 96 kHz input).
//!
//! Port of `core/src/ais/ais_rx.cpp`, `ais_phy.cpp` and `ais_gen.cpp`. The
//! frame and message layers come from `onair_proto`.

mod phy;
mod rx;
#[cfg(test)]
mod tests;
mod tx;

use onair_core::{Generator, Receiver};

pub use rx::AisReceiver;
pub use tx::AisGenerator;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(AisReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AisGenerator::new())
}
