// SPDX-License-Identifier: GPL-3.0-or-later
//! APRS receiver and generator: AX.25 packet at 1200 baud (Bell 202 AFSK) on
//! NFM, 48 kHz complex input centred on the carrier.
//!
//! Port of `core/src/packet/packet_demod.cpp`, `packet_rx.cpp` and
//! `packet_gen.cpp` (the 1200 baud path). The HDLC, AX.25 and APRS layers come
//! from `onair_ax25`.

mod demod;
mod rx;
#[cfg(test)]
mod tests;
mod tx;

use onair_core::{Generator, Receiver};

pub use rx::AprsReceiver;
pub use tx::AprsGenerator;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(AprsReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AprsGenerator::new())
}
