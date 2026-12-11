// SPDX-License-Identifier: GPL-3.0-or-later
//! APRS receiver and generator: AX.25 packet at 1200 baud (Bell 202 AFSK) on
//! NFM, 48 kHz complex input centred on the carrier.
//!
//! Port of `core/src/packet/packet_demod.cpp`, `packet_rx.cpp` and
//! `packet_gen.cpp` (the 1200 baud path). The HDLC, AX.25 and APRS layers come
//! from `rusty_air_sdr_ax25`.

mod accept;
mod demod;
mod front;
mod rx;
#[cfg(test)]
mod tests;
mod tx;

use crate::ModeDef;
use rusty_air_sdr_core::{Generator, ModeId, ModeInfo, Receiver};

pub use rx::AprsReceiver;
pub use tx::AprsGenerator;

pub const ID: ModeId = ModeId("aprs");
/// Complex input rate of the receiver and output rate of the generator.
pub const RATE: f64 = 48_000.0;

pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "APRS",
        group: "Amateur - Voice & Packet",
        blurb: "APRS and AX.25 packet radio (1200 bd AFSK) on VHF",
        default_frequency: 144.39e6,
        sample_rate: RATE,
        source_rate: 2_400_000.0,
        bandwidth: 12_500.0,
        band_center: 0.0,
        audio: false,
        keys: "aprs ax25 ax.25 packet afsk 1200 bell 202 tnc ham amateur",
    },
    receiver,
    generator: Some(generator),
}];

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(AprsReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AprsGenerator::new())
}
