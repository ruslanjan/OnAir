// SPDX-License-Identifier: GPL-3.0-or-later
//! AIS receiver and generator (ITU-R M.1371-5: GMSK 9600 bit/s, HDLC, two
//! channels 161.975 / 162.025 MHz at -25 / +25 kHz of a 96 kHz input).
//!
//! Port of `core/src/ais/ais_rx.cpp`, `ais_phy.cpp` and `ais_gen.cpp`. The
//! frame and message layers come from `rusty_air_sdr_proto`.

mod collide;
use rusty_air_sdr_ais_phy as phy;
mod rx;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_collide;
mod tx;

use crate::ModeDef;
use rusty_air_sdr_core::{Generator, ModeId, ModeInfo, Receiver};

pub use rx::AisReceiver;
pub use tx::AisGenerator;

pub const ID: ModeId = ModeId("ais");
/// Complex input rate of the receiver and output rate of the generator.
pub const RATE: f64 = 96_000.0;

pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "AIS",
        group: "Maritime",
        blurb: "AIS ship transponders on 161.975 and 162.025 MHz",
        default_frequency: 162.0e6,
        sample_rate: RATE,
        source_rate: 2_400_000.0,
        bandwidth: 25_000.0,
        band_center: 0.0,
        audio: false,
        keys: "ais ship ships vessel marine transponder mmsi vhf",
    },
    receiver,
    generator: Some(generator),
}];

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(AisReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AisGenerator::new())
}
