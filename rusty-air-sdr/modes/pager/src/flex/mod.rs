// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FLEX paging (1600/2, 3200/2, 3200/4 and 6400/4) on a 25 kHz channel: receiver and test signal. Port of the FLEX part of
//! core/src/pager/ (pager_rx.cpp, pager_gen.cpp, pager_proto.cpp); the phase decoding is `rusty_air_sdr_pager::flex`.

pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Complex32, Generator, ModeDef, ModeId, ModeInfo, Receiver, RxOutput, RxStatus};

pub const ID: ModeId = ModeId("flex");

impl Receiver for rx::FlexReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        rx::FlexReceiver::process(self, iq, out);
    }
    fn status(&self) -> RxStatus {
        rx::FlexReceiver::status(self)
    }
    fn reset(&mut self) {
        *self = rx::FlexReceiver::new(ID);
    }
}

fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::FlexReceiver::new(ID))
}

fn generator() -> Box<dyn Generator> {
    Box::new(signal::FlexGen::new(ID, signal::GenOptions::default()))
}

pub const MODE: ModeDef = ModeDef {
    info: ModeInfo {
        id: ID,
        name: "FLEX",
        group: "Pagers",
        blurb: "FLEX pager messages",
        default_frequency: 929.5e6,
        sample_rate: 48_000.0,
        source_rate: 2_400_000.0,
        bandwidth: 25_000.0,
        band_center: 0.0,
        audio: false,
        keys: "flex pager paging",
    },
    receiver,
    generator: Some(generator),
};
