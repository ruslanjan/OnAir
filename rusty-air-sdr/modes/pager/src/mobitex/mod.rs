// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MOBITEX public packet data (8 kbit/s, 12.5 kHz), receive only: frames, base station, blocks with CRC; the network's sync word is learned
//! from the signal. Port of core/src/mobitex/.

pub mod fec;
pub mod hunter;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Complex32, Generator, ModeDef, ModeId, ModeInfo, Receiver, RxOutput, RxStatus};

pub const ID: ModeId = ModeId("mobitex");

impl Receiver for rx::MobitexReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        rx::MobitexReceiver::process(self, iq, out);
    }
    fn status(&self) -> RxStatus {
        rx::MobitexReceiver::status(self)
    }
    fn reset(&mut self) {
        *self = rx::MobitexReceiver::new(ID);
    }
}

fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::MobitexReceiver::new(ID))
}

fn generator() -> Box<dyn Generator> {
    Box::new(signal::MobitexGen::new(ID, signal::GenOptions::default()))
}

pub const MODE: ModeDef = ModeDef {
    info: ModeInfo {
        id: ID,
        name: "MOBITEX",
        group: "Pagers",
        blurb: "MOBITEX: packet data frames from base stations (receive only)",
        default_frequency: 437.0e6,
        sample_rate: rx::RATE,
        source_rate: 2_000_000.0,
        bandwidth: 12_500.0,
        band_center: 0.0,
        audio: false,
        keys: "mobitex mobile packet data base station public packet data gmsk 8000 8 kbit 12.5 khz 380 900 mhz frames blocks crc sync word",
    },
    receiver,
    generator: Some(generator),
};
