// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Multitone Electronics (UK) pagers: a detector, not a decoder (the format is not public). Port of core/src/multitone/.

pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Complex32, Generator, ModeDef, ModeId, ModeInfo, Receiver, RxOutput, RxStatus};

pub const ID: ModeId = ModeId("multitone_paging");

impl Receiver for rx::MultitoneReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        rx::MultitoneReceiver::process(self, iq, out);
    }
    fn status(&self) -> RxStatus {
        rx::MultitoneReceiver::status(self)
    }
    fn reset(&mut self) {
        *self = rx::MultitoneReceiver::new(ID);
    }
}

fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::MultitoneReceiver::new(ID))
}

fn generator() -> Box<dyn Generator> {
    Box::new(signal::MultitoneGen::new(ID, signal::GenOptions::default()))
}

pub const MODE: ModeDef = ModeDef {
    info: ModeInfo {
        id: ID,
        name: "Multitone Paging",
        group: "Pagers",
        blurb: "Multitone Paging: tone and FFSK pagers for hospitals and sites, detector only (receive only)",
        default_frequency: 446.475e6,
        sample_rate: rx::RATE,
        source_rate: 2_000_000.0,
        bandwidth: 25_000.0,
        band_center: 0.0,
        audio: false,
        keys: "multitone paging pager hospital tone sequence ffsk fsk pocsag bch mk iv v vi vii uk",
    },
    receiver,
    generator: Some(generator),
};
