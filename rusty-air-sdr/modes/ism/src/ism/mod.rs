// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ISM sensors: the burst detector, the OOK / FSK pulse slicer and the device decoders (port of core/src/ism).

pub mod bits;
pub mod dec_39;
pub mod dec_energy;
pub mod dec_iot;
pub mod dec_misc;
pub mod dec_more;
pub mod dec_tpms;
pub mod dec_weather;
pub mod front;
pub mod proto;
pub mod rx;
pub mod slice;
pub mod txgen;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Complex32, Generator, ModeId, Receiver};
use txgen::{GenConfig, GenDevice, SceneGen, Tx};

pub const ID: ModeId = ModeId("ism_sensors");
pub const SUB_ID: ModeId = ModeId("sub_ghz_sensors");
/// ISM sensors: 2 MS/s around the dial (the C++ used the same rate, with the radio 250 kHz off the dial).
pub const RATE: f64 = 2e6;
/// Sub-GHz sensors: a narrower 250 kHz channel for one sensor frequency.
pub const SUB_RATE: f64 = 250e3;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::IsmReceiver::new(ID, RATE))
}

pub fn sub_receiver() -> Box<dyn Receiver> {
    Box::new(rx::IsmReceiver::new(SUB_ID, SUB_RATE))
}

/// The test signal: the 433.92 MHz scene of the C++ (14 devices), every 10 s.
pub fn generator() -> Box<dyn Generator> {
    Box::new(IsmGen {
        mode: ID,
        g: SceneGen::new(GenConfig {
            rate: RATE,
            devs: txgen::scene(0),
            ..GenConfig::default()
        }),
    })
}

/// The Sub-GHz test signal: the 433.92 MHz OOK devices inside the 250 kHz channel, every 5 s.
pub fn sub_generator() -> Box<dyn Generator> {
    Box::new(IsmGen {
        mode: SUB_ID,
        g: SceneGen::new(GenConfig {
            rate: SUB_RATE,
            devs: sub_scene(),
            ..GenConfig::default()
        }),
    })
}

/// The devices of the Sub-GHz test signal (offsets inside +-60 kHz).
pub fn sub_scene() -> Vec<GenDevice> {
    let g = GenDevice::new;
    vec![
        g(Tx::Nexus, -30e3, 0.10, 5.0),
        g(Tx::Ev1527, 20e3, 1.10, 5.0),
        g(Tx::Schrader, -45e3, 1.60, 5.0),
        g(Tx::OregonV21, 25e3, 1.90, 5.0),
        g(Tx::AcuriteTower, 0.0, 2.40, 5.0),
        g(Tx::Toyota, 40e3, 2.90, 5.0),
        g(Tx::CurrentCost, 5e3, 3.30, 5.0),
    ]
}

struct IsmGen {
    mode: ModeId,
    g: SceneGen,
}

impl Generator for IsmGen {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.g.generate(out);
    }
}
