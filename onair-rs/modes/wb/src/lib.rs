// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir measurement modes: the spectrum explorer (signal list and band
//! occupancy), the spectrum analyser (RBW / VBW, traces, markers, channel
//! power, occupied bandwidth) and the signal workbench (bandwidth, symbol
//! rate, modulation guess, constellation and eye).

// DSP loops index several arrays at once, and `!(x > y)` is the NaN-safe test.
#![allow(clippy::needless_range_loop, clippy::neg_cmp_op_on_partial_ord)]

pub mod common;
pub mod frames;
pub mod measure;
pub mod plot;
pub mod specan;
pub mod specx;

use onair_core::{Generator, ModeDef, ModeInfo, Receiver};

const GROUP: &str = "Receivers & Analysers";

fn specx_rx() -> Box<dyn Receiver> {
    Box::new(specx::SpecxReceiver::new())
}
fn specx_gen() -> Box<dyn Generator> {
    Box::new(specx::SpecxGen::new(specx::RATE, 25.0))
}

fn specan_rx() -> Box<dyn Receiver> {
    Box::new(specan::SpecanReceiver::new())
}
fn specan_gen() -> Box<dyn Generator> {
    Box::new(specan::SpecanGen::new(25.0))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: specx::ID,
            name: "Spectrum explorer",
            group: GROUP,
            blurb: "Spectrum explorer: look, measure and sweep",
            default_frequency: 433.92e6,
            sample_rate: specx::RATE,
            source_rate: specx::RATE,
            bandwidth: specx::RATE,
            band_center: 0.0,
            audio: false,
            keys: "spectrum analyzer analyser sweep waterfall measure bandwidth occupancy signal list survey scan",
        },
        receiver: specx_rx,
        generator: Some(specx_gen),
    },
    ModeDef {
        info: ModeInfo {
            id: specan::ID,
            name: "Spectrum analyser",
            group: GROUP,
            blurb: "Spectrum analyser: fast wide sweeps with markers and band labels",
            default_frequency: 100e6,
            sample_rate: specan::RATE,
            source_rate: specan::RATE,
            bandwidth: specan::RATE,
            band_center: 0.0,
            audio: false,
            keys: "spectrum analyser analyzer sweep rbw vbw peak hold markers channel power occupied bandwidth waterfall rf survey",
        },
        receiver: specan_rx,
        generator: Some(specan_gen),
    },
];
