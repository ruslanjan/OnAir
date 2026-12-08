// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: Iridium, Inmarsat Aero, Inmarsat-C and Inmarsat (all carriers).
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use onair_core::{Generator, ModeDef, ModeInfo, Receiver};

pub mod acarspos;
pub mod aero;
pub mod iridium;
pub mod util;

fn rx_iridium() -> Box<dyn Receiver> {
    Box::new(iridium::IridiumRx::new())
}
fn gen_iridium() -> Box<dyn Generator> {
    Box::new(iridium::synth::IridiumGen::new(
        iridium::ID,
        iridium::RATE,
        iridium::synth::GenConfig::default(),
    ))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: iridium::ID,
        name: "Iridium",
        group: "Mobile & Data Satellites",
        blurb: "Iridium satellite bursts around 1622 MHz",
        default_frequency: iridium::DEFAULT_HZ,
        sample_rate: iridium::RATE,
        source_rate: iridium::RATE,
        bandwidth: 2.4e6,
        band_center: 0.0,
        audio: false,
        keys: "iridium satellite l-band 1626 ring alert pager sbd acars safetycast gmds ira ibc",
    },
    receiver: rx_iridium,
    generator: Some(gen_iridium),
}];
