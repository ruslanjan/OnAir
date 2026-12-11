// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: Iridium, Inmarsat Aero, Inmarsat-C and Inmarsat (all carriers).
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use rusty_air_sdr_core::{Generator, ModeDef, ModeInfo, Receiver};

pub mod acarspos;
pub mod aero;
pub mod inmc;
pub mod inmsat;
pub mod iridium;
pub mod util;

fn rx_aero() -> Box<dyn Receiver> {
    Box::new(aero::AeroRx::new())
}
fn gen_aero() -> Box<dyn Generator> {
    Box::new(aero::synth::AeroGen::new(
        aero::ID,
        aero::RATE,
        aero::synth::GenConfig::default(),
    ))
}
fn rx_inmc() -> Box<dyn Receiver> {
    Box::new(inmc::InmcRx::new())
}
fn gen_inmc() -> Box<dyn Generator> {
    Box::new(inmc::synth::InmcGen::new(
        inmc::ID,
        inmc::RATE,
        inmc::synth::GenConfig::default(),
    ))
}
fn rx_inmsat() -> Box<dyn Receiver> {
    Box::new(inmsat::InmsatRx::new())
}
fn gen_inmsat() -> Box<dyn Generator> {
    Box::new(inmsat::synth::InmsatGen::new(
        inmsat::ID,
        inmsat::RATE,
        inmsat::synth::GenConfig::default(),
    ))
}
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
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: aero::ID,
            name: "Inmarsat Aero",
            group: "Mobile & Data Satellites",
            blurb: "Inmarsat Aero satellite data link: P channels at 600 and 1200 bit/s near 1545 MHz, and 10500 bit/s near 1546 MHz",
            default_frequency: aero::DEFAULT_HZ,
            sample_rate: aero::RATE,
            source_rate: 2.4e6,
            bandwidth: aero::RATE,
            band_center: 0.0,
            audio: false,
            keys: "inmarsat aero acars l-band 1545 p channel aes ges logon satcom aircraft",
        },
        receiver: rx_aero,
        generator: Some(gen_aero),
    },
    ModeDef {
        info: ModeInfo {
            id: inmc::ID,
            name: "Inmarsat-C",
            group: "Mobile & Data Satellites",
            blurb: "Inmarsat-C satellite messages (EGC safety and news broadcasts) near 1537.7 MHz",
            default_frequency: inmc::DEFAULT_HZ,
            sample_rate: inmc::RATE,
            source_rate: 2.4e6,
            bandwidth: 5000.0,
            band_center: 0.0,
            audio: false,
            keys: "inmarsat-c inmarsat c egc safetynet fleetnet navarea metarea maritime safety information msi ncs l-band",
        },
        receiver: rx_inmc,
        generator: Some(gen_inmc),
    },
    ModeDef {
        info: ModeInfo {
            id: inmsat::ID,
            name: "Inmarsat (all carriers)",
            group: "Mobile & Data Satellites",
            blurb: "Inmarsat: all Aero P and Inmarsat-C carriers at once, needs an L-band antenna and a wide radio (needs a user test)",
            default_frequency: inmsat::DEFAULT_HZ,
            sample_rate: inmsat::RATE,
            source_rate: inmsat::RATE,
            bandwidth: inmsat::RATE,
            band_center: 0.0,
            audio: false,
            keys: "inmarsat all carriers wideband aero inmarsat-c egc acars l-band 1545 satellite scan",
        },
        receiver: rx_inmsat,
        generator: Some(gen_inmsat),
    },
    ModeDef {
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
    },
];
