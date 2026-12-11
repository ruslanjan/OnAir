// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: satellite detectors and identifiers (`core/src/satmisc`), Orbcomm (`core/src/orbcomm`) and
//! Fleet Broadcast (`core/src/fbr`).
//!
//! The detector modes share one receiver ([`detect::SatDetectRx`]) with a per-system table ([`systems`]): carriers
//! followed over time (and matched to satellites by their Doppler curve when elements are loaded), channel activity,
//! and frame-structure detectors. They report tables and text; none of them decodes data, because none of these
//! systems has a public format.

// sample and bin loops read clearer with indices; `!(x > 0.0)` also refuses NaN on purpose
#![allow(clippy::needless_range_loop, clippy::neg_cmp_op_on_partial_ord)]

pub mod common;
pub mod detect;
pub mod detect_gen;
pub mod fbr;
pub mod line_tracker;
pub mod orbcomm;
pub mod orbit;
pub mod systems;
#[cfg(test)]
mod tests_detect;

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};
use systems::SatSystem;

const fn det_info(
    s: &'static SatSystem,
    group: &'static str,
    blurb: &'static str,
    bandwidth: f64,
    keys: &'static str,
) -> ModeInfo {
    ModeInfo {
        id: ModeId(s.id),
        name: s.name,
        group,
        blurb,
        default_frequency: s.def_mhz * 1e6,
        sample_rate: s.rate,
        source_rate: 2_400_000.0,
        bandwidth,
        band_center: 0.0,
        audio: false,
        keys,
    }
}

macro_rules! det {
    ($rx:ident, $gen:ident, $sys:path) => {
        fn $rx() -> Box<dyn Receiver> {
            Box::new(detect::SatDetectRx::new(&$sys))
        }
        fn $gen() -> Box<dyn Generator> {
            Box::new(detect_gen::SatDetectGen::new(&$sys))
        }
    };
}
det!(rx_zombie, gen_zombie, systems::ZOMBIE);
det!(rx_whatsat, gen_whatsat, systems::WHATSAT);
det!(rx_uhf, gen_uhf, systems::UHFSATCOM);
det!(rx_gmr1, gen_gmr1, systems::GMR1);
det!(rx_starlink, gen_starlink, systems::STARLINK);
det!(rx_oneweb, gen_oneweb, systems::ONEWEB);
det!(rx_tdrs, gen_tdrs, systems::TDRS);
det!(rx_css, gen_css, systems::CSS);
det!(rx_tsikada, gen_tsikada, systems::TSIKADA);
det!(rx_gonets, gen_gonets, systems::GONETS);
det!(rx_tiantong, gen_tiantong, systems::TIANTONG);
det!(rx_iss, gen_iss, systems::ISS);

fn rx_orbcomm() -> Box<dyn Receiver> {
    Box::new(orbcomm::rx::OrbcommRx::new(1e6))
}
fn gen_orbcomm() -> Box<dyn Generator> {
    Box::new(orbcomm::tx::OrbcommGen::new(
        orbcomm::tx::SignalConfig::default(),
    ))
}

fn rx_fbr() -> Box<dyn Receiver> {
    Box::new(fbr::rx::FbrRx::new(76_800.0))
}
fn gen_fbr() -> Box<dyn Generator> {
    Box::new(fbr::tx::FbrGen::new(
        76_800.0,
        20.0,
        fbr::tx::Scenario::Mixed,
    ))
}

const MOB: &str = "Mobile & Data Satellites";
const CUBE: &str = "CubeSats & Small Sats";

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: det_info(
            &systems::ZOMBIE,
            CUBE,
            "Zombie satellite carriers: found and checked against their orbits",
            200_000.0,
            "zombie defunct satellite ao-7 oscar 7 transit 5b-5 les-1 les-5 image carrier beacon doppler tle",
        ),
        receiver: rx_zombie,
        generator: Some(gen_zombie),
    },
    ModeDef {
        info: det_info(
            &systems::WHATSAT,
            CUBE,
            "Names an unknown satellite carrier from its Doppler curve (mystery satellite hunter)",
            200_000.0,
            "what satellite identify mystery unknown carrier doppler curve tle sgp4 orbit",
        ),
        receiver: rx_whatsat,
        generator: Some(gen_whatsat),
    },
    ModeDef {
        info: det_info(
            &systems::UHFSATCOM,
            MOB,
            "Active channels on UHF military satellites (detection only)",
            2_000_000.0,
            "uhf satcom military ufo fltsatcom muos 240 270 mhz 5 khz 25 khz skimmer channel activity",
        ),
        receiver: rx_uhf,
        generator: Some(gen_uhf),
    },
    ModeDef {
        info: det_info(
            &systems::GMR1,
            MOB,
            "Active Thuraya channels, detection only",
            2_000_000.0,
            "thuraya gmr-1 gmr1 satellite phone l-band 1525 1559 31.25 khz channel activity",
        ),
        receiver: rx_gmr1,
        generator: Some(gen_gmr1),
    },
    ModeDef {
        info: det_info(
            &systems::STARLINK,
            MOB,
            "Starlink frame detection, no decoding",
            2_000_000.0,
            "starlink spacex ku band ofdm 750 hz frame gap lnb dish leo broadband",
        ),
        receiver: rx_starlink,
        generator: Some(gen_starlink),
    },
    ModeDef {
        info: det_info(
            &systems::ONEWEB,
            MOB,
            "OneWeb frame detection, no decoding",
            2_000_000.0,
            "oneweb ku band 1 ms repeating sequence lnb dish leo broadband",
        ),
        receiver: rx_oneweb,
        generator: Some(gen_oneweb),
    },
    ModeDef {
        info: det_info(
            &systems::TDRS,
            CUBE,
            "TDRS forward link carriers",
            200_000.0,
            "tdrs nasa tracking data relay satellite s-band 2106.4 forward link carrier",
        ),
        receiver: rx_tdrs,
        generator: Some(gen_tdrs),
    },
    ModeDef {
        info: det_info(
            &systems::CSS,
            CUBE,
            "Chinese crewed spacecraft carriers",
            200_000.0,
            "tiangong shenzhou css chinese space station s-band tt&c telemetry carrier doppler 2224",
        ),
        receiver: rx_css,
        generator: Some(gen_css),
    },
    ModeDef {
        info: det_info(
            &systems::TSIKADA,
            MOB,
            "Russian navigation satellite carriers",
            200_000.0,
            "tsikada parus cicada russian navigation transit 150 400 mhz doppler carrier",
        ),
        receiver: rx_tsikada,
        generator: Some(gen_tsikada),
    },
    ModeDef {
        info: det_info(
            &systems::GONETS,
            MOB,
            "Gonets downlink bursts, no decoding",
            2_000_000.0,
            "gonets russian store and forward messaging 387 390 mhz bursts",
        ),
        receiver: rx_gonets,
        generator: Some(gen_gonets),
    },
    ModeDef {
        info: det_info(
            &systems::TIANTONG,
            MOB,
            "Tiantong activity, no decoding",
            2_000_000.0,
            "tiantong chinese s-band mobile satellite 2170 2200 mhz signalling channel activity",
        ),
        receiver: rx_tiantong,
        generator: Some(gen_tiantong),
    },
    ModeDef {
        info: det_info(
            &systems::ISS,
            CUBE,
            "ISS downlinks, automatic per pass",
            200_000.0,
            "iss space station ariss 145.800 145.825 437.800 sstv aprs fm voice repeater downlink",
        ),
        receiver: rx_iss,
        generator: Some(gen_iss),
    },
    ModeDef {
        info: ModeInfo {
            id: ModeId("orbcomm"),
            name: "Orbcomm",
            group: MOB,
            blurb: "Orbcomm satellite downlinks: satellite IDs, positions, channel assignments, messages",
            default_frequency: 137.5e6,
            sample_rate: 1e6,
            source_rate: 2_400_000.0,
            bandwidth: 600_000.0,
            band_center: 0.0,
            audio: false,
            keys: "orbcomm orb sdpsk 137 mhz leo satellite iot ephemeris doppler 4800",
        },
        receiver: rx_orbcomm,
        generator: Some(gen_orbcomm),
    },
    ModeDef {
        info: ModeInfo {
            id: ModeId("fleet_broadcast_uhf_satcom"),
            name: "Fleet Broadcast (UHF SATCOM)",
            group: MOB,
            blurb: "Fleet Broadcast: 16 x 75 Bd UHF SATCOM multiplex, framing and channel activity (receive only, nothing decoded)",
            default_frequency: 250.450e6,
            sample_rate: 76_800.0,
            source_rate: 2_400_000.0,
            bandwidth: 12_000.0,
            band_center: 0.0,
            audio: false,
            keys: "fleet broadcast fltsatcom ufo uhf satcom 250 mhz 75 baud 16 channel multiplex dbpsk 1200 baud 250.450 250.550 250.650 doppler r00t",
        },
        receiver: rx_fbr,
        generator: Some(gen_fbr),
    },
];

/// The input rate of a system's receiver, for the tests.
pub fn rate_of(id: &str) -> Option<f64> {
    MODES
        .iter()
        .find(|m| m.info.id.0 == id)
        .map(|m| m.info.sample_rate)
}
