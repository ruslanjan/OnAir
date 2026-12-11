// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes of the C++ folders core/src/sd3 (SatDump tier 3: GOES GRB, GVAR, CDA and MDL, GK-2A UHRIT and CDAS, the S-band
//! CCSDS satellite table, the UHF cubesats Geoscan, Lucky-7, Spino and Erminaz), core/src/qo100 (QO-100), core/src/pskdsp
//! (the experimental PSK demodulator) and core/src/lorasat (LoRa satellites).
//!
//! Formats and link parameters of the sd3 modes from SatDump (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23
//! and contributors); see THIRD_PARTY.md.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop)]

pub mod demod;
pub mod j2kenc;
pub mod links;
pub mod lorasat;
pub mod proto;
pub mod pskd;
pub mod pskrx;
pub mod qo100;
pub mod rs;
pub mod rx;
pub mod s2;
#[cfg(test)]
mod tests;
pub mod tx;

use links::Profile;
use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

const WX_HI: &str = "Weather Sats - High Rate";
const CUBE: &str = "CubeSats & Small Sats";

/// The receiver input rate of a table profile.
pub const fn profile_rate(p: Profile) -> f64 {
    match p {
        Profile::Grb => 16e6,
        Profile::Gvar => 6e6,
        Profile::Cda => 250e3,
        Profile::Mdl => 1e6,
        Profile::Uhrit => 30e6,
        Profile::Cdas => 8e6,
        Profile::Sband => 10e6,
        _ => 48e3,
    }
}

macro_rules! table_mode {
    ($rx:ident, $gen:ident, $id:literal, $p:expr) => {
        fn $rx() -> Box<dyn Receiver> {
            Box::new(rx::LinkReceiver::new(ModeId($id), $p, profile_rate($p)))
        }
        fn $gen() -> Box<dyn Generator> {
            Box::new(tx::LinkGen::new(
                ModeId($id),
                $p,
                profile_rate($p),
                tx::GenCfg::default(),
            ))
        }
    };
}

table_mode!(rx_gvar, gen_gvar, "goes_gvar", Profile::Gvar);
table_mode!(rx_cda, gen_cda, "goes_cda", Profile::Cda);
table_mode!(rx_mdl, gen_mdl, "goes_mdl", Profile::Mdl);
table_mode!(rx_cdas, gen_cdas, "gk_2a_cdas", Profile::Cdas);
table_mode!(rx_sband, gen_sband, "s_band_ccsds", Profile::Sband);
table_mode!(rx_geoscan, gen_geoscan, "geoscan", Profile::Geoscan);
table_mode!(rx_lucky7, gen_lucky7, "lucky_7", Profile::Lucky7);
table_mode!(rx_spino, gen_spino, "spino", Profile::Spino);
table_mode!(rx_erminaz, gen_erminaz, "erminaz", Profile::Erminaz);

#[allow(clippy::too_many_arguments)]
fn rx_grb() -> Box<dyn Receiver> {
    Box::new(s2::S2Receiver::new(
        ModeId("goes_grb"),
        Profile::Grb,
        profile_rate(Profile::Grb),
    ))
}
fn gen_grb() -> Box<dyn Generator> {
    Box::new(s2::S2Gen::new(
        ModeId("goes_grb"),
        Profile::Grb,
        profile_rate(Profile::Grb),
    ))
}
fn rx_uhrit() -> Box<dyn Receiver> {
    Box::new(s2::S2Receiver::new(
        ModeId("gk_2a_uhrit"),
        Profile::Uhrit,
        profile_rate(Profile::Uhrit),
    ))
}
fn gen_uhrit() -> Box<dyn Generator> {
    Box::new(s2::S2Gen::new(
        ModeId("gk_2a_uhrit"),
        Profile::Uhrit,
        profile_rate(Profile::Uhrit),
    ))
}

fn rx_qo100() -> Box<dyn Receiver> {
    Box::new(qo100::Qo100Receiver::new(10e6))
}
fn gen_qo100() -> Box<dyn Generator> {
    Box::new(qo100::Qo100Gen::new(10e6, qo100::Qo100GenCfg::default()))
}

fn rx_psk() -> Box<dyn Receiver> {
    Box::new(pskrx::PskReceiver::new(pskrx::RATE))
}
fn gen_psk() -> Box<dyn Generator> {
    Box::new(pskrx::PskGen::new(pskrx::RATE, pskrx::PskGenCfg::default()))
}

#[allow(clippy::too_many_arguments)]
const fn info(
    id: &'static str,
    name: &'static str,
    group: &'static str,
    blurb: &'static str,
    f: f64,
    rate: f64,
    source_rate: f64,
    bw: f64,
    keys: &'static str,
) -> ModeInfo {
    ModeInfo {
        id: ModeId(id),
        name,
        group,
        blurb,
        default_frequency: f,
        sample_rate: rate,
        source_rate,
        bandwidth: bw,
        band_center: 0.0,
        audio: false,
        keys,
    }
}

fn rx_lorasat() -> Box<dyn Receiver> {
    Box::new(lorasat::LoraSatReceiver::new(lorasat::RATE))
}
fn gen_lorasat() -> Box<dyn Generator> {
    Box::new(lorasat::LoraSatGen::new(
        lorasat::RATE,
        lorasat::LoraSatGenCfg::default(),
    ))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: info(
            "geoscan",
            "Geoscan",
            CUBE,
            "Geoscan cubesats: 9k6 FSK frames on 70 cm",
            435.87e6,
            48e3,
            250e3,
            20e3,
            "geoscan cubesat stratosat rtu mirea tusur vizard colibri horizon 9600 fsk 70cm uhf",
        ),
        receiver: rx_geoscan,
        generator: Some(gen_geoscan),
    },
    ModeDef {
        info: info(
            "lucky_7",
            "Lucky-7",
            CUBE,
            "Lucky-7 cubesat: 4k8 FSK frames",
            437.525e6,
            48e3,
            250e3,
            12e3,
            "lucky-7 lucky7 cubesat 437.525 4800 fsk si4462",
        ),
        receiver: rx_lucky7,
        generator: Some(gen_lucky7),
    },
    ModeDef {
        info: info(
            "spino",
            "Spino",
            CUBE,
            "Spino cubesat: 2k4 FSK frames",
            435.2e6,
            48e3,
            250e3,
            8e3,
            "spino amsat-f cubesat 435.2 2400 fsk",
        ),
        receiver: rx_spino,
        generator: Some(gen_spino),
    },
    ModeDef {
        info: info(
            "erminaz",
            "Erminaz",
            CUBE,
            "Erminaz cubesat: 9k6 FSK CCSDS frames",
            435.775e6,
            48e3,
            250e3,
            20e3,
            "erminaz cubesat 435.775 9600 fsk ccsds",
        ),
        receiver: rx_erminaz,
        generator: Some(gen_erminaz),
    },
    ModeDef {
        info: info(
            "lora_satellites",
            "LoRa satellites",
            CUBE,
            "LoRa satellites: LoRa frames with the Doppler shift of the pass",
            436.8e6,
            lorasat::RATE,
            2e6,
            250e3,
            "lora satellite fossa fossasat tianqi lacuna tinygs doppler 436 437 400.45 868 915 space iot cubesat pocketqube",
        ),
        receiver: rx_lorasat,
        generator: Some(gen_lorasat),
    },
    ModeDef {
        info: info(
            "goes_grb",
            "GOES GRB",
            WX_HI,
            "GOES-R GRB: DVB-S2 rebroadcast of ABI, GLM and SUVI at 1686.6 MHz (needs a dish)",
            1686.6e6,
            16e6,
            16e6,
            11e6,
            "goes grb 1686.6 dvb-s2 abi glm suvi goes-16 goes-18 goes-19 jpeg2000",
        ),
        receiver: rx_grb,
        generator: Some(gen_grb),
    },
    ModeDef {
        info: info(
            "gk_2a_uhrit",
            "GK-2A UHRIT",
            WX_HI,
            "GK-2A UHRIT: DVB-S2 8PSK image files at 8070 MHz (X band dish)",
            8070e6,
            30e6,
            30e6,
            19.6e6,
            "gk-2a geo-kompsat uhrit 8070 dvb-s2 8psk xrit",
        ),
        receiver: rx_uhrit,
        generator: Some(gen_uhrit),
    },
    ModeDef {
        info: info(
            "goes_gvar",
            "GOES GVAR",
            WX_HI,
            "GOES GVAR: imager broadcast (retired, recordings)",
            1685.7e6,
            6e6,
            6e6,
            3.2e6,
            "goes gvar 1685.7 bpsk imager goes-n retired",
        ),
        receiver: rx_gvar,
        generator: Some(gen_gvar),
    },
    ModeDef {
        info: info(
            "goes_cda",
            "GOES CDA",
            WX_HI,
            "GOES CDA: telemetry frames at 1693 MHz (needs a dish)",
            1693e6,
            250e3,
            1e6,
            80e3,
            "goes cda telemetry 1693 1694 goes-n goes-r",
        ),
        receiver: rx_cda,
        generator: Some(gen_cda),
    },
    ModeDef {
        info: info(
            "goes_mdl",
            "GOES MDL",
            WX_HI,
            "GOES MDL: multi-use data link frames (needs a dish)",
            1681.5e6,
            1e6,
            3e6,
            320e3,
            "goes mdl multi use data link 1681.5 qpsk",
        ),
        receiver: rx_mdl,
        generator: Some(gen_mdl),
    },
    ModeDef {
        info: info(
            "gk_2a_cdas",
            "GK-2A CDAS",
            WX_HI,
            "GK-2A CDAS: frames (needs a dish, 8 Msps)",
            1690e6,
            8e6,
            8e6,
            4.7e6,
            "gk-2a gk2a cdas qpsk 3.096 kma",
        ),
        receiver: rx_cdas,
        generator: Some(gen_cdas),
    },
    ModeDef {
        info: info(
            "s_band_ccsds",
            "S-band CCSDS",
            WX_HI,
            "S-band CCSDS: satellite table, frames (needs a tracking dish)",
            2282.5e6,
            10e6,
            10e6,
            4.8e6,
            "s-band sband ccsds telemetry falcon 9 starship crew dragon jason cloudsat formosat hinode smap dscovr iris cheops prefire swot tropics",
        ),
        receiver: rx_sband,
        generator: Some(gen_sband),
    },
    ModeDef {
        info: ModeInfo {
            audio: true,
            ..info(
                "qo_100",
                "QO-100",
                CUBE,
                "QO-100 (Es'hail-2): beacon lock and LNB correction, narrowband signals, USB listening, DATV carriers",
                744e6,
                10e6,
                10e6,
                10e6,
                "qo-100 qo100 es'hail-2 eshail oscar-100 geostationary lnb 10489 10 ghz ku datv ssb beacon",
            )
        },
        receiver: rx_qo100,
        generator: Some(gen_qo100),
    },
    ModeDef {
        info: info(
            "psk_demodulator_experimental",
            "PSK demodulator (experimental)",
            CUBE,
            "Blind BPSK / QPSK / OQPSK / 8PSK demodulator: finds the rate and order, follows Doppler, hunts a sync word",
            435e6,
            250e3,
            2e6,
            200e3,
            "psk bpsk qpsk oqpsk 8psk demodulator blind analyser symbol rate satellite telemetry sync word g3ruh ccsds",
        ),
        receiver: rx_psk,
        generator: Some(gen_psk),
    },
];
