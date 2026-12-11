// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: the geostationary weather satellites of core/src/fygeo, core/src/elektro and
//! core/src/gk2a: FY-4 LRIT, FY-4A HRIT-II/III, FY-2 S-VISSR, Elektro-L, GK-2A LRIT and GK-2A HRIT.

#![allow(
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::manual_range_contains,
    clippy::collapsible_if,
    clippy::should_implement_trait
)]

use rusty_air_sdr_core::{Error, ModeDef, ModeId, ModeInfo, Result};

pub use rusty_air_sdr_mode_wxsat::{ccsds, demod, util};
pub mod des;
pub mod elektro;
pub mod fy4;
pub mod ggak;
pub mod gk2a;
pub mod j2k;
pub mod svissr;
pub mod xrit;

const GROUP: &str = "Weather Sats - Low Rate";

pub(crate) fn parse_bool(v: &str) -> Result<bool> {
    match v {
        "true" => Ok(true),
        "false" => Ok(false),
        _ => Err(Error::Format(format!("\"{v}\": not true or false"))),
    }
}

#[allow(clippy::too_many_arguments)]
const fn info(
    id: &'static str,
    name: &'static str,
    blurb: &'static str,
    freq: f64,
    rate: f64,
    source_rate: f64,
    bw: f64,
    keys: &'static str,
) -> ModeInfo {
    ModeInfo {
        id: ModeId(id),
        name,
        group: GROUP,
        blurb,
        default_frequency: freq,
        sample_rate: rate,
        source_rate,
        bandwidth: bw,
        band_center: 0.0,
        audio: false,
        keys,
    }
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: info(
            "elektro_l",
            "Elektro-L",
            "Elektro-L: geostationary weather images (HRIT / LRIT) and GGAK (needs a dish and an LNA)",
            1691.0e6,
            elektro::RATE,
            2_400_000.0,
            1_000_000.0,
            "elektro elektro-l elektrol n3 n4 n5 roscosmos hrit lrit ggak 1691 1693 l-band weather satellite geostationary dish lna",
        ),
        receiver: || Box::new(elektro::ElektroReceiver::new(elektro::RATE)),
        generator: Some(elektro::default_gen),
    },
    ModeDef {
        info: info(
            "gk_2a_lrit",
            "GK-2A LRIT",
            "GK-2A LRIT: Korean geostationary weather pictures (needs a dish and an LNA, KMA keys for the pictures)",
            1692.14e6,
            gk2a::LRIT_RATE,
            2_400_000.0,
            300_000.0,
            "gk2a gk2a-lrit lrit geo-kompsat korea kma 128.2 1692 1692.14 l-band weather satellite geostationary dish lna xrit jpeg2000",
        ),
        receiver: || Box::new(gk2a::Gk2aReceiver::new(false)),
        generator: Some(gk2a::lrit_gen),
    },
    ModeDef {
        info: info(
            "gk_2a_hrit",
            "GK-2A HRIT",
            "GK-2A HRIT: Korean geostationary weather pictures, 3 Msym/s QPSK (needs a dish, an LNA and a fast radio)",
            1695.4e6,
            gk2a::HRIT_RATE,
            10_000_000.0,
            5_200_000.0,
            "gk2a gk2a-hrit hrit geo-kompsat korea kma 128.2 1695 1695.4 l-band weather satellite geostationary dish lna xrit jpeg2000 qpsk",
        ),
        receiver: || Box::new(gk2a::Gk2aReceiver::new(true)),
        generator: Some(gk2a::hrit_gen),
    },
    ModeDef {
        info: info(
            "fy_2_s_vissr",
            "FY-2 S-VISSR",
            "FY-2 S-VISSR: full-disk scan-line pictures from FengYun-2 (needs a dish and an LNA)",
            1687.5e6,
            svissr::RATE,
            2_400_000.0,
            1_000_000.0,
            "fengyun fy-2 fy2 fy2g fy2h svissr s-vissr vissr cma china weather satellite geostationary bpsk l-band 1687.5 dish lna 风云二号",
        ),
        receiver: || Box::new(svissr::SvissrReceiver::new(svissr::RATE)),
        generator: Some(svissr::default_gen),
    },
    ModeDef {
        info: info(
            "fy_4_lrit",
            "FY-4 LRIT",
            "FY-4 LRIT: geostationary weather pictures from FengYun-4A or 4B (needs a dish and an LNA)",
            1697.0e6,
            fy4::LRIT_RATE,
            2_400_000.0,
            200_000.0,
            "fengyun fy-4 fy4 fy4a fy4b fy-4a fy-4b lrit agri cma china weather satellite geostationary dvb-s2 xrit l-band 1697 dish lna 风云四号",
        ),
        receiver: || Box::new(fy4::Fy4Receiver::new(fy4::Link::Fy4aLrit)),
        generator: Some(fy4::lrit_gen),
    },
    ModeDef {
        info: info(
            "fy_4a_hrit_ii_iii",
            "FY-4A HRIT-II/III",
            "FY-4A HRIT: full-resolution geostationary pictures from FengYun-4A (needs a dish and an LNA)",
            1679.0e6,
            fy4::HRIT_RATE,
            2_400_000.0,
            1_400_000.0,
            "fengyun fy-4 fy4 fy4a hrit agri cma china weather satellite geostationary dvb-s2 xrit l-band 1679 dish lna 风云四号",
        ),
        receiver: || Box::new(fy4::Fy4Receiver::new(fy4::Link::Fy4aHrit)),
        generator: Some(fy4::hrit_gen),
    },
];
