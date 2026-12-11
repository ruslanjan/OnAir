// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The wxsat links that share one PSK receiver: NOAA HRPT, NOAA GAC, NOAA DSB, Meteor HRPT,
//! Elektro-L / Arktika-M RDAS, AWS L-band and MSG raw data (core/src/wxsat).

pub mod proto;
pub mod rx;
pub mod signal;

#[cfg(test)]
mod tests;

use crate::demod::Mod;
use rusty_air_sdr_core::ModeId;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Profile {
    NoaaHrpt,
    NoaaGac,
    NoaaDsb,
    MeteorHrpt,
    ElektroRdas,
    ArktikaRdas,
    Aws,
    MsgRaw,
}

pub struct ProfileInfo {
    pub id: ModeId,
    /// Symbols (chips for the Manchester links) a second.
    pub sym_rate: f64,
    pub md: Mod,
    pub alpha: f64,
    /// The receiver's input rate.
    pub rate: f64,
    /// The first picture's instrument.
    pub product: &'static str,
}

const fn pi(
    id: &'static str,
    sym_rate: f64,
    md: Mod,
    alpha: f64,
    rate: f64,
    product: &'static str,
) -> ProfileInfo {
    ProfileInfo {
        id: ModeId(id),
        sym_rate,
        md,
        alpha,
        rate,
        product,
    }
}

static NOAA_HRPT: ProfileInfo = pi("noaa_hrpt", 2.0 * 665_400.0, Mod::Pm, 1.0, 4e6, "AVHRR");
static NOAA_GAC: ProfileInfo = pi("noaa_gac", 2_661_600.0, Mod::Bpsk, 0.5, 8e6, "AVHRR GAC");
static NOAA_DSB: ProfileInfo = pi("noaa_dsb", 2.0 * 8320.0, Mod::Pm, 1.0, 128e3, "HIRS");
static METEOR_HRPT: ProfileInfo = pi("meteor_hrpt", 2.0 * 665_400.0, Mod::Pm, 1.0, 4e6, "MSU-MR");
static ELEKTRO_RDAS: ProfileInfo = pi(
    "elektro_l_rdas",
    30_720_000.0,
    Mod::Bpsk,
    0.5,
    45e6,
    "MSU-GS",
);
static ARKTIKA_RDAS: ProfileInfo = pi(
    "arktika_m_rdas",
    30_720_000.0,
    Mod::Bpsk,
    0.5,
    45e6,
    "MSU-GS",
);
static AWS: ProfileInfo = pi("aws_l_band", 1_785_000.0, Mod::Qpsk, 0.45, 6e6, "MWR");
static MSG_RAW: ProfileInfo = pi("msg_raw_data", 3_750_000.0, Mod::Qpsk, 0.35, 6e6, "SEVIRI");

impl Profile {
    pub fn info(self) -> &'static ProfileInfo {
        match self {
            Profile::NoaaHrpt => &NOAA_HRPT,
            Profile::NoaaGac => &NOAA_GAC,
            Profile::NoaaDsb => &NOAA_DSB,
            Profile::MeteorHrpt => &METEOR_HRPT,
            Profile::ElektroRdas => &ELEKTRO_RDAS,
            Profile::ArktikaRdas => &ARKTIKA_RDAS,
            Profile::Aws => &AWS,
            Profile::MsgRaw => &MSG_RAW,
        }
    }
}
